#include <cstdint>
#include <linux/can.h>
#include <gtest/gtest.h>

#include <algorithm>

#include <rclcpp/node_options.hpp>
#include <rclcpp/executors.hpp>

#include "guppy_can/can_transceiver.hpp"
#include "guppy_util/socket_interface.hpp"
#include "guppy_util/can.hpp"
#include "guppy_util/socket.hpp"
#include "guppy_testing/can_peer.hpp"
#include "guppy_util/quality.hpp"

using namespace std::chrono_literals;

// socket interface name to use for testing
constexpr auto interface = "can0";

// defined as cmake option in `guppy_util` package, refer to README to specify option
#ifdef GUPPY_ENABLE_CAN_FD
constexpr size_t max_data_length = CANFD_MAX_DLEN;
#else
constexpr size_t max_data_length = CAN_MAX_DLEN;
#endif

// named ids to use for testing
constexpr auto test_name_one = "CurrentState";
constexpr auto test_name_two = "MotorBoardHeartbeat";

namespace guppy_can {

// exposes registry publicly to query metadata within test fixture
class TestCANTransceiver : public CANTransceiver {
public:
    // use parents constructor
    using CANTransceiver::CANTransceiver;

    // getter for registry
    const Registry& registry() const {
        return m_registry;
    }
};

// make a frame given a frame data type, id, and data
template <typename Frame>
Frame make_frame(canid_t id, const std::vector<uint8_t>& data) {
    Frame frame{};
    frame.can_id = id;
    frame.len = static_cast<uint8_t>(data.size());
    std::copy(data.begin(), data.end(), frame.data);
    return frame;
}

// process variant as flexible data rate frame
canfd_frame as_fd(const guppy_util::ISocket::frame& variant) {
    return std::visit( // type anonymous operation on whatever object is inside the variant
        [](const auto& frame) {
            using T = std::decay_t<decltype(frame)>;
            if constexpr (std::is_same_v<T, canfd_frame>) // if frame is already a flexible data rate frame, return it
                return frame;
            canfd_frame out{}; // create flexible data rate frame from classical one
            out.can_id = frame.can_id;
            out.len = frame.len;
            std::copy(frame.data, frame.data + frame.len, out.data);
            return out;
        },
        variant
    );
}

// gtest fixture to run tests with shared setup and teardown logic to initialize ros only once
class RealSocketFixture : public testing::Test {
protected:
    using send_can = guppy_msgs::srv::SendCAN;
    using msg = guppy_msgs::msg::CANFrame;

    std::unique_ptr<guppy_testing::CANPeer> m_peer;
    std::shared_ptr<TestCANTransceiver> m_node;
    std::shared_ptr<rclcpp::Node> m_client_node;
    rclcpp::executors::SingleThreadedExecutor m_executor;

    // testing constants
    canid_t resolved_id_one;
    canid_t resolved_id_two;

    static void SetUpTestSuite() {
        rclcpp::init(0, nullptr); // initialize ros
    }

    static void TearDownTestSuite() {
        rclcpp::shutdown(); // shutdown ros
    }

    // setup the transceiver, fake socket, and client
    void SetUp() override {
        m_peer = std::make_unique<guppy_testing::CANPeer>(interface); // a simple peer socket to send and receive data without dedicated thread
        m_node = std::make_shared<TestCANTransceiver>(std::make_unique<guppy_util::Socket>(interface), rclcpp::NodeOptions{});
        m_client_node = std::make_shared<rclcpp::Node>("can_test_client"); // create client node to call service
        // add nodes to executor so they can be spun by ros
        m_executor.add_node(m_node);
        m_executor.add_node(m_client_node);

        // resolve supplied named ids
        resolved_id_one = m_node->registry().find(test_name_one)->id.id;
        resolved_id_two = m_node->registry().find(test_name_two)->id.id;
    }

    // clean up client and transceiver nodes before destructing them
    void TearDown() override {
        m_executor.remove_node(m_client_node);
        m_executor.remove_node(m_node);
        m_node.reset();
    }

    // execute ros nodes until a given predicate evaluates as true or a timeout is hit
    template <typename Predicate>
    bool spin_until(Predicate predicate, std::chrono::milliseconds timeout = 3s) {
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        // check predicate, if not true spin for 10ms and check again
        // return early if predicate true or repeat until deadline
        while (std::chrono::steady_clock::now() < deadline) {
            if (predicate())
                return true;
            m_executor.spin_some(10ms);
        }
        return predicate();
    }

    // call the 'Send CAN' service and spin all nodes until timeout or the service responds
    std::shared_ptr<send_can::Response> call_send(std::string_view name, std::vector<uint8_t> data) {
        auto client = m_client_node->create_client<send_can>("send_can", guppy_util::quality::volatile_profile);
        EXPECT_TRUE(client->wait_for_service(3s)); // returns true when the service is ready or false on timeout
        // format request to 'Send CAN' service
        auto request = std::make_shared<send_can::Request>();
        request->name = name;
        request->data = std::move(data);
        auto future = client->async_send_request(request); // make request to service
        // blocking call that will spin until service returns, or timeout hits
        if (
            !spin_until(
                [&future]() {
                    return future.wait_for(0s) == std::future_status::ready;
                }
            )
        )
            return nullptr; // return nullptr on timeout
        return future.get(); // otherwise return the response of service call
    }

    // helper subscribes to the the ros can id topic
    std::shared_ptr<rclcpp::Subscription<msg>> subscribe(std::string_view name, std::optional<msg>& out) {
        return m_client_node->create_subscription<msg>(
            guppy_util::format_can_topic(name), guppy_util::quality::volatile_profile,
            [&out](std::shared_ptr<const msg> message) {
                out = *message;
            }
        );
    }

    // send frame over peer socket and spin transceiver till it is received
    template <typename Frame>
    bool deliver(const Frame& frame, std::optional<msg>& out) {
        m_peer->send(frame);
        return spin_until(
            [&]() {
                return out.has_value(); // true when message is received
            }
        );
    }

    // read from bus over socket to see if a frame is waiting
    void expect_on_bus(canid_t id, const std::vector<uint8_t>& data) {
        const auto received = m_peer->read(1s); // await frame for up to a second
        ASSERT_TRUE(received.has_value()) << "nothing arrived on bus";
        const auto frame = as_fd(*received); // reduce optional to flexible frame
        EXPECT_EQ(frame.can_id & CAN_EFF_MASK, id); // ensure received id matches expected id
        EXPECT_TRUE(frame.can_id & CAN_EFF_FLAG) << "expects the extended frame format";
        EXPECT_EQ(frame.len, data.size()); // ensure received data matches expected data
        EXPECT_TRUE(std::equal(data.begin(), data.end(), frame.data));
    }
};

// test if data is sent over socket using 'Send CAN' service
TEST_F(RealSocketFixture, SendFrameToBus) {
    const std::vector<uint8_t> data{0x0B, 0x0E, 0x0E, 0x0F};
    const auto response = call_send(test_name_one, data); // calls 'Send CAN' service and awaits response
    ASSERT_TRUE(response); // expect a response back, no timeout
    EXPECT_TRUE(response->success); // expect the response to be marked successful
    expect_on_bus(resolved_id_one, data); // check that the frame is on the socket bus
}

// test if the send service accepts that maximum payload size
TEST_F(RealSocketFixture, SendAcceptsMaxPayload) {
    const std::vector<uint8_t> data(max_data_length, 0xFF); // create an array of bytes the size of the max data length
    const auto response = call_send(test_name_one, data);
    ASSERT_TRUE(response);
    EXPECT_TRUE(response->success);
    expect_on_bus(resolved_id_one, data);
}

// test if the send service rejects a frame with a payload size greater than the maximum and reports an error
TEST_F(RealSocketFixture, SendServiceReportsSocketFailure) {
    const auto response = call_send(test_name_one, std::vector<uint8_t>(max_data_length + 1, 0xFF)); // send a frame with a payload of a size greater than the max payload length
    ASSERT_TRUE(response);
    EXPECT_FALSE(response->success);
    EXPECT_FALSE(m_peer->read(100ms).has_value()) << "frame reached bus anyway";
}

// test if a classical frame is published and received
TEST_F(RealSocketFixture, PublishesClassicalFrame) {
    std::optional<msg> received;
    auto subscriber = subscribe(test_name_one, received); // create a subscription to a can id topic
    const std::vector<uint8_t> data{0xAB, 0xCD};

    ASSERT_TRUE(deliver(make_frame<can_frame>(resolved_id_one, data), received)); // send frame over socket, blocking until timeout or subscriber received
    EXPECT_EQ(received->can_id, resolved_id_one); // ensure the id of the received frame matches the one that was sent
    EXPECT_EQ(received->len, 2); // ensure the payload length received is the same as the one delivered
    EXPECT_EQ(received->data, data); // ensure the received data matches the data sent
}

#ifdef GUPPY_ENABLE_CAN_FD
// test if a flexible data rate frame is published and received
TEST_F(RealSocketFixture, PublishesFlexibleFrame) {
    std::optional<msg> received;
    auto subscriber = subscribe(test_name_one, received);
    const std::vector<uint8_t> data(32, 0xFF);

    ASSERT_TRUE(deliver(make_frame<canfd_frame>(resolved_id_one, data), received));
    EXPECT_EQ(received->can_id, resolved_id_one);
    EXPECT_EQ(received->len, 32);
    EXPECT_EQ(received->data, data);
}
#endif

// test if data received from two different topics are delivered to different can id topics
TEST_F(RealSocketFixture, MultipleTopicsForDifferentID) {
    std::optional<msg> received_one, received_two;
    auto subscriber_one = subscribe(test_name_one, received_one);
    auto subscriber_two = subscribe(test_name_two, received_two);

    ASSERT_TRUE(deliver(make_frame<can_frame>(resolved_id_one, {0xAA, 0xBB}), received_one));
    EXPECT_FALSE(received_two.has_value()); // ensure the second subscriber hasn't received a frame

    ASSERT_TRUE(deliver(make_frame<can_frame>(resolved_id_two, {0xCC, 0xDD}), received_two));

    EXPECT_EQ(received_one->can_id, resolved_id_one);
    EXPECT_EQ(received_one->data, (std::vector<uint8_t>{0xAA, 0xBB}));
    EXPECT_EQ(received_two->can_id, resolved_id_two);
    EXPECT_EQ(received_two->data, (std::vector<uint8_t>{0xCC, 0xDD}));
}

} // namespace guppy_can
