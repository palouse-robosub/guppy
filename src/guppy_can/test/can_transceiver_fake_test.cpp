#include <linux/can.h>
#include <gtest/gtest.h>

#include <algorithm>

#include <rclcpp/node_options.hpp>
#include <rclcpp/executors.hpp>

#include "guppy_can/can_transceiver.hpp"
#include "guppy_util/socket_interface.hpp"
#include "guppy_util/can.hpp"
#include "guppy_testing/fake_socket.hpp"

using namespace std::chrono_literals;

// defined as cmake option in `guppy_util` package, refer to README to specify option
#ifdef GUPPY_ENABLE_CAN_FD
constexpr size_t max_data_length = CANFD_MAX_DLEN;
using max_frame = canfd_frame;
#else
constexpr size_t max_data_length = CAN_MAX_DLEN;
using max_frame = can_frame;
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
class FakeSocketFixture : public testing::Test {
protected:
    using send_can = guppy_msgs::srv::SendCAN;
    using msg = guppy_msgs::msg::CANFrame;

    guppy_testing::FakeSocket* m_socket = nullptr;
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
        auto socket = std::make_unique<guppy_testing::FakeSocket>();
        m_socket = socket.get(); // get non-owning pointer to socket
        m_node = std::make_shared<TestCANTransceiver>(std::move(socket), rclcpp::NodeOptions{}); // construct transceiver node, socket ownership transferred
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
        m_client_node.reset();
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
        return predicate(); // return result of predicate, false on timeout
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

    // continously add frame to fake socket bus until it is processed (when out has a message, received in subscribe callback above)
    template <typename Frame>
    bool deliver(const Frame& frame, std::optional<msg>& out) {
        // inject frame onto socket bus while not received by subscriber or until timeout while executing ros nodes
        return spin_until(
            [&]() {
                if (!out.has_value())
                    m_socket->inject(frame);
                return out.has_value();
            }
        );
    }

    // check that expected can frame was recorded fake socket, simulates send
    void expect_sent(canid_t id, const std::vector<uint8_t>& data) {
        const auto sent = m_socket->sent(); // get all sent frames
        ASSERT_EQ(sent.size(), 1U); // check only one message was sent
        const auto frame = as_fd(sent.front()); // get the front frame as a flexible data rate frame
        EXPECT_EQ(frame.can_id & CAN_EFF_MASK, id); // ensure the can ids match
        EXPECT_TRUE(frame.can_id | CAN_EFF_FLAG) << "expects the extended frame format"; // enforce extended frame format (29-bit identifier)
        EXPECT_EQ(frame.len, data.size()); // ensure payloads size matches expected size
        EXPECT_TRUE(std::equal(data.begin(), data.end(), frame.data)); // ensure payload is the same as expected
    }
};

// test if data is sent over simulated socket using 'Send CAN' service
TEST_F(FakeSocketFixture, SendFrameToSocket) {
    const std::vector<uint8_t> data{0x0B, 0x0E, 0x0E, 0x0F};
    const auto response = call_send(test_name_one, data); // calls 'Send CAN' service and awaits response
    ASSERT_TRUE(response); // expect a response back, no timeout
    EXPECT_TRUE(response->success); // expect the response to be marked as successful
    expect_sent(resolved_id_one, data); // check that frame was recorded as sent by socket
}

// test if the send service accepts that maximum payload size
TEST_F(FakeSocketFixture, SendAcceptsMaxPayload) {
    const std::vector<uint8_t> data(max_data_length, 0xFF); // create an array of bytes the size of the max data length
    const auto response = call_send(test_name_one, data); // call the 'Send CAN' service
    ASSERT_TRUE(response); // ensure a response was received
    EXPECT_TRUE(response->success); // ensure the send was successful
    expect_sent(resolved_id_one, data); // check that the frame was recorded and sent by the socket
}

// test if the send service rejects a frame with a payload size greater than the maximum
TEST_F(FakeSocketFixture, SendRejectsOversizedPayload) {
    const auto response = call_send(test_name_one, std::vector<uint8_t>(max_data_length + 1, 0xFF)); // send a frame with a payload of a size greater than the max payload length
    ASSERT_TRUE(response); // assert that a response was received, no timeout
    EXPECT_FALSE(response->success); // ensure that the send was unsuccessful
    EXPECT_TRUE(m_socket->sent().empty()) << "frame reached socket anyway"; // ensure that no frame was sent by the socket
}

// test if the send service will report a failure
TEST_F(FakeSocketFixture, SendServiceReportsSocketFailure) {
    m_socket->fail_sends = true; // set the test socket to fail
    const auto response = call_send(test_name_one, {0x01});
    ASSERT_TRUE(response); // assert that a failed response is returned
    EXPECT_FALSE(response->success);
}

// test if a classical frame is published and received
TEST_F(FakeSocketFixture, PublishesClassicalFrame) {
    std::optional<msg> received;
    auto subscriber = subscribe(test_name_one, received); // create a subscription to a can id topic
    const std::vector<uint8_t> data{0xAB, 0xCD};

    ASSERT_TRUE(deliver(make_frame<can_frame>(resolved_id_one, data), received)); // simulate sending frame over socket, blocking until timeout or subscriber received
    EXPECT_EQ(received->can_id, resolved_id_one); // ensure the id of the received frame matches the one that was sent
    EXPECT_EQ(received->len, 2); // ensure the payload length received is the same as the one delivered
    EXPECT_EQ(received->data, data); // ensure the received data matches the data sent
}

#ifdef GUPPY_ENABLE_CAN_FD
// test if a flexible data rate frame is published and received
TEST_F(FakeSocketFixture, PublishesFlexibleFrame) {
    std::optional<msg> received;
    auto subscriber = subscribe(test_name_one, received);
    const std::vector<uint8_t> data(32, 0xFF);

    ASSERT_TRUE(deliver(make_frame<canfd_frame>(resolved_id_one, data), received));
    EXPECT_EQ(received->can_id, resolved_id_one);
    EXPECT_EQ(received->len, 32);
    EXPECT_EQ(received->data, data);
}
#endif

// test if a maximum length frame is published
TEST_F(FakeSocketFixture, PublishesMaxLengthFrame) {
    std::optional<msg> received;
    auto subscriber = subscribe(test_name_one, received);
    const std::vector<uint8_t> data(max_data_length, 0xFF);

    ASSERT_TRUE(deliver(make_frame<max_frame>(resolved_id_one, data), received));
    EXPECT_EQ(received->can_id, resolved_id_one);
    EXPECT_EQ(received->len, max_data_length);
    EXPECT_EQ(received->data, data);
}

// test if data received from two different topics are delivered to different can id topics
TEST_F(FakeSocketFixture, MultipleTopicsForDifferentID) {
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
