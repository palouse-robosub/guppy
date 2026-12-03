#ifndef GUPPY_CAN_CAN_TRANSCEIVER_HPP
#define GUPPY_CAN_CAN_TRANSCEIVER_HPP

#include <memory>
#include <thread>
#include <atomic>
#include <vector>
#include <unordered_map>
#include <filesystem>
#include <string_view>

#include <rclcpp/node.hpp>
#include <rclcpp/node_options.hpp>
#include <rclcpp/logging.hpp>

#include "guppy_util/quality.hpp"
#include "guppy_util/socket_interface.hpp"
#include "guppy_msgs/msg/can_frame.hpp"
#include "guppy_msgs/srv/send_can.hpp"
#include "can_xml/common.hpp"
#include "can_xml/format.hpp"

namespace guppy_can {

// ros node managing the 'Send CAN' service and publishing can frames to ros received over the supplied can socket
class CANTransceiver : public rclcpp::Node {
protected:
// loads can id metadata using `can_xml` package and provides quick lookup
class Registry {
public:
    static Registry load(const std::filesystem::path& file); // registry factory loading data from a filesystem path
    Registry(const std::vector<can_xml::CANIDMeta> entries);
    Registry() = default;
    const can_xml::CANIDMeta* find(canid_t id) const; // find metadata by numerical id
    const can_xml::CANIDMeta* find(const std::string& name) const; // find metadata by named id
private:
    std::vector<can_xml::CANIDMeta> m_entries; // list of metadata objects
    std::unordered_map<canid_t, size_t> m_by_id; // maps an entry index to a can id
    std::unordered_map<std::string, size_t> m_by_name; // maps an entry index to a named id
};

    using publisher_shared_ptr = std::shared_ptr<rclcpp::Publisher<guppy_msgs::msg::CANFrame>>;
    using send_can = guppy_msgs::srv::SendCAN;

    std::unique_ptr<guppy_util::ISocket> m_socket; // socket object that manages the linux file descriptor
    std::thread m_receiver_thread; // dedicated thread to monitor can interface
    std::atomic<bool> m_stop_thread{false}; // signal to receive thread to stop running

    std::unordered_map<canid_t, publisher_shared_ptr> m_publishers; // associates a publisher/topic with a unique can id
    Registry m_registry{}; // can id metadata

    // creates the 'Send CAN' service (under the identifier 'send_can') to forward data over the can bus
    const std::shared_ptr<const rclcpp::Service<send_can>> m_send_service = create_service<send_can>(
        "send_can",
        [this](
            const std::shared_ptr<send_can::Request>&  request,
            const std::shared_ptr<send_can::Response>& response
        ) {
            this->send(request, response);
        },
        guppy_util::quality::volatile_profile
    );
public:
    CANTransceiver(std::unique_ptr<guppy_util::ISocket> socket, const rclcpp::NodeOptions& options); // supply socket to keep non-owning reference
    CANTransceiver(const rclcpp::NodeOptions& options);
    ~CANTransceiver(); // socket manages it's own destruction

    // transceiver factory that creates a new transceiver with a specified socket type
    template<typename Socket>
    static std::shared_ptr<CANTransceiver> create(const rclcpp::NodeOptions& options) {
        auto node = std::make_shared<CANTransceiver>(options);
        std::string interface;
        node->declare_parameter<std::string>("interface", interface);
        node->m_socket = std::make_unique<Socket>(interface);
        node->start_receiver_thread();
        return node;
    }
protected:
    // create a socket given an interface name, overridden in testing to use a different socket type
    virtual void create_socket(std::string_view interface);
    // load id metadata from `can_xml` package
    void load_registry();

    // start and stop thread monitoring the can interface and receiving incoming can frames
    void start_receiver_thread();
    void stop_receiver_thread();

    // creates a ros publisher for a given can id
    publisher_shared_ptr create_id_publisher(const can_xml::CANIDMeta* meta, canid_t id);

    // receiving logic executed in dedicated thread
    void receive();

    // callback to process calls to the `Send CAN` service
    void send(
        const std::shared_ptr<const send_can::Request>& request,
        const std::shared_ptr<send_can::Response>&      response
    );

    // publishes data from can frame to ros topic
    template <typename Frame>
    void publish_frame(publisher_shared_ptr& publisher, const Frame& frame, const can_xml::CANIDMeta* meta) const {
        // create CANFrame message object
        guppy_msgs::msg::CANFrame msg;
        msg.can_id = frame.can_id;
        msg.len    = frame.len;
        msg.data.assign(frame.data, frame.data + frame.len);
        msg.stamp = this->now();
        publisher->publish(msg);
        if (!meta || meta->data_type == can_xml::MessageDataType::Unspecified)
            // want pretty printing of bytes like this project? https://github.com/ChrSteinert/ArrayPrinter
            RCLCPP_DEBUG(this->get_logger(), can_xml::format(frame, can_xml::MessageDataType::Unspecified).c_str());
        else
            RCLCPP_DEBUG(this->get_logger(), can_xml::format(frame, meta->data_type).c_str());
    }

    // process received frame, will use/create an associated topic to publish unless marked to not publish in registry
    template <typename Frame>
    void process(const Frame& frame) {
        const auto* meta = m_registry.find(frame.can_id); // find associated metadata in id registry
        if (meta && !meta->ros_publish) // if ros_publish is false, don't publish
            return;
        auto it = m_publishers.find(frame.can_id); // check if id has associated topic/publisher
        if (it == m_publishers.end()) { // if no associated id
            if (auto publisher = create_id_publisher(meta, frame.can_id)) // lazily create publisher
                publish_frame(publisher, frame, meta);
            else
                RCLCPP_ERROR(this->get_logger(), "failed to create publisher for id '%x'", frame.can_id);
            return;
        }
        publish_frame(it->second, frame, meta); // use publisher if found
    }
};

}

#endif // GUPPY_CAN_CAN_TRANSCEIVER
