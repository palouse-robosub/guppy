#include "guppy_can/can_transceiver.hpp"

#include <filesystem>
#include <linux/can.h>

#include <exception>
#include <stdexcept>
#include <string_view>
#include <unordered_map>
#include <variant>
#include <string>
#include <utility>

#include <rclcpp/executors.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <ament_index_cpp/get_resource.hpp>

#include "can_xml/xml_parse_extern.hpp"
#include "guppy_util/socket.hpp"
#include "guppy_util/can.hpp"

// defined as cmake option in `guppy_util` package, refer to README to specify option
#ifdef GUPPY_ENABLE_CAN_FD
constexpr size_t max_data_length = CANFD_MAX_DLEN;
#else
constexpr size_t max_data_length = CAN_MAX_DLEN;
#endif

// default interface to be used when 'interface' parameter is not specified
constexpr auto default_interface = "can0";

namespace guppy_can {

// factory to create a metadata registry given a filesystem path using `can_xml` package
CANTransceiver::Registry CANTransceiver::Registry::load(const std::filesystem::path &file) {
    return Registry(can_xml::parse_xml(file));
}

// construct registry from a vector of metadata, mapping the can id and named id to metadata entries
CANTransceiver::Registry::Registry(const std::vector<can_xml::CANIDMeta> entries) : m_entries(std::move(entries)) {
    // reserve exact size of entries
    m_by_id.reserve(m_entries.size());
    m_by_name.reserve(m_entries.size());
    for (size_t i = 0; i < m_entries.size(); ++i) { // iterate over entries
        const auto& entry = m_entries[i];
        if (auto [it, inserted] = m_by_id.emplace(entry.id.id, i); !inserted) // check if already inserted
            throw std::runtime_error("duplicate can id!");
        if (auto [it, inserted] = m_by_name.emplace(entry.name, i); !inserted) // check if already inserted
            throw std::runtime_error("duplicate can id name!");
    }
}

// get pointer to metadata within entries vector by numerical can id, return nullptr if none is found
const can_xml::CANIDMeta* CANTransceiver::Registry::find(canid_t id) const {
    const auto it = m_by_id.find(id);
    return it == m_by_id.cend() ? nullptr : &m_entries[it->second];
}

// get pointer to metadata within entries vector by named can id, return nullptr if none is found
const can_xml::CANIDMeta* CANTransceiver::Registry::find(const std::string& name) const {
    const auto it = m_by_name.find(name);
    return it == m_by_name.cend() ? nullptr : &m_entries[it->second];
}


// constructor with supplied socket to keep non-owning reference for testing, simple initialization
CANTransceiver::CANTransceiver(std::unique_ptr<guppy_util::ISocket> socket, const rclcpp::NodeOptions& options) : rclcpp::Node("can_transceiver", options), m_socket(std::move(socket)) {
    load_registry();
    start_receiver_thread(); // starts the monitoring thread to receive can frames
}

// default constructor used by ros for creating the component, declares the 'interface' parameter.
CANTransceiver::CANTransceiver(const rclcpp::NodeOptions& options) : rclcpp::Node("can_transceiver", options) {
    load_registry();
    declare_parameter<std::string>("interface", default_interface); // declares the interface parameter, supplied via command line or in launch file
    std::string interface;
    get_parameter("interface", interface); // get interface from ros
    // TODO add interface hot-swap back
    create_socket(interface); // create socket using interface parameter
    start_receiver_thread();
}

// destructor that cleans up transceiver resources and stops the monitoring thread
CANTransceiver::~CANTransceiver() {
    stop_receiver_thread();
}

// default implementation, creates a socket given an interface name
void CANTransceiver::create_socket(std::string_view interface) {
    m_socket = std::make_unique<guppy_util::Socket>(interface);
}

// initialization step to load the metadata registry
void CANTransceiver::load_registry() {
    try {
        std::string content, prefix;
        auto found = ament_index_cpp::get_resource("can_ids", "can_xml", content, &prefix); // the `can_xml` package registers the can id metadata xml as a resource in its cmake, retrieve here
        if (!found)
            RCLCPP_FATAL(get_logger(), "resource file not found!");
        std::filesystem::path resource_path = std::filesystem::path(prefix) / "share/ament_index/resource_index/can_ids/can_xml"; // use the prefix to get the filesystem path of the xml file
        m_registry = Registry::load(resource_path); // create the metadata registry from the xml file
    } catch (const std::exception& exception) {
        RCLCPP_FATAL(get_logger(), "failed to create registry, %s", exception.what());
    }
}

// create dedicated monitoring thread to receive and process can frames
void CANTransceiver::start_receiver_thread() {
    m_stop_thread = false;
    m_receiver_thread = std::thread(&CANTransceiver::receive, this);
}

// stop the receiving thread and closes the socket
void CANTransceiver::stop_receiver_thread() {
    m_stop_thread = true; // stops while loop within receive thread
    m_socket->stop(); // shuts down socket to prevent hanging before deconstruction
    if (m_receiver_thread.joinable()) // rejoin thread to return resources when the while loop halts
        m_receiver_thread.join();
}

// creates a ros publisher for a given can id
CANTransceiver::publisher_shared_ptr CANTransceiver::create_id_publisher(const can_xml::CANIDMeta* meta, canid_t id) {
    std::string topic_str;
    if (meta) // if there is associated metadata for the given id, use the name for the topic identifier
        topic_str = guppy_util::format_can_topic(meta->name);
    else // if not, use the numerical id for the topic identifier
        topic_str = guppy_util::format_can_topic(id);
    const auto publisher = create_publisher<guppy_msgs::msg::CANFrame>(topic_str, guppy_util::quality::volatile_profile); // create ros publisher with volatile profile
    m_publishers.emplace(id, publisher); // add associated publisher to map
    RCLCPP_INFO(get_logger(), "created publisher '%s'", topic_str.c_str());
    return publisher;
}

// receiving logic executed in dedicated thread
void CANTransceiver::receive() {
    try {
        while(!m_stop_thread) { // stop while loop if stop flag raised
            auto frame = m_socket->receive(); // blocking call to to socket, returns when frame received or stop file descriptor is raised when socket stopped
            if (!frame) // if frame is nullopt, an empty optional, end the while loop
                break;
            // can receive both classical and flexible data rate frames
            if (const can_frame* classical_frame = std::get_if<can_frame>(&frame.value())) // optional contains a variant, if it a classical can frame, deduce it as that type
                process(*classical_frame);
            else if (const canfd_frame* flexible_frame = std::get_if<canfd_frame>(&frame.value())) // determine if optional contains flexible data rate can frame
                process(*flexible_frame);
        }
    } catch (const std::exception& exception) {
        if (!m_stop_thread)
            RCLCPP_FATAL(get_logger(), "can receiver thread failed: %s", exception.what());
    }
    if (!m_stop_thread)
        RCLCPP_ERROR(get_logger(), "can receiver thread stopped unexpectedly!");
}

// callback to process calls to the `Send CAN` service
void CANTransceiver::send(
    const std::shared_ptr<const send_can::Request>& request,
    const std::shared_ptr<send_can::Response>&      response
) {
#ifdef GUPPY_ENABLE_CAN_FD
    canfd_frame frame{};
#else
    can_frame frame{};
#endif
    auto* meta = m_registry.find(request->name); // check if name has as associated id from metadata registry
    if (!meta) { // if not found, return failure
        RCLCPP_ERROR(get_logger(), "no corresponding id for name '%s'!", request->name.c_str());
        response->success = false;
        return;
    }
    // specify in xml if a CAN ID should use the extended or standard frame format? if done, remove check from tests
    // frame.can_id = meta->id.id & CAN_SFF_MASK; // standard can frame
    frame.can_id = (meta->id.id & CAN_EFF_MASK) | CAN_EFF_FLAG; // extended can frame
    auto length  = static_cast<uint8_t>(request->data.size()); // determine size of payload
    if (length > max_data_length) { // if payload cannot fit within can frame, return failure
        RCLCPP_ERROR(get_logger(), "can payload too large! (%zu bytes)", request->data.size());
        response->success = false;
        return;
    }
    // prepare can frame
    frame.len = length;
    std::memcpy(frame.data, request->data.data(), length);
    try {
        m_socket->send(frame); // attempt send frame, can throw exception
    } catch (std::exception& exception) { // if exception raised, handle as non fatal error and keep service up
        RCLCPP_ERROR(get_logger(), "failed to send message: %s", exception.what());
        response->success = false;
        return;
    }
    response->success = true;
}

} // namespace guppy_can

RCLCPP_COMPONENTS_REGISTER_NODE(guppy_can::CANTransceiver) // register ros component, used in launch file
