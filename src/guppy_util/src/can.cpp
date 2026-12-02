#include "guppy_util/can.hpp"

#include <sstream>
#include <ios>
#include <iomanip>

namespace guppy_util {

// helper to format a can topic identifier in the expected format given a named id
// i.e. "CurrentState" returns "/can/CurrentState"
[[maybe_unused]] std::string format_can_topic(std::string_view name) {
    static constexpr const auto base_name = "/can/";
    std::stringstream stream;
    stream << base_name << name;
    return stream.str();
}

// helper to format a can topic identifier in the expected format given a numerical id
// i.e. 0x8 returns "/can/unknown/id_0x00000008"
[[maybe_unused]] std::string format_can_topic(canid_t id) {
    static constexpr const auto base_id = "/can/unkown/id_0x";
    std::stringstream stream;
    stream << base_id << std::hex << std::setfill('0') << std::setw(8) << id;
    return stream.str();
}

}    // namespace guppy_util
