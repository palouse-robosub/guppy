#ifndef GUPPY_UTIL_CAN_HPP
#define GUPPY_UTIL_CAN_HPP

#include <linux/can.h>

#include <string_view>

namespace guppy_util {

// helper to format a can topic identifier in the expected format given a named id
// i.e. "CurrentState" returns "/can/CurrentState"
std::string format_can_topic(std::string_view name);

// helper to format a can topic identifier in the expected format given a numerical id
// i.e. 0x8 returns "/can/unknown/id_0x8"
std::string format_can_topic(canid_t id);

} // namespace guppy_util

#endif // GUPPY_UTIL_CAN_HPP
