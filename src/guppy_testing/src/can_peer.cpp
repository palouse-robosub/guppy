#include "guppy_testing/can_peer.hpp"

#include <poll.h>

#include <cerrno>
#include <system_error>

namespace guppy_testing {

// blocking read on bus with timeout, returns nullopt on timeout
std::optional<CANPeer::frame> CANPeer::read(std::chrono::milliseconds timeout) {
    pollfd descriptor{m_socket.get(), POLLIN, 0};
    const auto result = poll(&descriptor, 1, static_cast<int>(timeout.count()));
    if (result == 0)
        return std::nullopt;
    if (result < 0)
        throw std::system_error(errno, std::generic_category(), "poll failed");
    return receive();
}

} // namespace guppy_testing
