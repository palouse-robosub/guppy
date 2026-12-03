#ifndef GUPPY_TESTING_CAN_PEER_HPP
#define GUPPY_TESTING_CAN_PEER_HPP

#include <chrono>
#include <optional>

#include "guppy_util/socket.hpp"

namespace guppy_testing {

// timeout based read from can socket, used to monitor interface without spinning up dedicated thread
class CANPeer : public guppy_util::Socket {
public:
    using Socket::Socket; // uses socket constructor

    // blocking read on bus with timeout, returns nullopt on timeout
    std::optional<frame> read(std::chrono::milliseconds timeout);
};

} // namespace guppy_testing

#endif
