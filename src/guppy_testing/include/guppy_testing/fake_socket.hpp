#ifndef GUPPY_TESTING_FAKE_SOCKET_HPP
#define GUPPY_TESTING_FAKE_SOCKET_HPP

#include <condition_variable>
#include <deque>
#include <mutex>
#include <vector>
#include <optional>
#include <stdexcept>

#include "guppy_util/socket_interface.hpp"

namespace guppy_testing {

// a fake socket that simulates the function of a real socket for testing
class FakeSocket : public guppy_util::ISocket {
private:
    mutable std::mutex m_mutex; // the sent function is const but needs to hold a lock on the mutex, mutable means it can be changes in a const function
    std::condition_variable m_cv; // conditional variable allows the receiving thread to sleep until a signal is raised or a predicate is reached
    std::deque<frame> m_rx; // simulated frame bus
    std::vector<frame> m_tx; // all received frames
    bool m_stopped = false; // flag to stop blocking receive call
public:
    bool fail_sends = false; // used to simulate a failing call to the service

    // simulates receiving a can frame by adding a new frame the the simulated bus
    void inject(const frame& frame);
    // returns all frames that have been transmitted over simulated bus
    std::vector<frame> sent() const;

    // waits for an incoming CAN frame, overrides default behavior
    std::optional<frame> receive() override;
    // writes a classical frame to the simulated bus
    void send(const can_frame& frame) override;
    // writes a flexible data rate frame to bus
    void send(const canfd_frame& frame) override;

    // stops any receives that are blocking to prevent hanging on shutdown
    void stop() override;

    // write a frame to the transmitted list
    template <typename Frame>
    void record(const Frame& frame) {
        if (fail_sends) // simulates a failing call
            throw std::runtime_error("send failed!");
        std::lock_guard lock(m_mutex);
        m_tx.push_back(frame);
    }
};

} // namespace guppy_testing

#endif // GUPPY_TESTING_FAKE_SOCKET_HPP
