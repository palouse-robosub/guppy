#include "guppy_testing/fake_socket.hpp"

#include <variant>

namespace guppy_testing {

// simulates receiving a can frame by adding a new frame the the simulated bus
void FakeSocket::inject(const frame& frame) {
    {
        std::lock_guard lock(m_mutex); // get mutex to edit the received queue
        m_rx.push_back(frame); // add frame to queue
    }
    m_cv.notify_one(); // notifies a waiting threads that data is available
}

// returns all frames that have been transmitted over simulated bus
std::vector<FakeSocket::frame> FakeSocket::sent() const {
    std::lock_guard lock(m_mutex);
    return m_tx;
}

// waits for an incoming CAN frame, overrides default behavior
std::optional<FakeSocket::frame> FakeSocket::receive() {
    std::unique_lock lock(m_mutex);
    m_cv.wait( // waits until a predicate is met, temporarily releases the mutex while waiting
        lock,
        [this]() {
            return m_stopped || !m_rx.empty(); // stop waiting when stopped flag is raised or a can frame arrives on the bus
        }
    );
    if (m_stopped) // throw error if exited because stop flag was raised
        throw std::runtime_error("socket stopped!");
    auto frame = m_rx.front(); // get frame from front of bus
    m_rx.pop_front(); // remove that frame
    return frame;
}

// writes a classical frame to the simulated bus
void FakeSocket::send(const can_frame& frame) {
    record(frame);
}

// writes a flexible data rate frame to bus
void FakeSocket::send(const canfd_frame& frame) {
    record(frame);
};

// stops any receives that are blocking to prevent hanging on shutdown
void FakeSocket::stop() {
    {
        std::lock_guard lock(m_mutex);
        m_stopped = true;
    }
    m_cv.notify_all();
}

} // namespace guppy_testing
