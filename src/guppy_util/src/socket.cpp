#include "guppy_util/socket.hpp"

#include <sys/ioctl.h>
#include <sys/socket.h>
#include <linux/can/raw.h>
#include <bits/sockaddr.h>
#include <fcntl.h>
#include <net/if.h>
#include <unistd.h>
#include <sys/eventfd.h>
#include <sys/poll.h>

#include <cerrno>
#include <stdexcept>
#include <system_error>
#include <cstring>
#include <string>

// defined as cmake option in `guppy_util` package, refer to README to specify option
#ifdef GUPPY_ENABLE_CAN_FD
constexpr size_t expected_interface_mtu = CANFD_MTU;
#else
constexpr size_t expected_interface_mtu = CAN_MTU;
#endif

namespace guppy_util {

// nested class

// constructor to initialize the file descriptor wrapper with an existing file descriptor
Socket::FileDescriptor::FileDescriptor(int file_descriptor) : m_file_descriptor(file_descriptor) { }

// destructor to close the associated file descriptor and release its resources
Socket::FileDescriptor::~FileDescriptor() {
    // https://www.man7.org/linux/man-pages/man2/close.2.html
    if (m_file_descriptor != -1)
        close(m_file_descriptor);
}

// return the underlying file descriptor without transferring ownership
int Socket::FileDescriptor::get() const noexcept {
    return m_file_descriptor;
}

// public members

// constructor to initialize a can socket for a given network interface
Socket::Socket(std::string_view interface) : m_shutdown(eventfd(0, EFD_CLOEXEC | EFD_NONBLOCK)), m_socket(socket(PF_CAN, SOCK_RAW | SOCK_NONBLOCK | SOCK_CLOEXEC, CAN_RAW)) {
    /*
     * EFD_CLOEXEC will automatically close the file descriptor if the process executes another program using exec().
     * EFD_NONBLOCK will make read and write operations non-blocking. if an operation cannot proceed immediately, it returns -1 and sets errno to EAGAIN.
     *
     * SOCK_RAW will receive CAN frames directly.
     * SOCK_NONBLOCK will prevent socket operations from blocking indefinitely
     * SOCK_CLOEXEC will prevent the socket from leaking into executed programs.
     */

    // https://www.man7.org/linux/man-pages/man2/socket.2.html
    if (m_socket.get() < 0)
        throw std::system_error(errno, std::generic_category(), "failed to create can socket!");
    // https://www.man7.org/linux/man-pages/man2/eventfd.2.html
    if (m_shutdown.get() < 0)
        throw std::system_error(errno, std::generic_category(), "failed to create shutdown file descriptor!");

    // https://www.man7.org/linux/man-pages/man7/netdevice.7.html
    struct ifreq interface_request{};
    if (interface.empty() || interface.size() >= IFNAMSIZ)
        throw std::invalid_argument("invalid interface name");
    if (int mtu = get_interface_mtu(interface); mtu < static_cast<int>(expected_interface_mtu))
        throw std::invalid_argument("interface not does not meet expected mtu of " + std::to_string(expected_interface_mtu) + ", got " + std::to_string(mtu));

    std::copy(interface.begin(), interface.end(), std::begin(interface_request.ifr_name));

    // https://www.man7.org/linux/man-pages/man2/ioctl.2.html
    if (ioctl(m_socket.get(), SIOCGIFINDEX, &interface_request) == -1)
        throw std::system_error(errno, std::generic_category(), "failed to get interface index!");

    // prepare socket address using the resolved network interface index
    struct sockaddr_can socket_address{};
    socket_address.can_family = static_cast<sa_family_t>(AF_CAN);
    socket_address.can_ifindex = interface_request.ifr_ifindex;

    // https://www.man7.org/linux/man-pages/man2/bind.2.html
    if (bind(m_socket.get(), reinterpret_cast<struct sockaddr *>(&socket_address), sizeof(socket_address)) == -1)
        throw std::system_error(errno, std::generic_category(), "failed to bind address to can socket!");

    // enable reception of can fd frames in addition to classical can frames
    constexpr int enable_canfd = 1;
    if (setsockopt(m_socket.get(), SOL_CAN_RAW, CAN_RAW_FD_FRAMES, &enable_canfd, sizeof(enable_canfd)) == -1)
        throw std::system_error(errno, std::generic_category(), "failed to enable can fd frames!");
}

// send a classical can frame through the socket
void Socket::send(const can_frame& frame) {
    const auto size = write(m_socket.get(), &frame, CAN_MTU);
    if (size == -1)
        throw std::system_error(errno, std::generic_category(), "failed to send classical can frame!");
    if (size != CAN_MTU)
        throw std::runtime_error("incomplete classical can frame write!");
}

// send a can fd frame through the socket
void Socket::send(const canfd_frame& frame) {
    const auto size = write(m_socket.get(), &frame, CANFD_MTU);
    if (size == -1)
        throw std::system_error(errno, std::generic_category(), "failed to send can fd frame!");
    if (size != CANFD_MTU)
        throw std::runtime_error("incomplete can fd frame write!");
}

// receive the next available can frame, return an empty optional when shutdown is requested
std::optional<Socket::frame> Socket::receive() {
    while (true) {
        if (!wait()) // stop receiving if shutdown is signaled
            return std::nullopt;
        struct canfd_frame flexible_frame{};
        const auto size = read(m_socket.get(), &flexible_frame, CANFD_MTU);
        // https://www.man7.org/linux/man-pages/man2/read.2.html
        if (size == -1) {
            if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) // retry if no data is available or the read was interrupted
                continue;
            throw std::system_error(errno, std::generic_category(), "failed to read from can socket!");
        }
        if (size == CAN_MTU) { // determine if received frame is a classical can frame
            can_frame classical_frame{};
            std::memcpy(&classical_frame, &flexible_frame, CAN_MTU);
            return classical_frame;
        }
        if (size == CANFD_MTU) // determine if received frame is a can fd frame
            return flexible_frame;
        throw std::runtime_error("unexpected can frame size!");
    }
}

// signal the shutdown event descriptor to interrupt a pending receive operation
void Socket::stop() {
    const uint64_t value = 1;
    const auto size = write(m_shutdown.get(), &value, sizeof(value));
    if (size == -1 && errno != EAGAIN) // ignore EAGAIN if the shutdown event is already signalled
        throw std::system_error(errno, std::generic_category(), "failed to signal socket shutdown!");
}

// private members

// wait for either a can frame to become available or a shutdown signal to be raised
bool Socket::wait() const {
    struct pollfd poll_requests[2]{};

    // configure polling for incoming can frames
    poll_requests[0].fd = m_socket.get();
    poll_requests[0].events = POLLIN;

    // configure polling for the shutdown event descriptor
    poll_requests[1].fd = m_shutdown.get();
    poll_requests[1].events = POLLIN;

    while (true) {
        // https://www.man7.org/linux/man-pages/man2/poll.2.html
        const int result = ppoll(poll_requests, 2, nullptr, nullptr);
        if (result == -1) {
            if (errno != EINTR)
                throw std::system_error(errno, std::generic_category(), "failed to wait for can frame!");
            continue; // retry if polling was interrupted by a signal
        }
        if (poll_requests[1].revents & POLLIN)
            return false; // shutdown signal received
        if (poll_requests[0].revents & POLLIN)
            return true; // can frame in buffer
        if ((poll_requests[0].revents | poll_requests[1].revents) & (POLLERR | POLLHUP | POLLNVAL))
            throw std::runtime_error("can socket poll error!");
    }
}

// retrieve the maximum transmission unit of the specified can network interface
int Socket::get_interface_mtu(std::string_view interface) const {
    struct ifreq interface_request{};
    std::copy(interface.begin(), interface.end(), std::begin(interface_request.ifr_name)); // copy interface name into request structure
    if (ioctl(m_socket.get(), SIOCGIFMTU, &interface_request) == -1)
        throw std::system_error(errno, std::generic_category(), "failed to get interface mtu!");
    return interface_request.ifr_mtu; // return interface mtu
}

} // namespace guppy_util
