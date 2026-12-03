#ifndef GUPPY_UTIL_SOCKET_HPP
#define GUPPY_UTIL_SOCKET_HPP

#include "guppy_util/socket_interface.hpp"

#include <linux/can.h>

#include <optional>
#include <string_view>

namespace guppy_util {

// https://www.kernel.org/doc/html/latest/networking/can.html

// class that manages a can socket and its resources with error handling with non blocking send and receive functions
class Socket : public ISocket {
private:
    // class that owns a file descriptor and will release its resources on destruction
    class FileDescriptor {
    private:
        int m_file_descriptor = -1;
    public:
        // constructor to initialize the file descriptor wrapper with an existing file descriptor
        explicit FileDescriptor(int file_descriptor);
        // destructor to close the associated file descriptor and release its resources
        ~FileDescriptor();

        FileDescriptor(const FileDescriptor&) = delete;
        FileDescriptor& operator=(const FileDescriptor&) = delete;

        // return the underlying file descriptor without transferring ownership
        [[nodiscard]] int get() const noexcept;
    };

    FileDescriptor m_shutdown;

    // wait for either a can frame to become available or a shutdown signal to be raised
    bool wait() const;
    // retrieve the maximum transmission unit of the specified can network interface
    int get_interface_mtu(std::string_view interface) const;
protected:
    FileDescriptor m_socket;
public:
    // constructor to initialize a can socket for a given network interface
    explicit Socket(std::string_view interface);

    Socket(const Socket&) = delete;
    Socket& operator=(const Socket&) = delete;

    // send a classical can frame through the socket
    void send(const can_frame& frame) override;
    // send a can fd frame through the socket
    void send(const canfd_frame& frame) override;

    // receive the next available can frame, return an empty optional when shutdown is requested
    [[nodiscard]] std::optional<frame> receive() override;

    // signal the shutdown event descriptor to interrupt a pending receive operation
    void stop() override;
};

} // namespace guppy_util

#endif // GUPPY_UTIL_SOCKET_HPP
