#include "hil/socketcan_interface.hpp"

#include <fcntl.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>

namespace hil {

SocketCanInterface::~SocketCanInterface() {
    close();
}

bool SocketCanInterface::open(const std::string& interface_name,
                              uint32_t filter_can_id,
                              std::string& error_out) {
    close();

    const int fd = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (fd < 0) {
        error_out = "socket(PF_CAN) failed: " + std::string(std::strerror(errno));
        return false;
    }

    const unsigned int if_index = ::if_nametoindex(interface_name.c_str());
    if (if_index == 0U) {
        error_out = "Interface '" + interface_name + "' not found: " +
                    std::string(std::strerror(errno));
        ::close(fd);
        return false;
    }

    if (filter_can_id != 0U) {
        struct can_filter filter{};
        filter.can_id = filter_can_id & CAN_SFF_MASK;
        filter.can_mask = CAN_SFF_MASK | CAN_EFF_FLAG | CAN_RTR_FLAG;
        if (::setsockopt(fd, SOL_CAN_RAW, CAN_RAW_FILTER, &filter, sizeof(filter)) < 0) {
            error_out = "setsockopt(CAN_RAW_FILTER) failed: " + std::string(std::strerror(errno));
            ::close(fd);
            return false;
        }
    }

    const int flags = ::fcntl(fd, F_GETFL, 0);
    if (flags < 0 || ::fcntl(fd, F_SETFL, flags | O_NONBLOCK) < 0) {
        error_out = "fcntl(O_NONBLOCK) failed: " + std::string(std::strerror(errno));
        ::close(fd);
        return false;
    }

    struct sockaddr_can addr{};
    addr.can_family = AF_CAN;
    addr.can_ifindex = static_cast<int>(if_index);

    if (::bind(fd, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) < 0) {
        error_out = "bind('" + interface_name + "') failed: " + std::string(std::strerror(errno));
        ::close(fd);
        return false;
    }

    sock_fd_ = fd;
    interface_name_ = interface_name;
    return true;
}

void SocketCanInterface::close() noexcept {
    if (sock_fd_ >= 0) {
        ::close(sock_fd_);
        sock_fd_ = -1;
    }
    interface_name_.clear();
}

bool SocketCanInterface::send_frame(uint32_t can_id,
                                    const std::array<uint8_t, 8>& data,
                                    uint8_t dlc,
                                    std::string& error_out) const {
    if (sock_fd_ < 0) {
        error_out = "SocketCAN interface is not open";
        return false;
    }
    if (dlc > 8U) {
        error_out = "Classical CAN DLC cannot exceed 8";
        return false;
    }

    struct can_frame frame{};
    frame.can_id = can_id & CAN_SFF_MASK;
    frame.can_dlc = dlc;
    std::memcpy(frame.data, data.data(), dlc);

    const ssize_t nbytes = ::write(sock_fd_, &frame, sizeof(frame));
    if (nbytes != static_cast<ssize_t>(sizeof(frame))) {
        error_out = "write('" + interface_name_ + "') failed: " + std::string(std::strerror(errno));
        return false;
    }
    return true;
}

bool SocketCanInterface::receive_all(std::vector<RawCanFrame>& out_frames,
                                     std::string& error_out) const {
    if (sock_fd_ < 0) {
        error_out = "SocketCAN interface is not open";
        return false;
    }

    while (true) {
        struct can_frame frame{};
        const ssize_t nbytes = ::read(sock_fd_, &frame, sizeof(frame));
        if (nbytes < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                return true;
            }
            error_out = "read('" + interface_name_ + "') failed: " +
                        std::string(std::strerror(errno));
            return false;
        }
        if (nbytes != static_cast<ssize_t>(sizeof(frame))) {
            continue;
        }
        // Ignore extended, RTR, or error frames
        if ((frame.can_id & (CAN_EFF_FLAG | CAN_RTR_FLAG | CAN_ERR_FLAG)) != 0U) {
            continue;
        }

        RawCanFrame raw{};
        raw.can_id = frame.can_id & CAN_SFF_MASK;
        raw.dlc = frame.can_dlc;
        const std::size_t copy_len = (frame.can_dlc <= 8U) ? frame.can_dlc : 8U;
        std::memcpy(raw.data.data(), frame.data, copy_len);
        out_frames.push_back(raw);
    }
}

}  // namespace hil
