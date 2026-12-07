#ifndef HIL_SOCKETCAN_INTERFACE_HPP
#define HIL_SOCKETCAN_INTERFACE_HPP

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace hil {

struct RawCanFrame {
    uint32_t can_id{0U};
    uint8_t dlc{0U};
    std::array<uint8_t, 8> data{};
};

/// RAII Linux SocketCAN RAW interface supporting vcan0, can0, etc.
class SocketCanInterface {
public:
    SocketCanInterface() = default;
    ~SocketCanInterface();

    SocketCanInterface(const SocketCanInterface&) = delete;
    SocketCanInterface& operator=(const SocketCanInterface&) = delete;

    /// Open and bind SocketCAN interface. If filter_can_id != 0, apply standard 11-bit RX filter.
    bool open(const std::string& interface_name,
              uint32_t filter_can_id,
              std::string& error_out);

    void close() noexcept;
    bool is_open() const noexcept { return sock_fd_ >= 0; }

    /// Send a standard 11-bit CAN frame.
    bool send_frame(uint32_t can_id,
                    const std::array<uint8_t, 8>& data,
                    uint8_t dlc,
                    std::string& error_out) const;

    /// Drain all currently queued non-blocking RX frames from the kernel socket buffer.
    bool receive_all(std::vector<RawCanFrame>& out_frames, std::string& error_out) const;

private:
    int sock_fd_{-1};
    std::string interface_name_;
};

}  // namespace hil

#endif  // HIL_SOCKETCAN_INTERFACE_HPP
