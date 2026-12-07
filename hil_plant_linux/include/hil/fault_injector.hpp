#ifndef HIL_FAULT_INJECTOR_HPP
#define HIL_FAULT_INJECTOR_HPP

#include <array>
#include <cstdint>
#include <deque>
#include <random>
#include <vector>

namespace hil {

struct FaultConfig {
    double tx_delay_ms{0.0};            // Artificial bus transmission delay [ms]
    double drop_rate{0.0};              // Random TX frame drop probability [0, 1]
    double speed_noise_std_rads{0.0};   // Gaussian speed measurement noise std [rad/s]
    double pos_noise_std_rad{0.0};      // Gaussian position measurement noise std [rad]

    double step_load_torque_nm{0.0};    // External step load disturbance [Nm]
    double step_load_start_s{0.0};      // Start time for step load [s]
    double step_load_duration_s{0.0};   // 0 = persistent after start; >0 = pulse duration [s]

    bool mute_tx{false};                // Suppress outgoing 0x101 frames
    double mute_start_s{0.0};
    double mute_duration_s{0.0};        // 0 = persistent after start

    bool corrupt_crc{false};            // Flip CRC8 bits on outgoing frames
    bool freeze_rolling_counter{false}; // Freeze 4-bit rolling counter on outgoing frames
    double corrupt_start_s{0.0};
    double corrupt_duration_s{0.0};     // 0 = persistent after start

    uint32_t rng_seed{42U};
};

class FaultInjector {
public:
    explicit FaultInjector(const FaultConfig& config);

    /// True if any fault injection mechanism is currently active at sim_time_s.
    bool is_fault_active(double sim_time_s) const noexcept;

    /// Returns active external shaft load torque disturbance [Nm] at sim_time_s.
    double active_load_torque(double sim_time_s) const noexcept;

    /// Inject configured zero-mean Gaussian measurement noise into sensor values.
    void apply_sensor_noise(double& speed_rads, double& pos_rad);

    /// Apply mute, random drop, rolling counter freeze, CRC corruption, and delay queue.
    /// Ready frames (0 or more) are appended to out_ready_frames.
    void process_tx_frame(double sim_time_s,
                          uint16_t can_id,
                          const std::array<uint8_t, 8>& clean_frame,
                          std::vector<std::array<uint8_t, 8>>& out_ready_frames);

    /// Flush any delayed frames whose release timestamp has arrived without adding a new frame.
    void flush_due_frames(double sim_time_s,
                          std::vector<std::array<uint8_t, 8>>& out_ready_frames);

    const FaultConfig& config() const noexcept { return config_; }

private:
    struct DelayedFrame {
        double release_time_s{0.0};
        std::array<uint8_t, 8> payload{};
    };

    static bool in_window(double now_s, double start_s, double duration_s) noexcept;

    FaultConfig config_;
    std::mt19937 rng_;
    std::uniform_real_distribution<double> uniform_dist_{0.0, 1.0};
    std::normal_distribution<double> normal_dist_{0.0, 1.0};
    std::deque<DelayedFrame> delay_queue_;
    bool frozen_counter_captured_{false};
    uint8_t frozen_counter_val_{0U};
};

}  // namespace hil

#endif  // HIL_FAULT_INJECTOR_HPP
