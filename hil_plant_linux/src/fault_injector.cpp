#include "hil/fault_injector.hpp"

#include <cmath>
#include <stdexcept>

#include "hil/can_protocol.hpp"
#include "hil/servo_plant.hpp"

namespace hil {

FaultInjector::FaultInjector(const FaultConfig& config)
    : config_(config), rng_(config.rng_seed) {
    if (!std::isfinite(config_.tx_delay_ms) || config_.tx_delay_ms < 0.0) {
        throw std::invalid_argument("FaultConfig.tx_delay_ms must be >= 0");
    }
    if (!std::isfinite(config_.drop_rate) || config_.drop_rate < 0.0 || config_.drop_rate > 1.0) {
        throw std::invalid_argument("FaultConfig.drop_rate must be in [0, 1]");
    }
    if (!std::isfinite(config_.speed_noise_std_rads) || config_.speed_noise_std_rads < 0.0) {
        throw std::invalid_argument("FaultConfig.speed_noise_std_rads must be >= 0");
    }
    if (!std::isfinite(config_.pos_noise_std_rad) || config_.pos_noise_std_rad < 0.0) {
        throw std::invalid_argument("FaultConfig.pos_noise_std_rad must be >= 0");
    }
}

bool FaultInjector::in_window(double now_s, double start_s, double duration_s) noexcept {
    if (now_s < start_s) {
        return false;
    }
    if (duration_s <= 0.0) {
        return true;
    }
    return now_s < (start_s + duration_s);
}

bool FaultInjector::is_fault_active(double sim_time_s) const noexcept {
    if (config_.tx_delay_ms > 0.0 || config_.drop_rate > 0.0 ||
        config_.speed_noise_std_rads > 0.0 || config_.pos_noise_std_rad > 0.0) {
        return true;
    }
    if (std::abs(config_.step_load_torque_nm) > 0.0 &&
        in_window(sim_time_s, config_.step_load_start_s, config_.step_load_duration_s)) {
        return true;
    }
    if (config_.mute_tx &&
        in_window(sim_time_s, config_.mute_start_s, config_.mute_duration_s)) {
        return true;
    }
    if ((config_.corrupt_crc || config_.freeze_rolling_counter) &&
        in_window(sim_time_s, config_.corrupt_start_s, config_.corrupt_duration_s)) {
        return true;
    }
    return false;
}

double FaultInjector::active_load_torque(double sim_time_s) const noexcept {
    if (std::abs(config_.step_load_torque_nm) <= 0.0) {
        return 0.0;
    }
    if (in_window(sim_time_s, config_.step_load_start_s, config_.step_load_duration_s)) {
        return config_.step_load_torque_nm;
    }
    return 0.0;
}

void FaultInjector::apply_sensor_noise(double& speed_rads, double& pos_rad) {
    if (config_.speed_noise_std_rads > 0.0) {
        speed_rads += config_.speed_noise_std_rads * normal_dist_(rng_);
    }
    if (config_.pos_noise_std_rad > 0.0) {
        pos_rad = wrap_angle_pi(pos_rad + config_.pos_noise_std_rad * normal_dist_(rng_));
    }
}

void FaultInjector::flush_due_frames(double sim_time_s,
                                     std::vector<std::array<uint8_t, 8>>& out_ready_frames) {
    while (!delay_queue_.empty() && delay_queue_.front().release_time_s <= (sim_time_s + 1e-9)) {
        out_ready_frames.push_back(delay_queue_.front().payload);
        delay_queue_.pop_front();
    }
}

void FaultInjector::process_tx_frame(double sim_time_s,
                                     uint16_t can_id,
                                     const std::array<uint8_t, 8>& clean_frame,
                                     std::vector<std::array<uint8_t, 8>>& out_ready_frames) {
    const bool muted_now = config_.mute_tx &&
                           in_window(sim_time_s, config_.mute_start_s, config_.mute_duration_s);

    if (!muted_now) {
        const bool dropped = (config_.drop_rate > 0.0) && (uniform_dist_(rng_) < config_.drop_rate);
        if (!dropped) {
            std::array<uint8_t, 8> frame = clean_frame;
            const bool corrupt_window =
                in_window(sim_time_s, config_.corrupt_start_s, config_.corrupt_duration_s);

            if (config_.freeze_rolling_counter && corrupt_window) {
                if (!frozen_counter_captured_) {
                    frozen_counter_val_ = static_cast<uint8_t>(frame[6] & 0x0FU);
                    frozen_counter_captured_ = true;
                }
                frame[6] = static_cast<uint8_t>((frame[6] & 0xF0U) | (frozen_counter_val_ & 0x0FU));
                // Recompute CRC so an isolated rolling counter fault does not mask as a CRC fault
                frame[7] = crc8_e2e_frame(can_id, frame);
            } else {
                frozen_counter_captured_ = false;
            }

            if (config_.corrupt_crc && corrupt_window) {
                frame[7] = static_cast<uint8_t>(frame[7] ^ 0xFFU);
            }

            if (config_.tx_delay_ms > 0.0) {
                delay_queue_.push_back(
                    DelayedFrame{sim_time_s + config_.tx_delay_ms * 1e-3, frame});
            } else {
                flush_due_frames(sim_time_s, out_ready_frames);
                out_ready_frames.push_back(frame);
                return;
            }
        }
    }

    flush_due_frames(sim_time_s, out_ready_frames);
}

}  // namespace hil
