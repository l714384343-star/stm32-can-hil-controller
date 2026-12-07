#include <sched.h>
#include <csignal>
#include <ctime>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

#include "hil/can_protocol.hpp"
#include "hil/cli_config.hpp"
#include "hil/csv_logger.hpp"
#include "hil/fault_injector.hpp"
#include "hil/servo_plant.hpp"
#include "hil/socketcan_interface.hpp"

namespace {

std::atomic<bool> g_stop_requested{false};

void signal_handler(int /*signum*/) noexcept {
    g_stop_requested.store(true, std::memory_order_relaxed);
}

double timespec_to_sec(const struct timespec& ts) noexcept {
    return static_cast<double>(ts.tv_sec) + static_cast<double>(ts.tv_nsec) * 1e-9;
}

struct timespec add_ns(struct timespec ts, int64_t delta_ns) noexcept {
    constexpr int64_t kNsPerSec = 1000000000LL;
    int64_t total_ns = static_cast<int64_t>(ts.tv_nsec) + delta_ns;
    ts.tv_sec += total_ns / kNsPerSec;
    total_ns %= kNsPerSec;
    if (total_ns < 0) {
        total_ns += kNsPerSec;
        ts.tv_sec -= 1;
    }
    ts.tv_nsec = static_cast<long>(total_ns);
    return ts;
}

bool try_enable_realtime_fifo(std::string& note) {
    struct sched_param param{};
    param.sched_priority = 50;
    if (::sched_setscheduler(0, SCHED_FIFO, &param) == 0) {
        note = "SCHED_FIFO (priority 50) enabled";
        return true;
    }
    note = "SCHED_FIFO unavailable (" + std::string(std::strerror(errno)) +
           "), continuing with standard scheduler";
    return false;
}

}  // namespace

int main(int argc, char** argv) {
    hil::AppConfig config{};
    bool show_help = false;
    std::string error_msg;

    if (!hil::parse_cli_args(argc, argv, config, show_help, error_msg)) {
        std::cerr << "Error: " << error_msg << "\n\n" << hil::cli_usage_text();
        return 2;
    }
    if (show_help) {
        std::cout << hil::cli_usage_text();
        return 0;
    }

    std::signal(SIGINT, signal_handler);
    std::signal(SIGTERM, signal_handler);

    if (config.attempt_realtime) {
        std::string rt_note;
        try_enable_realtime_fifo(rt_note);
        if (!config.quiet) {
            std::cout << "[RT] " << rt_note << "\n";
        }
    }

    hil::SocketCanInterface can_if;
    if (!can_if.open(config.can_interface, hil::kCanIdEcuCtrlCmd, error_msg)) {
        std::cerr << "[FATAL] " << error_msg << "\n";
        return 1;
    }

    hil::CsvLogger csv_logger;
    if (!config.log_csv_path.empty()) {
        if (!csv_logger.open(config.log_csv_path, error_msg)) {
            std::cerr << "[FATAL] " << error_msg << "\n";
            return 1;
        }
    }

    hil::ServoPlant plant(config.plant_params);
    hil::FaultInjector fault_injector(config.fault_config);
    hil::RollingCounterTracker rx_counter_tracker(1U);

    if (!config.quiet) {
        const double tau_m = (config.plant_params.damping_nms_per_rad > 0.0)
                                 ? (config.plant_params.inertia_kg_m2 /
                                    config.plant_params.damping_nms_per_rad)
                                 : 0.0;
        std::cout << "[HIL PLANT] Interface=" << config.can_interface
                  << " | Period=" << config.tx_period_ms << " ms"
                  << " | RK4 Substep=" << (config.plant_params.substep_s * 1e3) << " ms"
                  << " | J=" << config.plant_params.inertia_kg_m2
                  << " | b=" << config.plant_params.damping_nms_per_rad
                  << " | tau_max=" << config.plant_params.max_torque_nm << " Nm"
                  << " | tau_m=" << tau_m << " s\n";
        if (!config.log_csv_path.empty()) {
            std::cout << "[HIL PLANT] CSV logging -> " << config.log_csv_path << "\n";
        }
    }

    const int64_t period_ns = static_cast<int64_t>(std::llround(config.tx_period_ms * 1e6));
    const double cmd_timeout_s = config.cmd_timeout_ms * 1e-3;

    struct timespec ts_start{};
    ::clock_gettime(CLOCK_MONOTONIC, &ts_start);
    const double t_start_s = timespec_to_sec(ts_start);
    double t_prev_s = t_start_s;
    struct timespec next_wakeup = ts_start;

    bool has_received_valid_cmd = false;
    double last_valid_cmd_s = t_start_s;
    hil::EcuCtrlCmd latest_cmd{};

    uint8_t tx_rolling_counter = 0U;
    uint64_t rx_valid_frames = 0U;
    uint64_t rx_crc_errors = 0U;
    uint64_t rx_counter_errors = 0U;
    uint64_t tx_frames_sent = 0U;
    uint64_t cycle_count = 0U;
    double max_exec_us = 0.0;
    double max_abs_jitter_us = 0.0;

    std::vector<hil::RawCanFrame> rx_batch;
    rx_batch.reserve(16U);
    std::vector<std::array<uint8_t, 8>> tx_ready;
    tx_ready.reserve(8U);

    while (!g_stop_requested.load(std::memory_order_relaxed)) {
        struct timespec ts_cycle_start{};
        ::clock_gettime(CLOCK_MONOTONIC, &ts_cycle_start);
        const double t_now_s = timespec_to_sec(ts_cycle_start);
        const double elapsed_s = t_now_s - t_start_s;

        if (config.duration_s > 0.0 && elapsed_s >= config.duration_s) {
            break;
        }

        const double dt_s = (cycle_count == 0U) ? 0.0 : (t_now_s - t_prev_s);
        t_prev_s = t_now_s;

        if (cycle_count > 0U) {
            const double jitter_us = std::abs(dt_s - (config.tx_period_ms * 1e-3)) * 1e6;
            if (jitter_us > max_abs_jitter_us) {
                max_abs_jitter_us = jitter_us;
            }
        }

        // 1. Drain incoming 0x100 ECU_CTRL_CMD frames from SocketCAN
        rx_batch.clear();
        if (!can_if.receive_all(rx_batch, error_msg)) {
            std::cerr << "[WARN] CAN RX error: " << error_msg << "\n";
        }
        for (const auto& raw : rx_batch) {
            if (raw.can_id != hil::kCanIdEcuCtrlCmd) {
                continue;
            }
            hil::EcuCtrlCmd decoded{};
            const hil::DecodeStatus status =
                hil::unpack_ecu_ctrl_cmd(raw.data, raw.dlc, decoded);
            if (!status.ok) {
                if (!status.crc_valid) {
                    ++rx_crc_errors;
                }
                continue;
            }
            if (!rx_counter_tracker.check_and_update(decoded.rolling_counter)) {
                ++rx_counter_errors;
            }
            latest_cmd = decoded;
            has_received_valid_cmd = true;
            last_valid_cmd_s = t_now_s;
            ++rx_valid_frames;
        }

        // 2. Apply fail-safe command timeout if ECU is silent
        const bool cmd_timed_out =
            !has_received_valid_cmd || ((t_now_s - last_valid_cmd_s) > cmd_timeout_s);
        const double active_cmd_torque = cmd_timed_out ? 0.0 : latest_cmd.target_torque_nm;

        // 3. Step virtual DC servo dynamics using RK4 sub-stepping
        const double active_load = fault_injector.active_load_torque(elapsed_s);
        const bool plant_ok = plant.step(dt_s, active_cmd_torque, active_load);
        if (!plant_ok) {
            std::cerr << "[ERROR] Non-finite plant state detected and reset at t=" << elapsed_s
                      << " s\n";
        }

        const hil::ServoState& st = plant.state();

        // 4. Build E2E-protected 0x101 PLANT_SENSOR_FB frame
        double tx_speed = st.speed_rads;
        double tx_pos = st.position_wrapped_rad;
        fault_injector.apply_sensor_noise(tx_speed, tx_pos);

        uint8_t plant_status = hil::PlantStatusBits::kRunning;
        if (st.torque_saturated) {
            plant_status |= hil::PlantStatusBits::kTorqueSaturated;
        }
        if (fault_injector.is_fault_active(elapsed_s)) {
            plant_status |= hil::PlantStatusBits::kFaultInjectionActive;
        }
        if (cmd_timed_out) {
            plant_status |= hil::PlantStatusBits::kCmdTimeout;
        }

        hil::PlantSensorFb fb{};
        fb.motor_speed_rads = tx_speed;
        fb.motor_pos_rad = tx_pos;
        fb.load_torque_nm = st.load_torque_nm;
        fb.rolling_counter = tx_rolling_counter;
        fb.plant_status = plant_status;

        const std::array<uint8_t, 8> clean_tx = hil::pack_plant_sensor_fb(fb);
        tx_rolling_counter = static_cast<uint8_t>((tx_rolling_counter + 1U) & 0x0FU);

        // 5. Route TX frame through fault injector and transmit due frames
        tx_ready.clear();
        fault_injector.process_tx_frame(elapsed_s, hil::kCanIdPlantSensorFb, clean_tx, tx_ready);
        for (const auto& payload : tx_ready) {
            if (!can_if.send_frame(hil::kCanIdPlantSensorFb, payload, hil::kCanDlc, error_msg)) {
                std::cerr << "[WARN] CAN TX error: " << error_msg << "\n";
            } else {
                ++tx_frames_sent;
            }
        }

        // 6. Measure cycle compute time & log telemetry row
        struct timespec ts_cycle_end{};
        ::clock_gettime(CLOCK_MONOTONIC, &ts_cycle_end);
        const double exec_us = (timespec_to_sec(ts_cycle_end) - t_now_s) * 1e6;
        if (exec_us > max_exec_us) {
            max_exec_us = exec_us;
        }

        if (csv_logger.is_open()) {
            hil::TelemetryRow row{};
            row.mono_time_s = t_now_s;
            row.elapsed_s = elapsed_s;
            row.dt_s = dt_s;
            row.loop_exec_us = exec_us;
            row.cmd_torque_nm = active_cmd_torque;
            row.applied_torque_nm = st.applied_torque_nm;
            row.load_torque_nm = st.load_torque_nm;
            row.motor_speed_rads = st.speed_rads;
            row.motor_pos_wrapped_rad = st.position_wrapped_rad;
            row.motor_pos_unwrapped_rad = st.position_unwrapped_rad;
            row.ecu_state = static_cast<uint8_t>(latest_cmd.ecu_state);
            row.ecu_fault_code = latest_cmd.fault_code;
            row.plant_status = plant_status;
            row.rx_valid_frames = rx_valid_frames;
            row.rx_crc_errors = rx_crc_errors;
            row.rx_counter_errors = rx_counter_errors;
            row.tx_frames_sent = tx_frames_sent;
            csv_logger.write_row(row);
        }

        ++cycle_count;

        // 7. Sleep until next absolute monotonic deadline (prevents cumulative drift)
        next_wakeup = add_ns(next_wakeup, period_ns);
        int rc = 0;
        do {
            rc = ::clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next_wakeup, nullptr);
        } while (rc == EINTR && !g_stop_requested.load(std::memory_order_relaxed));
    }

    csv_logger.close();
    can_if.close();

    if (!config.quiet) {
        std::cout << std::fixed << std::setprecision(2)
                  << "[HIL PLANT] Stopped cleanly after " << cycle_count << " cycles | "
                  << "RX valid=" << rx_valid_frames
                  << " (CRC err=" << rx_crc_errors << ", RC err=" << rx_counter_errors << ") | "
                  << "TX sent=" << tx_frames_sent
                  << " | Max exec=" << max_exec_us << " us"
                  << " | Max |jitter|=" << max_abs_jitter_us << " us\n";
    }
    return 0;
}
