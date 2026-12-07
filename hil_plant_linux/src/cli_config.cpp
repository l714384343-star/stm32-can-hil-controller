#include "hil/cli_config.hpp"

#include <cmath>
#include <sstream>
#include <stdexcept>

namespace hil {

namespace {

bool parse_double(const std::string& arg, double& out_val) {
    try {
        std::size_t idx = 0;
        const double v = std::stod(arg, &idx);
        if (idx != arg.size() || !std::isfinite(v)) {
            return false;
        }
        out_val = v;
        return true;
    } catch (...) {
        return false;
    }
}

bool parse_uint32(const std::string& arg, uint32_t& out_val) {
    try {
        std::size_t idx = 0;
        const unsigned long v = std::stoul(arg, &idx);
        if (idx != arg.size() || v > 0xFFFFFFFFUL) {
            return false;
        }
        out_val = static_cast<uint32_t>(v);
        return true;
    } catch (...) {
        return false;
    }
}

}  // namespace

std::string cli_usage_text() {
    std::ostringstream oss;
    oss << "Usage: hil_plant [OPTIONS]\n\n"
        << "Core Runtime Options:\n"
        << "  --interface <name>           SocketCAN interface (default: vcan0)\n"
        << "  --tx-period-ms <ms>          Periodic CAN TX / loop period in ms (default: 10.0)\n"
        << "  --substep-ms <ms>            RK4 internal integration micro-step in ms (default: 1.0)\n"
        << "  --cmd-timeout-ms <ms>        ECU 0x100 RX timeout before fail-safe 0 Nm (default: 100.0)\n"
        << "  --duration-s <sec>           Stop automatically after duration (0 = run until Ctrl+C)\n"
        << "  --log-csv <path>             Write monotonic-timestamped telemetry to CSV file\n"
        << "  --realtime                   Attempt SCHED_FIFO real-time scheduling (falls back gracefully)\n"
        << "  --quiet                      Suppress periodic console status output\n"
        << "  --help                       Show this help message\n\n"
        << "Virtual DC Servo Plant Parameters:\n"
        << "  --inertia <kg*m^2>           Rotor + load inertia J (default: 0.005)\n"
        << "  --damping <N*m*s/rad>        Viscous damping b (default: 0.02)\n"
        << "  --max-torque <Nm>            Actuator torque saturation limit (default: 5.0)\n\n"
        << "Fault Injection Options:\n"
        << "  --delay-ms <ms>              Artificial CAN TX bus delay in ms (default: 0.0)\n"
        << "  --drop-rate <0..1>           Random TX frame drop probability (default: 0.0)\n"
        << "  --speed-noise <rad/s>        Gaussian speed sensor noise std dev (default: 0.0)\n"
        << "  --pos-noise <rad>            Gaussian position sensor noise std dev (default: 0.0)\n"
        << "  --step-load-nm <Nm>          External step load torque disturbance (default: 0.0)\n"
        << "  --step-load-start-s <sec>    Start time of step load disturbance (default: 0.0)\n"
        << "  --step-load-duration-s <sec> Pulse duration of step load (0 = persistent)\n"
        << "  --mute-tx                    Suppress outgoing 0x101 frames (bus silence fault)\n"
        << "  --mute-start-s <sec>         Start time of TX mute window (default: 0.0)\n"
        << "  --mute-duration-s <sec>      Duration of TX mute window (0 = persistent)\n"
        << "  --corrupt-crc                Corrupt outgoing CRC8 byte\n"
        << "  --freeze-counter             Freeze outgoing 4-bit Rolling_Counter\n"
        << "  --corrupt-start-s <sec>      Start time of CRC/counter corruption window (default: 0.0)\n"
        << "  --corrupt-duration-s <sec>   Duration of CRC/counter corruption window (0 = persistent)\n"
        << "  --seed <uint32>              PRNG seed for deterministic fault injection (default: 42)\n";
    return oss.str();
}

bool parse_cli_args(int argc,
                    char** argv,
                    AppConfig& out_config,
                    bool& show_help,
                    std::string& error_out) {
    show_help = false;

    auto require_value = [&](int& i, const std::string& opt) -> std::string {
        if (i + 1 >= argc) {
            throw std::runtime_error("Missing value for option: " + opt);
        }
        return std::string(argv[++i]);
    };

    try {
        for (int i = 1; i < argc; ++i) {
            const std::string opt(argv[i]);
            if (opt == "--help" || opt == "-h") {
                show_help = true;
                return true;
            } else if (opt == "--interface") {
                out_config.can_interface = require_value(i, opt);
            } else if (opt == "--tx-period-ms") {
                if (!parse_double(require_value(i, opt), out_config.tx_period_ms) ||
                    out_config.tx_period_ms <= 0.0) {
                    throw std::runtime_error("Invalid --tx-period-ms (must be > 0)");
                }
            } else if (opt == "--substep-ms") {
                double substep_ms = 0.0;
                if (!parse_double(require_value(i, opt), substep_ms) || substep_ms <= 0.0) {
                    throw std::runtime_error("Invalid --substep-ms (must be > 0)");
                }
                out_config.plant_params.substep_s = substep_ms * 1e-3;
            } else if (opt == "--cmd-timeout-ms") {
                if (!parse_double(require_value(i, opt), out_config.cmd_timeout_ms) ||
                    out_config.cmd_timeout_ms <= 0.0) {
                    throw std::runtime_error("Invalid --cmd-timeout-ms (must be > 0)");
                }
            } else if (opt == "--duration-s") {
                if (!parse_double(require_value(i, opt), out_config.duration_s) ||
                    out_config.duration_s < 0.0) {
                    throw std::runtime_error("Invalid --duration-s (must be >= 0)");
                }
            } else if (opt == "--log-csv") {
                out_config.log_csv_path = require_value(i, opt);
            } else if (opt == "--realtime") {
                out_config.attempt_realtime = true;
            } else if (opt == "--quiet") {
                out_config.quiet = true;
            } else if (opt == "--inertia") {
                if (!parse_double(require_value(i, opt), out_config.plant_params.inertia_kg_m2) ||
                    out_config.plant_params.inertia_kg_m2 <= 0.0) {
                    throw std::runtime_error("Invalid --inertia (must be > 0)");
                }
            } else if (opt == "--damping") {
                if (!parse_double(require_value(i, opt), out_config.plant_params.damping_nms_per_rad) ||
                    out_config.plant_params.damping_nms_per_rad < 0.0) {
                    throw std::runtime_error("Invalid --damping (must be >= 0)");
                }
            } else if (opt == "--max-torque") {
                if (!parse_double(require_value(i, opt), out_config.plant_params.max_torque_nm) ||
                    out_config.plant_params.max_torque_nm <= 0.0) {
                    throw std::runtime_error("Invalid --max-torque (must be > 0)");
                }
            } else if (opt == "--delay-ms") {
                if (!parse_double(require_value(i, opt), out_config.fault_config.tx_delay_ms) ||
                    out_config.fault_config.tx_delay_ms < 0.0) {
                    throw std::runtime_error("Invalid --delay-ms (must be >= 0)");
                }
            } else if (opt == "--drop-rate") {
                if (!parse_double(require_value(i, opt), out_config.fault_config.drop_rate) ||
                    out_config.fault_config.drop_rate < 0.0 ||
                    out_config.fault_config.drop_rate > 1.0) {
                    throw std::runtime_error("Invalid --drop-rate (must be in [0, 1])");
                }
            } else if (opt == "--speed-noise") {
                if (!parse_double(require_value(i, opt), out_config.fault_config.speed_noise_std_rads) ||
                    out_config.fault_config.speed_noise_std_rads < 0.0) {
                    throw std::runtime_error("Invalid --speed-noise (must be >= 0)");
                }
            } else if (opt == "--pos-noise") {
                if (!parse_double(require_value(i, opt), out_config.fault_config.pos_noise_std_rad) ||
                    out_config.fault_config.pos_noise_std_rad < 0.0) {
                    throw std::runtime_error("Invalid --pos-noise (must be >= 0)");
                }
            } else if (opt == "--step-load-nm") {
                if (!parse_double(require_value(i, opt), out_config.fault_config.step_load_torque_nm)) {
                    throw std::runtime_error("Invalid --step-load-nm");
                }
            } else if (opt == "--step-load-start-s") {
                if (!parse_double(require_value(i, opt), out_config.fault_config.step_load_start_s) ||
                    out_config.fault_config.step_load_start_s < 0.0) {
                    throw std::runtime_error("Invalid --step-load-start-s (must be >= 0)");
                }
            } else if (opt == "--step-load-duration-s") {
                if (!parse_double(require_value(i, opt), out_config.fault_config.step_load_duration_s) ||
                    out_config.fault_config.step_load_duration_s < 0.0) {
                    throw std::runtime_error("Invalid --step-load-duration-s (must be >= 0)");
                }
            } else if (opt == "--mute-tx") {
                out_config.fault_config.mute_tx = true;
            } else if (opt == "--mute-start-s") {
                if (!parse_double(require_value(i, opt), out_config.fault_config.mute_start_s) ||
                    out_config.fault_config.mute_start_s < 0.0) {
                    throw std::runtime_error("Invalid --mute-start-s (must be >= 0)");
                }
            } else if (opt == "--mute-duration-s") {
                if (!parse_double(require_value(i, opt), out_config.fault_config.mute_duration_s) ||
                    out_config.fault_config.mute_duration_s < 0.0) {
                    throw std::runtime_error("Invalid --mute-duration-s (must be >= 0)");
                }
            } else if (opt == "--corrupt-crc") {
                out_config.fault_config.corrupt_crc = true;
            } else if (opt == "--freeze-counter") {
                out_config.fault_config.freeze_rolling_counter = true;
            } else if (opt == "--corrupt-start-s") {
                if (!parse_double(require_value(i, opt), out_config.fault_config.corrupt_start_s) ||
                    out_config.fault_config.corrupt_start_s < 0.0) {
                    throw std::runtime_error("Invalid --corrupt-start-s (must be >= 0)");
                }
            } else if (opt == "--corrupt-duration-s") {
                if (!parse_double(require_value(i, opt), out_config.fault_config.corrupt_duration_s) ||
                    out_config.fault_config.corrupt_duration_s < 0.0) {
                    throw std::runtime_error("Invalid --corrupt-duration-s (must be >= 0)");
                }
            } else if (opt == "--seed") {
                if (!parse_uint32(require_value(i, opt), out_config.fault_config.rng_seed)) {
                    throw std::runtime_error("Invalid --seed (must be uint32)");
                }
            } else {
                throw std::runtime_error("Unknown option: " + opt);
            }
        }
    } catch (const std::exception& ex) {
        error_out = ex.what();
        return false;
    }

    return true;
}

}  // namespace hil
