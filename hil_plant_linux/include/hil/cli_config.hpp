#ifndef HIL_CLI_CONFIG_HPP
#define HIL_CLI_CONFIG_HPP

#include <string>

#include "hil/fault_injector.hpp"
#include "hil/servo_plant.hpp"

namespace hil {

struct AppConfig {
    std::string can_interface{"vcan0"};
    double tx_period_ms{10.0};
    double cmd_timeout_ms{100.0};
    double duration_s{0.0};  // 0 = run until SIGINT/SIGTERM
    std::string log_csv_path;
    bool attempt_realtime{false};
    bool quiet{false};

    ServoParams plant_params{};
    FaultConfig fault_config{};
};

/// Parse command-line arguments. Returns true on success; sets show_help if --help requested.
bool parse_cli_args(int argc,
                    char** argv,
                    AppConfig& out_config,
                    bool& show_help,
                    std::string& error_out);

std::string cli_usage_text();

}  // namespace hil

#endif  // HIL_CLI_CONFIG_HPP
