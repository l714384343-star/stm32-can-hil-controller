#ifndef HIL_CSV_LOGGER_HPP
#define HIL_CSV_LOGGER_HPP

#include <cstdint>
#include <fstream>
#include <string>

namespace hil {

struct TelemetryRow {
    double mono_time_s{0.0};
    double elapsed_s{0.0};
    double dt_s{0.0};
    double loop_exec_us{0.0};
    double cmd_torque_nm{0.0};
    double applied_torque_nm{0.0};
    double load_torque_nm{0.0};
    double motor_speed_rads{0.0};
    double motor_pos_wrapped_rad{0.0};
    double motor_pos_unwrapped_rad{0.0};
    uint8_t ecu_state{0U};
    uint8_t ecu_fault_code{0U};
    uint8_t plant_status{0U};
    uint64_t rx_valid_frames{0U};
    uint64_t rx_crc_errors{0U};
    uint64_t rx_counter_errors{0U};
    uint64_t tx_frames_sent{0U};
};

class CsvLogger {
public:
    CsvLogger() = default;
    ~CsvLogger();

    bool open(const std::string& path, std::string& error_out);
    void write_row(const TelemetryRow& row);
    void flush();
    void close();
    bool is_open() const noexcept { return file_.is_open(); }

private:
    std::ofstream file_;
    uint64_t rows_written_{0U};
};

}  // namespace hil

#endif  // HIL_CSV_LOGGER_HPP
