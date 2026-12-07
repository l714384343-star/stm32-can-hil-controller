#include "hil/csv_logger.hpp"

#include <iomanip>

namespace hil {

CsvLogger::~CsvLogger() {
    close();
}

bool CsvLogger::open(const std::string& path, std::string& error_out) {
    close();
    file_.open(path, std::ios::out | std::ios::trunc);
    if (!file_.is_open()) {
        error_out = "Failed to open CSV log file for writing: " + path;
        return false;
    }

    file_ << "mono_time_s,elapsed_s,dt_s,loop_exec_us,"
          << "cmd_torque_nm,applied_torque_nm,load_torque_nm,"
          << "motor_speed_rads,motor_pos_wrapped_rad,motor_pos_unwrapped_rad,"
          << "ecu_state,ecu_fault_code,plant_status,"
          << "rx_valid_frames,rx_crc_errors,rx_counter_errors,tx_frames_sent\n";
    rows_written_ = 0U;
    return true;
}

void CsvLogger::write_row(const TelemetryRow& row) {
    if (!file_.is_open()) {
        return;
    }
    file_ << std::fixed << std::setprecision(6) << row.mono_time_s << ','
          << std::setprecision(6) << row.elapsed_s << ','
          << std::setprecision(6) << row.dt_s << ','
          << std::setprecision(2) << row.loop_exec_us << ','
          << std::setprecision(4) << row.cmd_torque_nm << ','
          << std::setprecision(4) << row.applied_torque_nm << ','
          << std::setprecision(4) << row.load_torque_nm << ','
          << std::setprecision(4) << row.motor_speed_rads << ','
          << std::setprecision(4) << row.motor_pos_wrapped_rad << ','
          << std::setprecision(4) << row.motor_pos_unwrapped_rad << ','
          << static_cast<unsigned int>(row.ecu_state) << ','
          << static_cast<unsigned int>(row.ecu_fault_code) << ','
          << static_cast<unsigned int>(row.plant_status) << ','
          << row.rx_valid_frames << ','
          << row.rx_crc_errors << ','
          << row.rx_counter_errors << ','
          << row.tx_frames_sent << '\n';

    ++rows_written_;
    if ((rows_written_ % 100U) == 0U) {
        file_.flush();
    }
}

void CsvLogger::flush() {
    if (file_.is_open()) {
        file_.flush();
    }
}

void CsvLogger::close() {
    if (file_.is_open()) {
        file_.flush();
        file_.close();
    }
}

}  // namespace hil
