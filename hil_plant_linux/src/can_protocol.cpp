#include "hil/can_protocol.hpp"

#include <algorithm>
#include <cmath>

namespace hil {

namespace {

constexpr uint8_t kCrc8Poly = 0x1DU;
constexpr uint8_t kCrc8Init = 0xFFU;
constexpr uint8_t kCrc8XorOut = 0xFFU;

constexpr std::array<uint8_t, 256> generate_crc8_table() noexcept {
    std::array<uint8_t, 256> table{};
    for (std::size_t i = 0; i < 256; ++i) {
        uint8_t crc = static_cast<uint8_t>(i);
        for (int bit = 0; bit < 8; ++bit) {
            if ((crc & 0x80U) != 0U) {
                crc = static_cast<uint8_t>((crc << 1U) ^ kCrc8Poly);
            } else {
                crc = static_cast<uint8_t>(crc << 1U);
            }
        }
        table[i] = crc;
    }
    return table;
}

constexpr std::array<uint8_t, 256> kCrc8SaeJ1850Table = generate_crc8_table();

void pack_int16_le(std::array<uint8_t, 8>& buf,
                   std::size_t byte_offset,
                   double phys_value,
                   double scale,
                   double min_val,
                   double max_val) noexcept {
    const double safe_val = std::isfinite(phys_value) ? phys_value : 0.0;
    const double clamped = std::clamp(safe_val, min_val, max_val);
    const long rounded = std::lround(clamped / scale);
    const long raw_clamped = std::clamp(rounded, -32768L, 32767L);
    const auto raw_u16 = static_cast<uint16_t>(static_cast<int16_t>(raw_clamped));
    buf[byte_offset] = static_cast<uint8_t>(raw_u16 & 0xFFU);
    buf[byte_offset + 1U] = static_cast<uint8_t>((raw_u16 >> 8U) & 0xFFU);
}

double unpack_int16_le(const std::array<uint8_t, 8>& buf,
                       std::size_t byte_offset,
                       double scale) noexcept {
    const auto low = static_cast<uint16_t>(buf[byte_offset]);
    const auto high = static_cast<uint16_t>(buf[byte_offset + 1U]);
    const auto raw_u16 = static_cast<uint16_t>(low | static_cast<uint16_t>(high << 8U));
    const auto raw_i16 = static_cast<int16_t>(raw_u16);
    return static_cast<double>(raw_i16) * scale;
}

}  // namespace

uint8_t crc8_sae_j1850(const uint8_t* data, std::size_t length) noexcept {
    uint8_t crc = kCrc8Init;
    for (std::size_t i = 0; i < length; ++i) {
        crc = kCrc8SaeJ1850Table[static_cast<uint8_t>(crc ^ data[i])];
    }
    return static_cast<uint8_t>(crc ^ kCrc8XorOut);
}

uint8_t crc8_e2e_frame(uint16_t can_id, const std::array<uint8_t, 8>& payload) noexcept {
    std::array<uint8_t, 9> e2e_input{};
    e2e_input[0] = static_cast<uint8_t>(can_id & 0xFFU);
    e2e_input[1] = static_cast<uint8_t>((can_id >> 8U) & 0xFFU);
    for (std::size_t i = 0; i < 7; ++i) {
        e2e_input[i + 2U] = payload[i];
    }
    return crc8_sae_j1850(e2e_input.data(), e2e_input.size());
}

std::array<uint8_t, 8> pack_ecu_ctrl_cmd(const EcuCtrlCmd& cmd) noexcept {
    std::array<uint8_t, 8> data{};
    pack_int16_le(data, 0U, cmd.target_torque_nm, kTorqueScaleNm, kTorqueMinNm, kTorqueMaxNm);
    data[2] = static_cast<uint8_t>(cmd.ecu_state);
    data[3] = cmd.fault_code;
    data[4] = 0U;
    data[5] = 0U;
    data[6] = static_cast<uint8_t>(cmd.rolling_counter & 0x0FU);
    data[7] = crc8_e2e_frame(kCanIdEcuCtrlCmd, data);
    return data;
}

DecodeStatus unpack_ecu_ctrl_cmd(const std::array<uint8_t, 8>& payload,
                                 uint8_t dlc,
                                 EcuCtrlCmd& out_cmd) noexcept {
    DecodeStatus status{};
    if (dlc != kCanDlc) {
        status.reason = "Invalid DLC for ECU_CTRL_CMD (expected 8)";
        return status;
    }

    const uint8_t expected_crc = crc8_e2e_frame(kCanIdEcuCtrlCmd, payload);
    if (expected_crc != payload[7]) {
        status.crc_valid = false;
        status.reason = "CRC8 mismatch on ECU_CTRL_CMD";
        return status;
    }

    const uint8_t raw_state = payload[2];
    if (raw_state > static_cast<uint8_t>(EcuState::FAULT)) {
        status.crc_valid = true;
        status.reason = "Out-of-range ECU_State value";
        return status;
    }

    out_cmd.target_torque_nm = unpack_int16_le(payload, 0U, kTorqueScaleNm);
    out_cmd.ecu_state = static_cast<EcuState>(raw_state);
    out_cmd.fault_code = payload[3];
    out_cmd.rolling_counter = static_cast<uint8_t>(payload[6] & 0x0FU);
    out_cmd.crc8 = payload[7];

    status.ok = true;
    status.crc_valid = true;
    return status;
}

std::array<uint8_t, 8> pack_plant_sensor_fb(const PlantSensorFb& fb) noexcept {
    std::array<uint8_t, 8> data{};
    pack_int16_le(data, 0U, fb.motor_speed_rads, kSpeedScaleRadS, kSpeedMinRadS, kSpeedMaxRadS);
    pack_int16_le(data, 2U, fb.motor_pos_rad, kPosScaleRad, kPosMinRad, kPosMaxRad);
    pack_int16_le(data, 4U, fb.load_torque_nm, kTorqueScaleNm, kTorqueMinNm, kTorqueMaxNm);
    data[6] = static_cast<uint8_t>((fb.rolling_counter & 0x0FU) |
                                   static_cast<uint8_t>((fb.plant_status & 0x0FU) << 4U));
    data[7] = crc8_e2e_frame(kCanIdPlantSensorFb, data);
    return data;
}

DecodeStatus unpack_plant_sensor_fb(const std::array<uint8_t, 8>& payload,
                                    uint8_t dlc,
                                    PlantSensorFb& out_fb) noexcept {
    DecodeStatus status{};
    if (dlc != kCanDlc) {
        status.reason = "Invalid DLC for PLANT_SENSOR_FB (expected 8)";
        return status;
    }

    const uint8_t expected_crc = crc8_e2e_frame(kCanIdPlantSensorFb, payload);
    if (expected_crc != payload[7]) {
        status.crc_valid = false;
        status.reason = "CRC8 mismatch on PLANT_SENSOR_FB";
        return status;
    }

    out_fb.motor_speed_rads = unpack_int16_le(payload, 0U, kSpeedScaleRadS);
    out_fb.motor_pos_rad = unpack_int16_le(payload, 2U, kPosScaleRad);
    out_fb.load_torque_nm = unpack_int16_le(payload, 4U, kTorqueScaleNm);
    out_fb.rolling_counter = static_cast<uint8_t>(payload[6] & 0x0FU);
    out_fb.plant_status = static_cast<uint8_t>((payload[6] >> 4U) & 0x0FU);
    out_fb.crc8 = payload[7];

    status.ok = true;
    status.crc_valid = true;
    return status;
}

std::array<uint8_t, 8> pack_hil_setpoint_cmd(const HilSetpointCmd& sp) noexcept {
    std::array<uint8_t, 8> data{};
    pack_int16_le(data, 0U, sp.ref_speed_rads, kSpeedScaleRadS, kSpeedMinRadS, kSpeedMaxRadS);
    data[2] = sp.enable_cmd ? 1U : 0U;
    data[3] = 0U;
    data[4] = 0U;
    data[5] = 0U;
    data[6] = static_cast<uint8_t>(sp.rolling_counter & 0x0FU);
    data[7] = crc8_e2e_frame(kCanIdHilSetpointCmd, data);
    return data;
}

DecodeStatus unpack_hil_setpoint_cmd(const std::array<uint8_t, 8>& payload,
                                     uint8_t dlc,
                                     HilSetpointCmd& out_sp) noexcept {
    DecodeStatus status{};
    if (dlc != kCanDlc) {
        status.reason = "Invalid DLC for HIL_SETPOINT_CMD (expected 8)";
        return status;
    }

    const uint8_t expected_crc = crc8_e2e_frame(kCanIdHilSetpointCmd, payload);
    if (expected_crc != payload[7]) {
        status.crc_valid = false;
        status.reason = "CRC8 mismatch on HIL_SETPOINT_CMD";
        return status;
    }

    if (payload[2] > 1U) {
        status.crc_valid = true;
        status.reason = "Invalid Enable_Cmd value (expected 0 or 1)";
        return status;
    }

    out_sp.ref_speed_rads = unpack_int16_le(payload, 0U, kSpeedScaleRadS);
    out_sp.enable_cmd = (payload[2] == 1U);
    out_sp.rolling_counter = static_cast<uint8_t>(payload[6] & 0x0FU);
    out_sp.crc8 = payload[7];

    status.ok = true;
    status.crc_valid = true;
    return status;
}

bool RollingCounterTracker::check_and_update(uint8_t rx_counter) noexcept {
    const uint8_t masked = static_cast<uint8_t>(rx_counter & 0x0FU);
    if (!initialized_) {
        last_counter_ = masked;
        initialized_ = true;
        return true;
    }

    const uint8_t delta = static_cast<uint8_t>((masked - last_counter_) & 0x0FU);
    last_counter_ = masked;
    return (delta >= 1U) && (delta <= max_allowed_jump_);
}

void RollingCounterTracker::reset() noexcept {
    initialized_ = false;
    last_counter_ = 0U;
}

}  // namespace hil
