#ifndef HIL_CAN_PROTOCOL_HPP
#define HIL_CAN_PROTOCOL_HPP

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>

namespace hil {

// Standard 11-bit CAN IDs defined in dbc/hil_actuator.dbc
constexpr uint16_t kCanIdEcuCtrlCmd = 0x100U;
constexpr uint16_t kCanIdPlantSensorFb = 0x101U;
constexpr uint16_t kCanIdHilSetpointCmd = 0x102U;
constexpr uint8_t kCanDlc = 8U;

// Signal scaling factors & physical limits matching dbc/hil_actuator.dbc
constexpr double kTorqueScaleNm = 0.001;
constexpr double kTorqueMinNm = -10.0;
constexpr double kTorqueMaxNm = 10.0;

constexpr double kSpeedScaleRadS = 0.01;
constexpr double kSpeedMinRadS = -300.0;
constexpr double kSpeedMaxRadS = 300.0;

constexpr double kPosScaleRad = 0.01;
constexpr double kPosMinRad = -3.15;
constexpr double kPosMaxRad = 3.15;

enum class EcuState : uint8_t {
    INIT = 0U,
    ACTIVE = 1U,
    SAFE_STATE = 2U,
    FAULT = 3U
};

namespace FaultCodeBits {
constexpr uint8_t kNone = 0x00U;
constexpr uint8_t kCanRxTimeout = 0x01U;
constexpr uint8_t kCrcError = 0x02U;
constexpr uint8_t kRollingCounterError = 0x04U;
constexpr uint8_t kOverspeed = 0x08U;
constexpr uint8_t kSensorInvalid = 0x10U;
constexpr uint8_t kIwdgReset = 0x20U;
}  // namespace FaultCodeBits

namespace PlantStatusBits {
constexpr uint8_t kRunning = 0x01U;
constexpr uint8_t kTorqueSaturated = 0x02U;
constexpr uint8_t kFaultInjectionActive = 0x04U;
constexpr uint8_t kCmdTimeout = 0x08U;
}  // namespace PlantStatusBits

struct EcuCtrlCmd {
    double target_torque_nm{0.0};
    EcuState ecu_state{EcuState::INIT};
    uint8_t fault_code{0U};
    uint8_t rolling_counter{0U};
    uint8_t crc8{0U};
};

struct PlantSensorFb {
    double motor_speed_rads{0.0};
    double motor_pos_rad{0.0};
    double load_torque_nm{0.0};
    uint8_t rolling_counter{0U};
    uint8_t plant_status{0U};
    uint8_t crc8{0U};
};

struct HilSetpointCmd {
    double ref_speed_rads{0.0};
    bool enable_cmd{false};
    uint8_t rolling_counter{0U};
    uint8_t crc8{0U};
};

struct DecodeStatus {
    bool ok{false};
    bool crc_valid{false};
    bool counter_valid{true};
    std::string reason;
};

/// Compute CRC-8/SAE-J1850 (poly 0x1D, init 0xFF, xorout 0xFF, no reflection).
uint8_t crc8_sae_j1850(const uint8_t* data, std::size_t length) noexcept;

/// Compute AUTOSAR E2E Profile 1 CRC-8 over [CAN_ID_LSB, CAN_ID_MSB, payload[0..6]].
uint8_t crc8_e2e_frame(uint16_t can_id, const std::array<uint8_t, 8>& payload) noexcept;

/// Pack 0x100 ECU_CTRL_CMD into an 8-byte Intel little-endian CAN payload with E2E CRC8.
std::array<uint8_t, 8> pack_ecu_ctrl_cmd(const EcuCtrlCmd& cmd) noexcept;

/// Unpack and E2E-verify 0x100 ECU_CTRL_CMD payload.
DecodeStatus unpack_ecu_ctrl_cmd(const std::array<uint8_t, 8>& payload,
                                 uint8_t dlc,
                                 EcuCtrlCmd& out_cmd) noexcept;

/// Pack 0x101 PLANT_SENSOR_FB into an 8-byte Intel little-endian CAN payload with E2E CRC8.
std::array<uint8_t, 8> pack_plant_sensor_fb(const PlantSensorFb& fb) noexcept;

/// Unpack and E2E-verify 0x101 PLANT_SENSOR_FB payload.
DecodeStatus unpack_plant_sensor_fb(const std::array<uint8_t, 8>& payload,
                                    uint8_t dlc,
                                    PlantSensorFb& out_fb) noexcept;

/// Pack 0x102 HIL_SETPOINT_CMD into an 8-byte Intel little-endian CAN payload with E2E CRC8.
std::array<uint8_t, 8> pack_hil_setpoint_cmd(const HilSetpointCmd& sp) noexcept;

/// Unpack and E2E-verify 0x102 HIL_SETPOINT_CMD payload.
DecodeStatus unpack_hil_setpoint_cmd(const std::array<uint8_t, 8>& payload,
                                     uint8_t dlc,
                                     HilSetpointCmd& out_sp) noexcept;

/// Tracks 4-bit E2E rolling counter progression (0..15 wrapping).
class RollingCounterTracker {
public:
    explicit RollingCounterTracker(uint8_t max_allowed_jump = 1U) noexcept
        : max_allowed_jump_(max_allowed_jump) {}

    /// Returns true on first frame or when delta is within [1, max_allowed_jump].
    bool check_and_update(uint8_t rx_counter) noexcept;

    void reset() noexcept;

private:
    uint8_t max_allowed_jump_{1U};
    bool initialized_{false};
    uint8_t last_counter_{0U};
};

}  // namespace hil

#endif  // HIL_CAN_PROTOCOL_HPP
