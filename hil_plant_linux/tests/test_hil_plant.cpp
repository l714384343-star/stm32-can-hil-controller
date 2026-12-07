#include <cmath>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "hil/can_protocol.hpp"
#include "hil/fault_injector.hpp"
#include "hil/servo_plant.hpp"

namespace {

int g_failures = 0;

void expect_true(bool cond, const std::string& label) {
    if (!cond) {
        std::cerr << "[FAIL] " << label << "\n";
        ++g_failures;
    } else {
        std::cout << "[PASS] " << label << "\n";
    }
}

void expect_near(double actual, double expected, double tol, const std::string& label) {
    if (!std::isfinite(actual) || std::abs(actual - expected) > tol) {
        std::cerr << "[FAIL] " << label << " (actual=" << actual << ", expected=" << expected
                  << ", tol=" << tol << ")\n";
        ++g_failures;
    } else {
        std::cout << "[PASS] " << label << " (actual=" << actual << ", expected=" << expected
                  << ")\n";
    }
}

void test_crc8_sae_j1850_standard_vector() {
    const char* vec = "123456789";
    const uint8_t crc = hil::crc8_sae_j1850(reinterpret_cast<const uint8_t*>(vec), std::strlen(vec));
    expect_true(crc == 0x4BU, "CRC-8/SAE-J1850 standard vector ('123456789') == 0x4B");
}

void test_e2e_pack_unpack_roundtrip() {
    hil::EcuCtrlCmd cmd{};
    cmd.target_torque_nm = 1.250;
    cmd.ecu_state = hil::EcuState::ACTIVE;
    cmd.fault_code = 0x05U;
    cmd.rolling_counter = 7U;

    const auto raw_cmd = hil::pack_ecu_ctrl_cmd(cmd);
    const std::array<uint8_t, 8> expected_cmd_bytes{0xE2U, 0x04U, 0x01U, 0x05U,
                                                    0x00U, 0x00U, 0x07U, 0x66U};
    expect_true(raw_cmd == expected_cmd_bytes,
                "ECU_CTRL_CMD matches cantools DBC golden bytes (CRC8=0x66)");
    hil::EcuCtrlCmd decoded_cmd{};
    const auto st_cmd = hil::unpack_ecu_ctrl_cmd(raw_cmd, hil::kCanDlc, decoded_cmd);
    expect_true(st_cmd.ok && st_cmd.crc_valid, "ECU_CTRL_CMD valid E2E decode");
    expect_near(decoded_cmd.target_torque_nm, 1.250, 1e-6, "ECU_CTRL_CMD Target_Torque_Nm");
    expect_true(decoded_cmd.ecu_state == hil::EcuState::ACTIVE, "ECU_CTRL_CMD ECU_State");
    expect_true(decoded_cmd.fault_code == 0x05U, "ECU_CTRL_CMD Fault_Code");
    expect_true(decoded_cmd.rolling_counter == 7U, "ECU_CTRL_CMD Rolling_Counter");

    // Flip one bit -> CRC must fail
    auto bad_cmd = raw_cmd;
    bad_cmd[0] ^= 0x01U;
    const auto st_bad = hil::unpack_ecu_ctrl_cmd(bad_cmd, hil::kCanDlc, decoded_cmd);
    expect_true(!st_bad.ok && !st_bad.crc_valid, "ECU_CTRL_CMD rejects corrupted payload");

    // Cross-ID masquerading protection: valid 0x100 bytes decoded as 0x101 must fail CRC
    hil::PlantSensorFb fb_cross{};
    const auto st_cross = hil::unpack_plant_sensor_fb(raw_cmd, hil::kCanDlc, fb_cross);
    expect_true(!st_cross.ok && !st_cross.crc_valid, "AUTOSAR E2E Data ID blocks cross-ID replay");

    // PLANT_SENSOR_FB round-trip
    hil::PlantSensorFb fb{};
    fb.motor_speed_rads = -123.45;
    fb.motor_pos_rad = -3.14;
    fb.load_torque_nm = 0.750;
    fb.rolling_counter = 12U;
    fb.plant_status = 0x03U;
    const auto raw_fb = hil::pack_plant_sensor_fb(fb);
    const std::array<uint8_t, 8> expected_fb_bytes{0xC7U, 0xCFU, 0xC6U, 0xFEU,
                                                   0xEEU, 0x02U, 0x3CU, 0xB3U};
    expect_true(raw_fb == expected_fb_bytes,
                "PLANT_SENSOR_FB matches cantools DBC golden bytes (CRC8=0xB3)");
    hil::PlantSensorFb dec_fb{};

    // HIL_SETPOINT_CMD golden bytes check
    hil::HilSetpointCmd sp{};
    sp.ref_speed_rads = 100.0;
    sp.enable_cmd = true;
    sp.rolling_counter = 15U;
    const auto raw_sp = hil::pack_hil_setpoint_cmd(sp);
    const std::array<uint8_t, 8> expected_sp_bytes{0x10U, 0x27U, 0x01U, 0x00U,
                                                   0x00U, 0x00U, 0x0FU, 0x66U};
    expect_true(raw_sp == expected_sp_bytes,
                "HIL_SETPOINT_CMD matches cantools DBC golden bytes (CRC8=0x66)");
    const auto st_fb = hil::unpack_plant_sensor_fb(raw_fb, hil::kCanDlc, dec_fb);
    expect_true(st_fb.ok && st_fb.crc_valid, "PLANT_SENSOR_FB valid E2E decode");
    expect_near(dec_fb.motor_speed_rads, -123.45, 1e-6, "PLANT_SENSOR_FB Motor_Speed_RadS");
    expect_near(dec_fb.motor_pos_rad, -3.14, 1e-6, "PLANT_SENSOR_FB Motor_Pos_Rad");
    expect_near(dec_fb.load_torque_nm, 0.750, 1e-6, "PLANT_SENSOR_FB Load_Torque_Nm");
    expect_true(dec_fb.rolling_counter == 12U && dec_fb.plant_status == 0x03U,
                "PLANT_SENSOR_FB counter & status nibble");

    // Rolling counter wrap-around 15 -> 0
    hil::RollingCounterTracker tracker(1U);
    expect_true(tracker.check_and_update(14U), "RollingCounter init=14");
    expect_true(tracker.check_and_update(15U), "RollingCounter 14->15");
    expect_true(tracker.check_and_update(0U), "RollingCounter wrap 15->0");
    expect_true(!tracker.check_and_update(0U), "RollingCounter detects frozen counter 0->0");
    expect_true(!tracker.check_and_update(3U), "RollingCounter detects jump 0->3");
    expect_true(tracker.check_and_update(4U), "RollingCounter recovers after jump 3->4");
}

void test_servo_open_loop_rk4_analytical() {
    hil::ServoParams params{};
    params.inertia_kg_m2 = 0.005;
    params.damping_nms_per_rad = 0.02;
    params.max_torque_nm = 5.0;
    params.substep_s = 0.001;

    hil::ServoPlant plant(params);
    const double tau0 = 1.0;
    const double tau_m = params.inertia_kg_m2 / params.damping_nms_per_rad;  // 0.25 s
    const double omega_ss = tau0 / params.damping_nms_per_rad;             // 50.0 rad/s

    // Simulate with variable jittered dt around 10 ms to verify sub-stepping immunity
    double t = 0.0;
    double speed_at_tau_m = 0.0;
    bool captured_tau_m = false;
    const double dt_pattern[4] = {0.009, 0.011, 0.010, 0.010};  // avg 10 ms

    int idx = 0;
    while (t < 3.0) {
        const double dt = dt_pattern[idx % 4];
        ++idx;
        const bool ok = plant.step(dt, tau0, 0.0);
        if (!ok) {
            expect_true(false, "ServoPlant step unexpectedly returned false");
            return;
        }
        t += dt;
        if (!captured_tau_m && t >= tau_m - 1e-9) {
            speed_at_tau_m = plant.state().speed_rads;
            captured_tau_m = true;
            const double expected_at_t = omega_ss * (1.0 - std::exp(-t / tau_m));
            expect_near(speed_at_tau_m, expected_at_t, 1e-4,
                        "RK4 analytical match at t ~= tau_m (63.2% rise)");
        }
    }

    const double expected_final = omega_ss * (1.0 - std::exp(-t / tau_m));
    expect_near(plant.state().speed_rads, expected_final, 1e-4,
                "RK4 steady-state speed matches tau_0 / b");
    expect_true(plant.state().position_wrapped_rad >= -3.1415927 &&
                    plant.state().position_wrapped_rad < 3.1415927,
                "Wrapped position stays strictly in [-pi, pi)");
}

void test_servo_saturation_and_nan_sentinel() {
    hil::ServoParams params{};
    params.max_torque_nm = 5.0;
    hil::ServoPlant plant(params);

    expect_true(plant.step(0.01, 9.5, 0.0), "Over-limit torque step succeeds with clamping");
    expect_true(plant.state().torque_saturated, "Torque saturation flag raised");
    expect_near(plant.state().applied_torque_nm, 5.0, 1e-9, "Applied torque clamped to +5.0 Nm");

    const double nan_val = std::numeric_limits<double>::quiet_NaN();
    expect_true(!plant.step(0.01, nan_val, 0.0), "NaN torque rejected by finite sentinel");
    expect_true(!plant.state().state_valid, "State marked invalid on NaN rejection");
    expect_true(std::isfinite(plant.state().speed_rads), "Speed stays finite after NaN input");
}

void test_fault_injector_modes() {
    // 1. Bus delay queue (20 ms)
    hil::FaultConfig delay_cfg{};
    delay_cfg.tx_delay_ms = 20.0;
    hil::FaultInjector inj_delay(delay_cfg);

    hil::PlantSensorFb fb{};
    fb.motor_speed_rads = 10.0;
    fb.rolling_counter = 1U;
    const auto f1 = hil::pack_plant_sensor_fb(fb);

    std::vector<std::array<uint8_t, 8>> ready;
    inj_delay.process_tx_frame(0.000, hil::kCanIdPlantSensorFb, f1, ready);
    expect_true(ready.empty(), "Delayed frame (20 ms) held at t=0.000 s");
    inj_delay.flush_due_frames(0.015, ready);
    expect_true(ready.empty(), "Delayed frame (20 ms) still held at t=0.015 s");
    inj_delay.flush_due_frames(0.020, ready);
    expect_true(ready.size() == 1U && ready[0] == f1, "Delayed frame released at t=0.020 s");

    // 2. CRC corruption & step load window
    hil::FaultConfig corrupt_cfg{};
    corrupt_cfg.corrupt_crc = true;
    corrupt_cfg.corrupt_start_s = 1.0;
    corrupt_cfg.corrupt_duration_s = 0.5;
    corrupt_cfg.step_load_torque_nm = 1.5;
    corrupt_cfg.step_load_start_s = 2.0;
    hil::FaultInjector inj_corrupt(corrupt_cfg);

    ready.clear();
    inj_corrupt.process_tx_frame(0.5, hil::kCanIdPlantSensorFb, f1, ready);
    expect_true(ready.size() == 1U && ready[0][7] == f1[7], "CRC intact outside corruption window");

    ready.clear();
    inj_corrupt.process_tx_frame(1.2, hil::kCanIdPlantSensorFb, f1, ready);
    expect_true(ready.size() == 1U && ready[0][7] != f1[7], "CRC corrupted inside window");

    expect_near(inj_corrupt.active_load_torque(1.9), 0.0, 1e-9, "Step load 0 before start");
    expect_near(inj_corrupt.active_load_torque(2.1), 1.5, 1e-9, "Step load 1.5 Nm after start");
}

}  // namespace

int main() {
    test_crc8_sae_j1850_standard_vector();
    test_e2e_pack_unpack_roundtrip();
    test_servo_open_loop_rk4_analytical();
    test_servo_saturation_and_nan_sentinel();
    test_fault_injector_modes();

    if (g_failures > 0) {
        std::cerr << "\nUnit tests FAILED (" << g_failures << " failure(s)).\n";
        return 1;
    }
    std::cout << "\nAll C++17 HIL unit tests PASSED.\n";
    return 0;
}
