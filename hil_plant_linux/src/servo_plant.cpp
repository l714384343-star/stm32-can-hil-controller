#include "hil/servo_plant.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace hil {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;
}  // namespace

double wrap_angle_pi(double angle_rad) noexcept {
    if (!std::isfinite(angle_rad)) {
        return 0.0;
    }
    double wrapped = std::fmod(angle_rad + kPi, kTwoPi);
    if (wrapped < 0.0) {
        wrapped += kTwoPi;
    }
    return wrapped - kPi;
}

ServoPlant::ServoPlant(const ServoParams& params) : params_(params) {
    if (!std::isfinite(params_.inertia_kg_m2) || params_.inertia_kg_m2 <= 0.0) {
        throw std::invalid_argument("ServoParams.inertia_kg_m2 must be finite and > 0");
    }
    if (!std::isfinite(params_.damping_nms_per_rad) || params_.damping_nms_per_rad < 0.0) {
        throw std::invalid_argument("ServoParams.damping_nms_per_rad must be finite and >= 0");
    }
    if (!std::isfinite(params_.max_torque_nm) || params_.max_torque_nm <= 0.0) {
        throw std::invalid_argument("ServoParams.max_torque_nm must be finite and > 0");
    }
    if (!std::isfinite(params_.substep_s) || params_.substep_s <= 0.0) {
        throw std::invalid_argument("ServoParams.substep_s must be finite and > 0");
    }
    if (!std::isfinite(params_.max_step_dt_s) || params_.max_step_dt_s <= 0.0) {
        throw std::invalid_argument("ServoParams.max_step_dt_s must be finite and > 0");
    }
    reset(0.0, 0.0);
}

void ServoPlant::reset(double initial_pos_rad, double initial_speed_rads) noexcept {
    const double safe_pos = std::isfinite(initial_pos_rad) ? initial_pos_rad : 0.0;
    const double safe_speed = std::isfinite(initial_speed_rads) ? initial_speed_rads : 0.0;
    state_.position_unwrapped_rad = safe_pos;
    state_.position_wrapped_rad = wrap_angle_pi(safe_pos);
    state_.speed_rads = safe_speed;
    state_.applied_torque_nm = 0.0;
    state_.load_torque_nm = 0.0;
    state_.torque_saturated = false;
    state_.state_valid = true;
}

void ServoPlant::rk4_single_step(double h,
                                 double applied_torque_nm,
                                 double load_torque_nm) noexcept {
    const double inv_j = 1.0 / params_.inertia_kg_m2;
    const double b = params_.damping_nms_per_rad;
    const double net_drive = applied_torque_nm - load_torque_nm;

    auto angular_accel = [inv_j, b, net_drive](double omega) noexcept -> double {
        return (net_drive - b * omega) * inv_j;
    };

    const double w0 = state_.speed_rads;

    const double k1_theta = w0;
    const double k1_w = angular_accel(w0);

    const double w2 = w0 + 0.5 * h * k1_w;
    const double k2_theta = w2;
    const double k2_w = angular_accel(w2);

    const double w3 = w0 + 0.5 * h * k2_w;
    const double k3_theta = w3;
    const double k3_w = angular_accel(w3);

    const double w4 = w0 + h * k3_w;
    const double k4_theta = w4;
    const double k4_w = angular_accel(w4);

    state_.position_unwrapped_rad += (h / 6.0) * (k1_theta + 2.0 * k2_theta + 2.0 * k3_theta + k4_theta);
    state_.speed_rads += (h / 6.0) * (k1_w + 2.0 * k2_w + 2.0 * k3_w + k4_w);
}

bool ServoPlant::step(double dt_s, double commanded_torque_nm, double load_torque_nm) noexcept {
    // Pre-step finite sentinel on all inputs and internal state
    if (!std::isfinite(dt_s) || !std::isfinite(commanded_torque_nm) ||
        !std::isfinite(load_torque_nm) || !std::isfinite(state_.speed_rads) ||
        !std::isfinite(state_.position_unwrapped_rad)) {
        reset(0.0, 0.0);
        state_.state_valid = false;
        return false;
    }

    const double clamped_dt = std::clamp(dt_s, 0.0, params_.max_step_dt_s);
    const double tau_applied = std::clamp(commanded_torque_nm,
                                          -params_.max_torque_nm,
                                          params_.max_torque_nm);
    const bool saturated = std::abs(commanded_torque_nm) > (params_.max_torque_nm + 1e-12);

    state_.applied_torque_nm = tau_applied;
    state_.load_torque_nm = load_torque_nm;
    state_.torque_saturated = saturated;

    // Fixed micro-step sub-stepping suppresses Linux scheduler jitter
    double remaining = clamped_dt;
    while (remaining > 1e-12) {
        const double h = (remaining > params_.substep_s) ? params_.substep_s : remaining;
        rk4_single_step(h, tau_applied, load_torque_nm);
        remaining -= h;
    }

    // Post-step finite sentinel: never allow NaN/Inf to leak onto CAN bus
    if (!std::isfinite(state_.speed_rads) || !std::isfinite(state_.position_unwrapped_rad)) {
        reset(0.0, 0.0);
        state_.state_valid = false;
        return false;
    }

    state_.position_wrapped_rad = wrap_angle_pi(state_.position_unwrapped_rad);
    state_.state_valid = true;
    return true;
}

}  // namespace hil
