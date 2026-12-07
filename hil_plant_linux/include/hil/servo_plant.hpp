#ifndef HIL_SERVO_PLANT_HPP
#define HIL_SERVO_PLANT_HPP

namespace hil {

struct ServoParams {
    double inertia_kg_m2{0.005};       // J [kg*m^2]
    double damping_nms_per_rad{0.02};  // b [N*m*s/rad]
    double max_torque_nm{5.0};         // tau_max [N*m]
    double substep_s{0.001};           // Fixed RK4 micro-step [s]
    double max_step_dt_s{0.050};       // Upper clamp on single-cycle dt [s]
};

struct ServoState {
    double position_unwrapped_rad{0.0};
    double position_wrapped_rad{0.0};
    double speed_rads{0.0};
    double applied_torque_nm{0.0};
    double load_torque_nm{0.0};
    bool torque_saturated{false};
    bool state_valid{true};
};

/// Wrap angle in radians to [-pi, pi).
double wrap_angle_pi(double angle_rad) noexcept;

/// Second-order DC servo actuator plant with RK4 sub-stepping and finite-value guards.
class ServoPlant {
public:
    explicit ServoPlant(const ServoParams& params);

    /// Advance plant dynamics across dt_s using fixed-microstep RK4 integration.
    /// Returns false if non-finite inputs or numerical divergence are detected.
    bool step(double dt_s, double commanded_torque_nm, double load_torque_nm) noexcept;

    void reset(double initial_pos_rad = 0.0, double initial_speed_rads = 0.0) noexcept;

    const ServoState& state() const noexcept { return state_; }
    const ServoParams& params() const noexcept { return params_; }

private:
    void rk4_single_step(double h, double applied_torque_nm, double load_torque_nm) noexcept;

    ServoParams params_;
    ServoState state_;
};

}  // namespace hil

#endif  // HIL_SERVO_PLANT_HPP
