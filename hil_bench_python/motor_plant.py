"""Second-order electromechanical 24V DC motor plant with nonlinear friction, thermal drift, and sensor quantization."""

from __future__ import annotations

import math
import random
from dataclasses import dataclass


@dataclass(frozen=True)
class DCMotorParams:
    """Nominal electromechanical parameters of the 24V DC servo motor plant."""

    resistance_ohm: float = 2.0          # Nominal armature resistance R at 25 degC [Ohm]
    inductance_h: float = 0.005          # Armature inductance L [H] (tau_e = 2.5 ms)
    kt_nm_per_a: float = 0.10            # Torque constant Kt [N*m/A]
    ke_v_per_rads: float = 0.10          # Back-EMF constant Ke [V/(rad/s)]
    inertia_kg_m2: float = 0.001         # Rotor inertia J [kg*m^2]
    damping_nms_per_rad: float = 0.0005  # Viscous damping b [N*m/(rad/s)]
    v_rail_max: float = 24.0             # DC bus supply rail clamp [V]
    ocp_threshold_a: float = 8.0         # Overcurrent warning/trip threshold [A]
    substeps_per_cycle: int = 20         # 20 x 0.5 ms RK4 micro-steps per 10 ms CAN cycle


@dataclass(frozen=True)
class MotorRealismConfig:
    """Optional real-world physical nonlinearities, thermal drift, and sensor imperfections."""

    enable_friction: bool = False
    coulomb_friction_nm: float = 0.018   # Kinetic Coulomb friction torque [N*m]
    stiction_nm: float = 0.025           # Static breakaway friction torque [N*m]
    stribeck_vel_rads: float = 2.0       # Stribeck characteristic velocity [rad/s]
    friction_reg_rads: float = 0.3       # Smooth tanh regularization width [rad/s]

    enable_thermal: bool = False
    ambient_temp_c: float = 25.0         # Ambient temperature [degC]
    initial_temp_c: float = 25.0         # Initial winding temperature (e.g., 95 C for hot soak)
    thermal_r_k_per_w: float = 4.0       # Winding-to-ambient thermal resistance [K/W]
    thermal_c_j_per_k: float = 2.5       # Winding thermal capacitance [J/K]
    copper_alpha_per_k: float = 0.00393  # Copper resistance temperature coefficient [1/K]

    enable_sensor_noise: bool = False
    encoder_cpr: int = 4096              # 1024 PPR x4 quadrature (~1.465 RPM step @ 100 Hz)
    speed_noise_std_rpm: float = 1.5     # Additive Gaussian speed noise [RPM]
    current_noise_std_a: float = 0.03    # Shunt ADC current noise [A]
    rng_seed: int = 42


class DCMotorPlant:
    """Real-time 2nd-order DC motor simulator with High-Z cutoff, Stribeck friction, and thermal drift."""

    def __init__(
        self,
        params: DCMotorParams | None = None,
        realism: MotorRealismConfig | None = None,
    ) -> None:
        self.params = params or DCMotorParams()
        self.realism = realism or MotorRealismConfig()
        self._rng = random.Random(self.realism.rng_seed)

        self.current_a: float = 0.0
        self.omega_rads: float = 0.0
        self.winding_temp_c: float = self.realism.initial_temp_c
        self.last_voltage_v: float = 0.0
        self.last_load_torque_nm: float = 0.0
        self.bridge_enabled: bool = False
        self.overcurrent_active: bool = False

    def reset(self) -> None:
        self.current_a = 0.0
        self.omega_rads = 0.0
        self.winding_temp_c = self.realism.initial_temp_c
        self.last_voltage_v = 0.0
        self.last_load_torque_nm = 0.0
        self.bridge_enabled = False
        self.overcurrent_active = False
        self._rng.seed(self.realism.rng_seed)

    @property
    def speed_rpm(self) -> float:
        return self.omega_rads * 60.0 / (2.0 * math.pi)

    @property
    def effective_resistance_ohm(self) -> float:
        if not self.realism.enable_thermal:
            return self.params.resistance_ohm
        dt_c = self.winding_temp_c - 25.0
        return self.params.resistance_ohm * (1.0 + self.realism.copper_alpha_per_k * dt_c)

    def _friction_torque(self, omega_rads: float) -> float:
        if not self.realism.enable_friction:
            return 0.0
        r = self.realism
        ratio = omega_rads / r.stribeck_vel_rads
        mag = r.coulomb_friction_nm + (r.stiction_nm - r.coulomb_friction_nm) * math.exp(
            -(ratio * ratio)
        )
        return mag * math.tanh(omega_rads / r.friction_reg_rads)

    def _derivatives_driven(
        self,
        current_a: float,
        omega_rads: float,
        voltage_v: float,
        load_torque_nm: float,
        r_eff: float,
    ) -> tuple[float, float]:
        p = self.params
        di_dt = (voltage_v - r_eff * current_a - p.ke_v_per_rads * omega_rads) / p.inductance_h
        tau_fric = self._friction_torque(omega_rads)
        domega_dt = (
            p.kt_nm_per_a * current_a
            - p.damping_nms_per_rad * omega_rads
            - tau_fric
            - load_torque_nm
        ) / p.inertia_kg_m2
        return di_dt, domega_dt

    def _domega_coast(self, omega_rads: float, load_torque_nm: float) -> float:
        p = self.params
        tau_fric = self._friction_torque(omega_rads)
        return (-p.damping_nms_per_rad * omega_rads - tau_fric - load_torque_nm) / p.inertia_kg_m2

    def sample_sensors(self, dt_s: float = 0.01) -> tuple[float, float]:
        """Return (measured_speed_rpm, measured_current_a) including optional encoder quantization & noise."""
        speed = self.speed_rpm
        current = self.current_a
        if not self.realism.enable_sensor_noise:
            return speed, current

        r = self.realism
        if r.encoder_cpr > 0 and dt_s > 0.0:
            # M-method encoder quantization step: 60 / (CPR * dt) RPM
            rpm_step = 60.0 / (r.encoder_cpr * dt_s)
            speed = round(speed / rpm_step) * rpm_step
        if r.speed_noise_std_rpm > 0.0:
            speed += self._rng.gauss(0.0, r.speed_noise_std_rpm)
        if r.current_noise_std_a > 0.0:
            current += self._rng.gauss(0.0, r.current_noise_std_a)
        return speed, current

    def step(
        self,
        voltage_v: float,
        load_torque_nm: float,
        dt_s: float = 0.01,
        bridge_enabled: bool = True,
    ) -> None:
        """Advance motor states across dt_s using fixed-substep 4th-order Runge-Kutta (RK4)."""
        if not (math.isfinite(voltage_v) and math.isfinite(load_torque_nm) and math.isfinite(dt_s)):
            raise ValueError("Non-finite input passed to DCMotorPlant.step()")
        if dt_s <= 0.0:
            return

        v_clamped = max(-self.params.v_rail_max, min(self.params.v_rail_max, voltage_v))
        self.last_voltage_v = v_clamped
        self.last_load_torque_nm = load_torque_nm
        self.bridge_enabled = bridge_enabled

        n_sub = max(1, self.params.substeps_per_cycle)
        h = dt_s / n_sub
        i = self.current_a
        w = self.omega_rads
        r_eff = self.effective_resistance_ohm

        if bridge_enabled:
            for _ in range(n_sub):
                k1_i, k1_w = self._derivatives_driven(i, w, v_clamped, load_torque_nm, r_eff)
                k2_i, k2_w = self._derivatives_driven(
                    i + 0.5 * h * k1_i, w + 0.5 * h * k1_w, v_clamped, load_torque_nm, r_eff
                )
                k3_i, k3_w = self._derivatives_driven(
                    i + 0.5 * h * k2_i, w + 0.5 * h * k2_w, v_clamped, load_torque_nm, r_eff
                )
                k4_i, k4_w = self._derivatives_driven(
                    i + h * k3_i, w + h * k3_w, v_clamped, load_torque_nm, r_eff
                )
                i += (h / 6.0) * (k1_i + 2.0 * k2_i + 2.0 * k3_i + k4_i)
                w += (h / 6.0) * (k1_w + 2.0 * k2_w + 2.0 * k3_w + k4_w)
        else:
            # High-Z MOSFET bridge disable: open-circuit armature (i = 0 A), viscous + friction coasting
            i = 0.0
            for _ in range(n_sub):
                k1_w = self._domega_coast(w, load_torque_nm)
                k2_w = self._domega_coast(w + 0.5 * h * k1_w, load_torque_nm)
                k3_w = self._domega_coast(w + 0.5 * h * k2_w, load_torque_nm)
                k4_w = self._domega_coast(w + h * k3_w, load_torque_nm)
                w += (h / 6.0) * (k1_w + 2.0 * k2_w + 2.0 * k3_w + k4_w)

        if not (math.isfinite(i) and math.isfinite(w)):
            self.reset()
            raise FloatingPointError("Numerical divergence detected in DCMotorPlant RK4 step")

        self.current_a = i
        self.omega_rads = w
        self.overcurrent_active = abs(i) > self.params.ocp_threshold_a

        # First-order copper winding thermal balance (slow compared to 10 ms tick)
        if self.realism.enable_thermal:
            r_cfg = self.realism
            p_copper_w = (i * i) * r_eff
            p_diss_w = (self.winding_temp_c - r_cfg.ambient_temp_c) / r_cfg.thermal_r_k_per_w
            self.winding_temp_c += dt_s * (p_copper_w - p_diss_w) / r_cfg.thermal_c_j_per_k
