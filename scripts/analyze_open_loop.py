#!/usr/bin/env python3
"""Verify HIL open-loop step telemetry against exact analytical DC servo dynamics and plot results."""

from __future__ import annotations

import argparse
import pathlib
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd


def parse_args() -> argparse.Namespace:
    repo_root = pathlib.Path(__file__).resolve().parent.parent
    parser = argparse.ArgumentParser(
        description="Analyze open-loop step response CSV against exact analytical servo dynamics."
    )
    parser.add_argument(
        "--csv",
        default=str(repo_root / "logs" / "open_loop_step.csv"),
        help="Input telemetry CSV produced by hil_plant",
    )
    parser.add_argument(
        "--output-plot",
        default=str(repo_root / "docs" / "open_loop_step_validation.png"),
        help="Output PNG path for analytical vs measured comparison figure",
    )
    parser.add_argument("--inertia", type=float, default=0.005, help="Inertia J [kg*m^2]")
    parser.add_argument("--damping", type=float, default=0.02, help="Damping b [N*m*s/rad]")
    parser.add_argument("--step-torque-nm", type=float, default=1.0, help="Step torque tau_0 [Nm]")
    parser.add_argument("--period-ms", type=float, default=10.0, help="Nominal CAN cycle period [ms]")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    csv_path = pathlib.Path(args.csv)
    if not csv_path.is_file():
        print(f"[FAIL] CSV file not found: {csv_path}", file=sys.stderr)
        return 1

    df = pd.read_csv(csv_path)
    if df.empty:
        print("[FAIL] CSV log is empty", file=sys.stderr)
        return 1

    # Detect exact onset of applied torque step
    step_mask = df["applied_torque_nm"].abs() >= (0.5 * abs(args.step_torque_nm))
    if not step_mask.any():
        print("[FAIL] No torque step detected in CSV telemetry", file=sys.stderr)
        return 1

    first_step_pos = int(np.flatnonzero(step_mask.to_numpy())[0])
    # Plant integrates across dt_k using applied_torque_k from t_{k-1} to t_k
    t_step_onset = (
        float(df.iloc[first_step_pos - 1]["elapsed_s"])
        if first_step_pos > 0
        else float(df.iloc[first_step_pos]["elapsed_s"]) - float(df.iloc[first_step_pos]["dt_s"])
    )

    # Identify end of continuous step plateau (before runner stops and timeout drops torque back to 0)
    after_start = step_mask.to_numpy()[first_step_pos:]
    off_indices = np.flatnonzero(~after_start)
    last_step_pos = (
        first_step_pos + int(off_indices[0]) - 1
        if len(off_indices) > 0
        else len(df) - 1
    )

    step_df = df.iloc[first_step_pos : last_step_pos + 1].copy()
    t_rel_all = df["elapsed_s"].to_numpy() - t_step_onset
    t_rel_step = step_df["elapsed_s"].to_numpy() - t_step_onset

    tau_m_theory = args.inertia / args.damping
    omega_ss_theory = args.step_torque_nm / args.damping

    omega_theory_all = np.where(
        t_rel_all >= 0.0,
        omega_ss_theory * (1.0 - np.exp(-np.maximum(t_rel_all, 0.0) / tau_m_theory)),
        0.0,
    )
    omega_theory_step = omega_ss_theory * (1.0 - np.exp(-t_rel_step / tau_m_theory))
    omega_meas_step = step_df["motor_speed_rads"].to_numpy()

    residual_step = omega_meas_step - omega_theory_step
    rmse_rads = float(np.sqrt(np.mean(residual_step**2)))
    max_abs_err_rads = float(np.max(np.abs(residual_step)))

    # Steady-state speed: mean of final 20% of the step window
    tail_start = max(1, int(0.8 * len(step_df)))
    omega_ss_meas = float(np.mean(omega_meas_step[tail_start:]))
    ss_rel_err_pct = abs(omega_ss_meas - omega_ss_theory) / abs(omega_ss_theory) * 100.0

    # 63.212% rise time via linear interpolation across threshold crossing
    target_632 = omega_ss_theory * (1.0 - np.exp(-1.0))
    cross_indices = np.flatnonzero(omega_meas_step >= target_632)
    if len(cross_indices) == 0:
        print("[FAIL] Motor speed never reached 63.2% of steady-state target", file=sys.stderr)
        return 1
    c_idx = int(cross_indices[0])
    if c_idx == 0:
        t_632_meas = float(t_rel_step[0])
    else:
        w0, w1 = float(omega_meas_step[c_idx - 1]), float(omega_meas_step[c_idx])
        t0, t1 = float(t_rel_step[c_idx - 1]), float(t_rel_step[c_idx])
        frac = (target_632 - w0) / (w1 - w0) if abs(w1 - w0) > 1e-12 else 0.0
        t_632_meas = t0 + frac * (t1 - t0)

    t_632_err_ms = abs(t_632_meas - tau_m_theory) * 1e3
    t_632_rel_err_pct = abs(t_632_meas - tau_m_theory) / tau_m_theory * 100.0

    # Real-time loop timing metrics (exclude cycle 0 where dt=0)
    dt_ms = df["dt_s"].to_numpy()[1:] * 1e3
    jitter_ms = np.abs(dt_ms - args.period_ms)
    exec_us = df["loop_exec_us"].to_numpy()

    crc_errors = int(df["rx_crc_errors"].iloc[-1])
    rc_errors = int(df["rx_counter_errors"].iloc[-1])

    print("=== Open-Loop HIL Plant Analytical Validation Report ===")
    print(f"Parameters      : J={args.inertia} kg*m^2, b={args.damping} N*m*s/rad, tau_0={args.step_torque_nm} Nm")
    print(f"Steady-State    : theory={omega_ss_theory:.4f} rad/s | measured={omega_ss_meas:.4f} rad/s | err={ss_rel_err_pct:.4f}%")
    print(f"63.2% Rise Time : theory={tau_m_theory*1e3:.3f} ms | measured={t_632_meas*1e3:.3f} ms | err={t_632_err_ms:.3f} ms ({t_632_rel_err_pct:.3f}%)")
    print(f"Trajectory Fit  : RMSE={rmse_rads*1e3:.4f} mrad/s | max |err|={max_abs_err_rads*1e3:.4f} mrad/s")
    print(f"Loop Timing     : dt mean={np.mean(dt_ms):.3f} ms | p99 |jitter|={np.percentile(jitter_ms, 99):.3f} ms | max |jitter|={np.max(jitter_ms):.3f} ms")
    print(f"Loop Compute    : exec mean={np.mean(exec_us):.1f} us | p99={np.percentile(exec_us, 99):.1f} us | max={np.max(exec_us):.1f} us")
    print(f"E2E Integrity   : RX CRC errors={crc_errors} | RX Rolling Counter errors={rc_errors}")

    # Generate 3-panel industrial verification plot
    out_path = pathlib.Path(args.output_plot)
    out_path.parent.mkdir(parents=True, exist_ok=True)

    fig, axes = plt.subplots(3, 1, figsize=(10.5, 9.2), sharex=False, constrained_layout=True)

    # Trim plotting window neatly around [-0.20s, step end]
    plot_mask = (t_rel_all >= -0.25) & (np.arange(len(df)) <= last_step_pos)
    t_plot = t_rel_all[plot_mask]
    w_meas_plot = df["motor_speed_rads"].to_numpy()[plot_mask]
    w_theo_plot = omega_theory_all[plot_mask]
    tau_plot = df["applied_torque_nm"].to_numpy()[plot_mask]

    # Panel 1: Speed response vs analytical theory
    ax1 = axes[0]
    ax1.plot(t_plot, w_theo_plot, linestyle="--", linewidth=2.0, color="#1f77b4", label=r"Analytical: $\omega(t) = (\tau_0/b)(1 - e^{-t/\tau_m})$")
    ax1.plot(t_plot, w_meas_plot, linewidth=1.6, color="#d62728", alpha=0.9, label="HIL Plant Measured (RK4 + SocketCAN)")
    ax1.axhline(omega_ss_theory, linestyle=":", color="#2ca02c", linewidth=1.2, label=rf"$\omega_{{ss}} = \tau_0/b = {omega_ss_theory:.2f}$ rad/s")
    ax1.axvline(tau_m_theory, linestyle=":", color="#9467bd", linewidth=1.2, label=rf"$\tau_m = J/b = {tau_m_theory*1e3:.1f}$ ms (63.2%)")
    ax1.scatter([t_632_meas], [target_632], color="#9467bd", zorder=5, s=40)
    ax1.set_title("Open-Loop DC Servo Step Response Validation (HIL Plant vs. Exact Analytical Model)", fontsize=11.5, fontweight="bold")
    ax1.set_ylabel("Motor Speed [rad/s]")
    ax1.set_xlabel("Time Since Step Onset [s]")
    ax1.grid(True, linestyle="--", alpha=0.45)
    ax1.legend(loc="lower right", fontsize=8.8)

    # Panel 2: Tracking error (mrad/s) & Applied torque
    ax2 = axes[1]
    err_mrad = (w_meas_plot - w_theo_plot) * 1e3
    ax2.plot(t_plot, err_mrad, color="#ff7f0e", linewidth=1.4, label="Speed Residual (Measured - Theory)")
    ax2.axhline(0.0, color="black", linewidth=0.8, alpha=0.6)
    ax2.set_ylabel("Speed Error [mrad/s]", color="#d95f02")
    ax2.set_xlabel("Time Since Step Onset [s]")
    ax2.set_title(f"Numerical Integration Residual (RMSE = {rmse_rads*1e3:.3f} mrad/s) & Commanded Torque", fontsize=10.5)
    ax2.grid(True, linestyle="--", alpha=0.45)

    ax2_r = ax2.twinx()
    ax2_r.step(t_plot, tau_plot, where="post", color="#17becf", linewidth=1.2, alpha=0.85, label="Applied Torque [Nm]")
    ax2_r.set_ylabel("Torque [Nm]", color="#17becf")
    ax2_r.set_ylim(-0.2, args.step_torque_nm * 1.4)

    lines1, labels1 = ax2.get_legend_handles_labels()
    lines2, labels2 = ax2_r.get_legend_handles_labels()
    ax2.legend(lines1 + lines2, labels1 + labels2, loc="upper right", fontsize=8.8)

    # Panel 3: Real-time Linux loop determinism
    ax3 = axes[2]
    t_timing = df["elapsed_s"].to_numpy()[1:]
    ax3.plot(t_timing, dt_ms, color="#2ca02c", linewidth=1.1, label="Measured Loop Period dt [ms]")
    ax3.axhline(args.period_ms, color="black", linestyle="--", linewidth=0.9, label=f"Target Period ({args.period_ms:.1f} ms)")
    ax3.set_ylabel("Cycle Period dt [ms]", color="#2ca02c")
    ax3.set_xlabel("Monotonic Elapsed Time [s]")
    ax3.set_title(
        f"Real-Time Loop Determinism (p99 |jitter| = {np.percentile(jitter_ms, 99):.3f} ms, "
        f"p99 compute = {np.percentile(exec_us, 99):.1f} us)",
        fontsize=10.5,
    )
    ax3.grid(True, linestyle="--", alpha=0.45)

    ax3_r = ax3.twinx()
    ax3_r.plot(t_timing, exec_us[1:], color="#8c564b", linewidth=1.0, alpha=0.8, label="Loop Compute Time [us]")
    ax3_r.set_ylabel("Compute Time [us]", color="#8c564b")

    lines3, labels3 = ax3.get_legend_handles_labels()
    lines4, labels4 = ax3_r.get_legend_handles_labels()
    ax3.legend(lines3 + lines4, labels3 + labels4, loc="upper right", fontsize=8.8)

    fig.savefig(out_path, dpi=200)
    plt.close(fig)
    print(f"[PASS] Saved validation plot -> {out_path}")

    # Strict acceptance gates
    passed = True
    if ss_rel_err_pct > 0.1:
        print(f"[FAIL] Steady-state error {ss_rel_err_pct:.4f}% exceeds 0.1% gate", file=sys.stderr)
        passed = False
    if t_632_err_ms > 1.0:
        print(f"[FAIL] 63.2% rise time error {t_632_err_ms:.3f} ms exceeds 1.0 ms gate", file=sys.stderr)
        passed = False
    if rmse_rads > 0.05:
        print(f"[FAIL] Trajectory RMSE {rmse_rads:.5f} rad/s exceeds 0.05 rad/s gate", file=sys.stderr)
        passed = False
    if crc_errors > 0 or rc_errors > 0:
        print(f"[FAIL] Non-zero E2E RX errors (CRC={crc_errors}, RC={rc_errors})", file=sys.stderr)
        passed = False

    if not passed:
        return 1

    print("[PASS] All open-loop analytical verification gates PASSED.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
