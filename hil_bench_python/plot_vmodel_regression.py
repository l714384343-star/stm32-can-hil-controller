#!/usr/bin/env python3
"""Generate V-Model STM32 firmware upgrade regression comparison (v1 PI vs v2 PI+FF & ISO 26262 Latch)."""

from __future__ import annotations

import csv
import math
import pathlib
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt


def load_csv(path: pathlib.Path) -> list[dict[str, float]]:
    with path.open("r", newline="") as f:
        return [{k: float(v) for k, v in r.items()} for r in csv.DictReader(f)]


def step_metrics(rows: list[dict[str, float]], spd_key: str) -> tuple[float, float, float, float]:
    step_r = [r for r in rows if 0.5 <= r["time_s"] < 3.0]
    t10 = next((r["time_s"] for r in step_r if r[spd_key] >= 100.0), math.nan)
    t90 = next((r["time_s"] for r in step_r if r[spd_key] >= 900.0), math.nan)
    rise = (t90 - t10) * 1e3
    os_pct = max(0.0, (max(r[spd_key] for r in step_r) - 1000.0) / 10.0)
    load_r = [r for r in rows if 3.0 <= r["time_s"] < 5.5]
    min_r = min(load_r, key=lambda r: r[spd_key])
    droop = 1000.0 - min_r[spd_key]
    post = [r for r in load_r if r["time_s"] >= min_r["time_s"]]
    rec = next(
        ((r["time_s"] - 3.0) * 1e3 for i, r in enumerate(post) if all(abs(p[spd_key] - 1000.0) <= 5.0 for p in post[i:])),
        math.nan,
    )
    return rise, os_pct, droop, rec


def ramp_lag(rows: list[dict[str, float]]) -> float:
    seg = [r for r in rows if 1.05 <= r["time_s"] <= 1.38]
    return max(abs(r["cmd_target_rpm"] - r["speed_rpm"]) for r in seg)


def main() -> int:
    root = pathlib.Path(__file__).resolve().parent
    s_v1 = load_csv(root / "logs_suite_v1_before" / "01_baseline_ideal.csv")
    s_v2 = load_csv(root / "logs_suite" / "01_baseline_ideal.csv")
    r_v1 = load_csv(root / "hil_log_ramp_v1_before.csv")
    r_v2 = load_csv(root / "hil_log_ramp_industrial.csv")
    m_v1 = load_csv(root / "logs_suite_v1_before" / "06_fault_bus_silence.csv")
    m_v2 = load_csv(root / "logs_suite" / "06_fault_bus_silence.csv")

    m1 = step_metrics(s_v1, "true_speed_rpm")
    m2 = step_metrics(s_v2, "true_speed_rpm")
    lag1 = ramp_lag(r_v1)
    lag2 = ramp_lag(r_v2)

    print("=== V-Model STM32 Firmware Upgrade Quantitative Delta ===")
    print(f"Step Rise (10-90%) : v1={m1[0]:.1f} ms  ->  v2={m2[0]:.1f} ms")
    print(f"Step Overshoot     : v1={m1[1]:.2f}%   ->  v2={m2[1]:.2f}%")
    print(f"+0.20 Nm Droop     : v1={m1[2]:.1f} RPM ->  v2={m2[2]:.1f} RPM")
    print(f"Load Rec (+-5 RPM) : v1={m1[3]:.0f} ms  ->  v2={m2[3]:.0f} ms")
    print(f"Ramp Tracking Lag  : v1={lag1:.1f} RPM ->  v2={lag2:.1f} RPM")

    fig, axes = plt.subplots(3, 1, figsize=(12.2, 11.2), constrained_layout=True)

    # Panel 1: Step & +0.20 Nm Load Disturbance (v1 PI vs v2 PI + Back-EMF FF)
    ax1 = axes[0]
    ax1.step([r["time_s"] for r in s_v2], [r["cmd_target_rpm"] for r in s_v2], where="post", linestyle="--", color="#333333", linewidth=1.2, alpha=0.65, label="Target (+1000 RPM)")
    ax1.plot([r["time_s"] for r in s_v1], [r["true_speed_rpm"] for r in s_v1], linestyle="--", linewidth=1.7, color="#7f7f7f", label=f"v1 Firmware (PI only): Rise {m1[0]:.0f} ms | Droop {m1[2]:.1f} RPM | Rec {m1[3]:.0f} ms")
    ax1.plot([r["time_s"] for r in s_v2], [r["true_speed_rpm"] for r in s_v2], linewidth=2.0, color="#d62728", label=f"v2 Firmware (PI + Back-EMF FF): Rise {m2[0]:.0f} ms | OS {m2[1]:.1f}% | Droop {m2[2]:.1f} RPM | Rec {m2[3]:.0f} ms")
    ax1.axvline(0.5, color="#666666", linestyle=":", linewidth=0.9)
    ax1.axvline(3.0, color="#666666", linestyle=":", linewidth=0.9)
    ax1.text(3.06, 1065, "+0.20 Nm Step Load", fontsize=8.5, color="#444444")
    ax1.set_title("1. Control Bandwidth & Disturbance Rejection Upgrade (Live STM32 on can0)", fontsize=11.3, fontweight="bold")
    ax1.set_ylabel("Motor Speed [RPM]")
    ax1.set_xlabel("Elapsed Time [s]")
    ax1.set_xlim(0.2, 5.5)
    ax1.set_ylim(-50, 1150)
    ax1.grid(True, linestyle="--", alpha=0.4)
    ax1.legend(loc="lower right", fontsize=8.6, framealpha=0.93)

    # Panel 2: Trapezoidal Ramp Tracking Accuracy (2500 RPM/s)
    ax2 = axes[1]
    ax2.plot([r["time_s"] for r in r_v2], [r["cmd_target_rpm"] for r in r_v2], linestyle="--", linewidth=1.5, color="#1f77b4", label="Trapezoidal Target (2500 RPM/s)")
    ax2.plot([r["time_s"] for r in r_v1], [r["speed_rpm"] for r in r_v1], linestyle="--", linewidth=1.6, color="#7f7f7f", label=f"v1 Firmware (No FF): Max Ramp Lag = {lag1:.1f} RPM")
    ax2.plot([r["time_s"] for r in r_v2], [r["speed_rpm"] for r in r_v2], linewidth=2.0, color="#d62728", label=f"v2 Firmware (With Back-EMF FF): Max Ramp Lag = {lag2:.1f} RPM")
    ax2.set_title("2. Industrial Motion Profile Tracking Accuracy (Ramp + Load + Loaded Reversal + Controlled Stop)", fontsize=11.3, fontweight="bold")
    ax2.set_ylabel("Motor Speed [RPM]")
    ax2.set_xlabel("Elapsed Time [s]")
    ax2.set_xlim(0.8, 10.0)
    ax2.set_ylim(-600, 1140)
    ax2.grid(True, linestyle="--", alpha=0.4)
    ax2.legend(loc="lower left", fontsize=8.6, framealpha=0.93)

    # Panel 3: ISO 26262 Safety Regression (v1 Auto-Restart Hazard vs v2 100 ms FTTI + Fault Latch + Explicit Clear)
    ax3 = axes[2]
    ax3.axvspan(2.5, 4.0, color="#ffcccc", alpha=0.45, label="v2 Sensor Blackout (2.5-4.0 s)")
    ax3.axvspan(4.0, 4.8, color="#fff0b3", alpha=0.50, label="v2 Bus Restored -> Fault Latch Hold (4.0-4.8 s)")
    ax3.axvline(4.8, color="#2ca02c", linestyle="--", linewidth=1.1, label="Host STOP Clear (4.8 s) -> Safe Restart (5.2 s)")
    ax3.axvline(5.2, color="#1f77b4", linestyle="--", linewidth=1.1)
    ax3.plot([r["time_s"] for r in m_v1], [r["voltage_v"] for r in m_v1], linestyle="--", linewidth=1.6, color="#7f7f7f", label="v1 Voltage [V]: 200 ms FTTI, UNSAFE +24 V Auto-Restart @ 4.5 s")
    ax3.plot([r["time_s"] for r in m_v2], [r["voltage_v"] for r in m_v2], linewidth=2.1, color="#2ca02c", label="v2 Voltage [V]: 100 ms FTTI + Latched 0 V Until Explicit STOP Clear")
    ax3.set_title("3. ISO 26262 Safety Regression: Auto-Restart Hazard Fixed via Fault Latch", fontsize=11.3, fontweight="bold")
    ax3.set_ylabel("STM32 Output Voltage [V]")
    ax3.set_xlabel("Elapsed Time [s]")
    ax3.set_xlim(2.0, 6.0)
    ax3.set_ylim(-2.0, 27.0)
    ax3.grid(True, linestyle="--", alpha=0.4)
    ax3.legend(loc="upper left", fontsize=8.2, framealpha=0.93)

    fig.suptitle(
        "V-Model Closed-Loop HIL Regression: STM32F446RE Firmware v1 -> v2 (Real CAN 500 kbps)",
        fontsize=13.0,
        fontweight="bold",
        y=1.015,
    )

    out_png = root / "hil_vmodel_regression.png"
    out_svg = root / "hil_vmodel_regression.svg"
    fig.savefig(out_png, dpi=200, bbox_inches="tight")
    fig.savefig(out_svg, bbox_inches="tight")
    plt.close(fig)
    print(f"[PLOT] Saved V-Model regression figure -> {out_png} & {out_svg}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
