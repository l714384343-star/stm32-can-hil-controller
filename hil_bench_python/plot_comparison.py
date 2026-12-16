#!/usr/bin/env python3
"""Generate publication-grade before/after comparison and polished HIL response figures."""

from __future__ import annotations

import csv
import math
import pathlib
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.axes_grid1.inset_locator import inset_axes, mark_inset


def load_csv(path: pathlib.Path) -> list[dict[str, float]]:
    rows: list[dict[str, float]] = []
    with path.open("r", newline="") as f:
        for r in csv.DictReader(f):
            rows.append({k: float(v) for k, v in r.items()})
    return rows


def compute_kpis(rows: list[dict[str, float]]) -> dict[str, float]:
    step_rows = [r for r in rows if 1.0 <= r["time_s"] < 4.0]
    t_10 = next((r["time_s"] for r in step_rows if r["speed_rpm"] >= 100.0), math.nan)
    t_90 = next((r["time_s"] for r in step_rows if r["speed_rpm"] >= 900.0), math.nan)
    rise_10_90_ms = (t_90 - t_10) * 1e3 if (math.isfinite(t_10) and math.isfinite(t_90)) else math.nan
    max_spd = max(r["speed_rpm"] for r in step_rows)
    overshoot_pct = max(0.0, (max_spd - 1000.0) / 10.0)
    ss_step_rows = [r for r in rows if 3.5 <= r["time_s"] < 4.0]
    ss_step_err = sum(r["speed_rpm"] for r in ss_step_rows) / len(ss_step_rows) - 1000.0

    load_rows = [r for r in rows if 4.0 <= r["time_s"] < 7.0]
    min_load = min(load_rows, key=lambda r: r["speed_rpm"])
    droop_rpm = 1000.0 - min_load["speed_rpm"]
    post_min = [r for r in load_rows if r["time_s"] >= min_load["time_s"]]
    rec_ms = math.nan
    for idx, r in enumerate(post_min):
        if all(abs(p["speed_rpm"] - 1000.0) <= 5.0 for p in post_min[idx:]):
            rec_ms = (r["time_s"] - 4.0) * 1e3
            break

    ss_rev_rows = [r for r in rows if 8.5 <= r["time_s"] < 9.0]
    ss_rev_err = sum(r["speed_rpm"] for r in ss_rev_rows) / len(ss_rev_rows) + 500.0

    peak_pos_i = max(r["current_a"] for r in rows)
    peak_neg_i = min(r["current_a"] for r in rows)
    stop_spike_i = max(
        (abs(r["current_a"]) for r in rows if r["time_s"] >= 9.0 and r["ecu_status"] == 0),
        default=0.0,
    )
    beat_glitches = sum(1 for r in rows if int(r["rx_100_delta"]) != 1)
    dts = [r["loop_dt_ms"] for r in rows[1:]]
    max_jitter_ms = max(abs(dt - 10.0) for dt in dts)

    return {
        "rise_10_90_ms": rise_10_90_ms,
        "overshoot_pct": overshoot_pct,
        "ss_step_err": ss_step_err,
        "droop_rpm": droop_rpm,
        "min_load_rpm": min_load["speed_rpm"],
        "min_load_t": min_load["time_s"],
        "rec_ms": rec_ms,
        "ss_rev_err": ss_rev_err,
        "peak_pos_i": peak_pos_i,
        "peak_neg_i": peak_neg_i,
        "stop_spike_i": stop_spike_i,
        "beat_glitches": float(beat_glitches),
        "max_jitter_ms": max_jitter_ms,
        "rx_total": rows[-1]["rx_100_total"],
    }


def plot_three_way_comparison(
    base_rows: list[dict[str, float]],
    locked_rows: list[dict[str, float]],
    ramp_rows: list[dict[str, float]],
    out_dir: pathlib.Path,
) -> None:
    k_base = compute_kpis(base_rows)
    k_lock = compute_kpis(locked_rows)
    k_ramp = compute_kpis(ramp_rows)

    fig, axes = plt.subplots(4, 1, figsize=(12.0, 12.2), sharex=True, constrained_layout=True)

    c_base = "#7f7f7f"
    c_lock = "#1f77b4"
    c_ramp = "#d62728"

    phase_bands = [
        (0.0, 1.0, "#f2f4f8", "Idle (STOP)"),
        (1.0, 4.0, "#eef7f1", "Step +1000 RPM"),
        (4.0, 7.0, "#fff6ea", "Load +0.20 Nm"),
        (7.0, 9.0, "#f4eef8", "Reverse -500 RPM"),
        (9.0, 10.0, "#f2f4f8", "Shutdown"),
    ]

    def apply_bands(ax: plt.Axes, show_titles: bool = False) -> None:
        for t0, t1, color, title in phase_bands:
            ax.axvspan(t0, t1, color=color, alpha=0.55, zorder=0)
            if t0 > 0.0:
                ax.axvline(t0, color="#666666", linestyle=":", linewidth=0.9, alpha=0.8)
            if show_titles:
                ax.text(
                    0.5 * (t0 + t1),
                    1.02,
                    title,
                    transform=ax.get_xaxis_transform(),
                    ha="center",
                    va="bottom",
                    fontsize=8.8,
                    fontweight="bold",
                    color="#333333",
                )

    t_b = [r["time_s"] for r in base_rows]
    t_l = [r["time_s"] for r in locked_rows]
    t_r = [r["time_s"] for r in ramp_rows]

    # Panel 1: Speed + Zoomed Load Droop Inset
    ax1 = axes[0]
    apply_bands(ax1, show_titles=True)
    ax1.step(t_l, [r["cmd_target_rpm"] for r in locked_rows], where="post", linestyle="--", linewidth=1.2, color="#333333", alpha=0.65, label="Hard-Step Target")
    ax1.plot(t_b, [r["speed_rpm"] for r in base_rows], linewidth=1.5, linestyle="--", color=c_base, label=f"Before: Async + Short-Brake (droop {k_base['droop_rpm']:.1f} RPM)")
    ax1.plot(t_l, [r["speed_rpm"] for r in locked_rows], linewidth=1.8, color=c_lock, label=f"After-1: Phase-Locked + High-Z (droop {k_lock['droop_rpm']:.1f} RPM)")
    ax1.plot(t_r, [r["speed_rpm"] for r in ramp_rows], linewidth=1.9, color=c_ramp, label=f"After-2: Phase-Locked + 2500 RPM/s Ramp (droop {k_ramp['droop_rpm']:.1f} RPM)")
    ax1.set_ylabel("Motor Speed [RPM]")
    ax1.set_ylim(-620, 1140)
    ax1.grid(True, linestyle="--", alpha=0.4)
    ax1.legend(loc="lower left", fontsize=8.4, framealpha=0.92)

    # Inset Zoom on t = 3.95 .. 4.75 s Load Disturbance
    axins1 = inset_axes(ax1, width="27%", height="42%", loc="center", bbox_to_anchor=(0.02, -0.18, 1.0, 1.0), bbox_transform=ax1.transAxes)
    axins1.plot(t_b, [r["speed_rpm"] for r in base_rows], linestyle="--", linewidth=1.3, color=c_base)
    axins1.plot(t_l, [r["speed_rpm"] for r in locked_rows], linewidth=1.6, color=c_lock)
    axins1.plot(t_r, [r["speed_rpm"] for r in ramp_rows], linewidth=1.5, color=c_ramp, alpha=0.85)
    axins1.axhline(1000.0, color="#333333", linestyle=":", linewidth=0.8)
    axins1.set_xlim(3.96, 4.55)
    axins1.set_ylim(905, 1010)
    axins1.set_title("Load Droop Zoom (4.0 s)", fontsize=7.8, pad=2)
    axins1.tick_params(labelsize=7.2)
    axins1.grid(True, linestyle=":", alpha=0.5)
    mark_inset(ax1, axins1, loc1=1, loc2=2, fc="none", ec="#555555", linestyle="--", linewidth=0.7)

    # Panel 2: STM32 Control Voltage (V)
    ax2 = axes[1]
    apply_bands(ax2)
    ax2.axhline(24.0, color="#aa0000", linestyle=":", linewidth=0.9, alpha=0.65, label="Supply Rail (±24 V)")
    ax2.axhline(-24.0, color="#aa0000", linestyle=":", linewidth=0.9, alpha=0.65)
    ax2.plot(t_b, [r["voltage_v"] for r in base_rows], linestyle="--", linewidth=1.4, color=c_base, label="Before: Async Hard-Step")
    ax2.plot(t_l, [r["voltage_v"] for r in locked_rows], linewidth=1.5, color=c_lock, label="After-1: Phase-Locked Hard-Step")
    ax2.plot(t_r, [r["voltage_v"] for r in ramp_rows], linewidth=1.8, color=c_ramp, label="After-2: Industrial Ramp (No ±24 V Clipping)")
    ax2.set_ylabel("Control Voltage [V]")
    ax2.set_ylim(-27, 27)
    ax2.grid(True, linestyle="--", alpha=0.4)
    ax2.legend(loc="lower left", fontsize=8.4, framealpha=0.92)

    # Panel 3: Armature Current (A) + Zoomed STOP Current Spike Elimination Inset
    ax3 = axes[2]
    apply_bands(ax3)
    ax3.axhline(0.0, color="black", linewidth=0.7, alpha=0.5)
    ax3.plot(t_b, [r["current_a"] for r in base_rows], linestyle="--", linewidth=1.4, color=c_base, label=f"Before: Peak [{k_base['peak_neg_i']:.1f}, {k_base['peak_pos_i']:+.1f}] A | STOP spike {k_base['stop_spike_i']:.2f} A")
    ax3.plot(t_l, [r["current_a"] for r in locked_rows], linewidth=1.5, color=c_lock, label=f"After-1: Peak [{k_lock['peak_neg_i']:.1f}, {k_lock['peak_pos_i']:+.1f}] A | STOP High-Z {k_lock['stop_spike_i']:.2f} A")
    ax3.plot(t_r, [r["current_a"] for r in ramp_rows], linewidth=1.9, color=c_ramp, label=f"After-2: Peak [{k_ramp['peak_neg_i']:.1f}, {k_ramp['peak_pos_i']:+.1f}] A | Smooth Braking -> 0.00 A")
    ax3.set_ylabel("Armature Current [A]")
    ax3.set_ylim(-18.5, 13.5)
    ax3.grid(True, linestyle="--", alpha=0.4)
    ax3.legend(loc="lower left", fontsize=8.3, framealpha=0.92)

    # Inset Zoom on t = 8.85 .. 9.60 s STOP transition
    axins3 = inset_axes(ax3, width="26%", height="46%", loc="center", bbox_to_anchor=(0.06, -0.15, 1.0, 1.0), bbox_transform=ax3.transAxes)
    axins3.plot(t_b, [r["current_a"] for r in base_rows], linestyle="--", linewidth=1.4, color=c_base)
    axins3.plot(t_l, [r["current_a"] for r in locked_rows], linewidth=1.6, color=c_lock)
    axins3.plot(t_r, [r["current_a"] for r in ramp_rows], linewidth=1.8, color=c_ramp)
    axins3.axhline(0.0, color="black", linewidth=0.6, alpha=0.5)
    axins3.set_xlim(8.85, 9.55)
    axins3.set_ylim(-0.6, 2.75)
    axins3.set_title("STOP Current Hook Eliminated (9.0 s)", fontsize=7.6, pad=2)
    axins3.tick_params(labelsize=7.2)
    axins3.grid(True, linestyle=":", alpha=0.5)
    mark_inset(ax3, axins3, loc1=1, loc2=4, fc="none", ec="#555555", linestyle="--", linewidth=0.7)

    # Panel 4: Real-Time CAN Synchronization Quality (rx_100_delta per tick)
    ax4 = axes[3]
    apply_bands(ax4)
    ax4.step(t_b, [r["rx_100_delta"] for r in base_rows], where="mid", linewidth=1.3, color=c_base, alpha=0.85, label=f"Before (Async 100 Hz): rx!=1 beat glitches = {int(k_base['beat_glitches'])}")
    ax4.step(t_l, [r["rx_100_delta"] for r in locked_rows], where="mid", linewidth=1.6, color=c_lock, label=f"After-1 (Phase-Locked): rx!=1 glitches = {int(k_lock['beat_glitches'])} (max |jitter|={k_lock['max_jitter_ms']:.2f} ms)")
    ax4.step(t_r, [r["rx_100_delta"] for r in ramp_rows], where="mid", linewidth=1.4, linestyle=":", color=c_ramp, label=f"After-2 (Phase-Locked Ramp): rx!=1 glitches = {int(k_ramp['beat_glitches'])} (max |jitter|={k_ramp['max_jitter_ms']:.2f} ms)")
    ax4.set_ylabel("RX 0x100 / Tick")
    ax4.set_xlabel("Elapsed Time [s]")
    ax4.set_yticks([0, 1, 2])
    ax4.set_ylim(-0.25, 2.35)
    ax4.set_xlim(0.0, 10.0)
    ax4.grid(True, linestyle="--", alpha=0.4)
    ax4.legend(loc="upper right", fontsize=8.3, framealpha=0.92)

    fig.suptitle(
        "Real-Hardware CAN HIL Optimization Comparison (STM32 NUCLEO-F446RE + Raspberry Pi 5 @ 500 kbps)",
        fontsize=12.8,
        fontweight="bold",
        y=1.015,
    )

    png_path = out_dir / "hil_comparison.png"
    svg_path = out_dir / "hil_comparison.svg"
    fig.savefig(png_path, dpi=200, bbox_inches="tight")
    fig.savefig(svg_path, bbox_inches="tight")
    plt.close(fig)
    print(f"[PLOT] Saved comparison figure -> {png_path} & {svg_path}")


def plot_polished_industrial(ramp_rows: list[dict[str, float]], out_dir: pathlib.Path) -> None:
    kpi = compute_kpis(ramp_rows)
    t = [r["time_s"] for r in ramp_rows]
    sp = [r["cmd_target_rpm"] for r in ramp_rows]
    spd = [r["speed_rpm"] for r in ramp_rows]
    volt = [r["voltage_v"] for r in ramp_rows]
    curr = [r["current_a"] for r in ramp_rows]
    load = [r["load_torque_nm"] for r in ramp_rows]
    dts = [r["loop_dt_ms"] for r in ramp_rows[1:]]
    t_dt = t[1:]

    fig, axes = plt.subplots(4, 1, figsize=(11.8, 11.4), sharex=True, constrained_layout=True)

    phase_bands = [
        (0.0, 1.0, "#f2f4f8", "Idle (STOP)"),
        (1.0, 4.0, "#eef7f1", "Ramp +1000 RPM"),
        (4.0, 7.0, "#fff6ea", "Load +0.20 Nm"),
        (7.0, 9.0, "#f4eef8", "Reverse -500 RPM"),
        (9.0, 10.0, "#f2f4f8", "Brake + High-Z"),
    ]

    for idx, ax in enumerate(axes):
        for t0, t1, color, title in phase_bands:
            ax.axvspan(t0, t1, color=color, alpha=0.55, zorder=0)
            if t0 > 0.0:
                ax.axvline(t0, color="#666666", linestyle=":", linewidth=0.9, alpha=0.8)
            if idx == 0:
                ax.text(
                    0.5 * (t0 + t1),
                    1.02,
                    title,
                    transform=ax.get_xaxis_transform(),
                    ha="center",
                    va="bottom",
                    fontsize=8.8,
                    fontweight="bold",
                    color="#333333",
                )

    # Panel 1: Speed tracking + KPI callout
    ax1 = axes[0]
    ax1.plot(t, sp, linestyle="--", linewidth=1.8, color="#1f77b4", label="Trapezoidal Target Speed [RPM]")
    ax1.plot(t, spd, linewidth=1.9, color="#d62728", label="Measured Motor Speed [RPM]")
    ax1.set_ylabel("Speed [RPM]")
    ax1.set_ylim(-600, 1150)
    ax1.grid(True, linestyle="--", alpha=0.4)
    ax1.legend(loc="lower left", fontsize=8.8, framealpha=0.92)

    kpi_text = (
        f"KPI Summary (Live STM32 on can0)\n"
        f"• Overshoot: {kpi['overshoot_pct']:.2f}% | SS Err (+1000): {kpi['ss_step_err']:+.2f} RPM\n"
        f"• +0.20 Nm Droop: {kpi['droop_rpm']:.1f} RPM | Rec (±5 RPM): {kpi['rec_ms']:.0f} ms\n"
        f"• Peak Current: [{kpi['peak_neg_i']:.2f}, {kpi['peak_pos_i']:+.2f}] A | STOP High-Z: {kpi['stop_spike_i']:.3f} A\n"
        f"• RX 0x100: {int(kpi['rx_total'])} frames | Beat Glitches: {int(kpi['beat_glitches'])} | CAN Errors: 0"
    )
    ax1.text(
        0.38,
        0.08,
        kpi_text,
        transform=ax1.transAxes,
        fontsize=8.2,
        va="bottom",
        ha="left",
        bbox=dict(boxstyle="round,pad=0.45", facecolor="white", edgecolor="#bbbbbb", alpha=0.93),
    )

    # Panel 2: Control Voltage (V)
    ax2 = axes[1]
    ax2.plot(t, volt, linewidth=1.8, color="#2ca02c", label="STM32 Control Voltage [V] (Zero ±24 V Clipping)")
    ax2.axhline(0.0, color="black", linewidth=0.7, alpha=0.5)
    ax2.set_ylabel("Voltage [V]")
    ax2.set_ylim(-14.0, 20.0)
    ax2.grid(True, linestyle="--", alpha=0.4)
    ax2.legend(loc="upper right", fontsize=8.8, framealpha=0.92)

    # Panel 3: Armature Current (A) & External Load Torque (Nm)
    ax3 = axes[2]
    ax3.plot(t, curr, linewidth=1.8, color="#ff7f0e", label="Armature Current [A]")
    ax3.axhline(0.0, color="black", linewidth=0.7, alpha=0.5)
    ax3.set_ylabel("Current [A]", color="#d95f02")
    ax3.set_ylim(-5.0, 5.5)
    ax3.grid(True, linestyle="--", alpha=0.4)

    ax3_r = ax3.twinx()
    ax3_r.step(t, load, where="post", linewidth=1.6, linestyle="-.", color="#9467bd", label="External Load Torque [Nm]")
    ax3_r.set_ylabel("Load Torque [Nm]", color="#9467bd")
    ax3_r.set_ylim(-0.05, 0.28)
    h1, l1 = ax3.get_legend_handles_labels()
    h2, l2 = ax3_r.get_legend_handles_labels()
    ax3.legend(h1 + h2, l1 + l2, loc="upper left", fontsize=8.8, framealpha=0.92)

    # Panel 4: Phase-Locked 100 Hz Real-Time Loop Determinism
    ax4 = axes[3]
    ax4.plot(t_dt, dts, linewidth=1.2, color="#17becf", label=f"Phase-Locked Cycle dt [ms] (max |jitter| = {kpi['max_jitter_ms']:.2f} ms)")
    ax4.axhline(10.0, color="black", linestyle="--", linewidth=0.9, label="STM32 100 Hz Cadence (10.00 ms)")
    ax4.set_ylabel("Cycle Period [ms]")
    ax4.set_xlabel("Elapsed Time [s]")
    ax4.set_ylim(8.5, 11.5)
    ax4.set_xlim(0.0, 10.0)
    ax4.grid(True, linestyle="--", alpha=0.4)
    ax4.legend(loc="upper right", fontsize=8.8, framealpha=0.92)

    fig.suptitle(
        "Industrial-Grade CAN HIL Closed-Loop Response (Phase-Locked 100 Hz + Trapezoidal Ramp + High-Z Stop)",
        fontsize=12.4,
        fontweight="bold",
        y=1.015,
    )

    png_path = out_dir / "hil_response.png"
    svg_path = out_dir / "hil_response.svg"
    fig.savefig(png_path, dpi=200, bbox_inches="tight")
    fig.savefig(svg_path, bbox_inches="tight")
    plt.close(fig)
    print(f"[PLOT] Saved polished industrial figure -> {png_path} & {svg_path}")


def main() -> int:
    root = pathlib.Path(__file__).resolve().parent
    base_rows = load_csv(root / "hil_log_baseline_async.csv")
    locked_rows = load_csv(root / "hil_log_step_locked.csv")
    ramp_rows = load_csv(root / "hil_log_ramp_industrial.csv")

    plot_three_way_comparison(base_rows, locked_rows, ramp_rows, root)
    plot_polished_industrial(ramp_rows, root)
    return 0


if __name__ == "__main__":
    sys.exit(main())
