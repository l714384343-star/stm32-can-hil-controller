#!/usr/bin/env python3
"""Automated 6-scenario real-hardware CAN HIL fault-injection & robustness test suite on can0."""

from __future__ import annotations

import collections
import csv
import math
import pathlib
import random
import struct
import sys
import time
from dataclasses import dataclass

import can

from motor_plant import DCMotorParams, DCMotorPlant, MotorRealismConfig

CAN_INTERFACE = "can0"
CAN_ID_ECU_CMD = 0x100
CAN_ID_PLANT_FB = 0x200
CAN_ID_HOST_SP = 0x300

NOMINAL_PERIOD_S = 0.01
SCENARIO_DURATION_S = 6.0

CMD_MODE_STOP = 0
CMD_MODE_RUN_PID = 1


@dataclass(frozen=True)
class FaultProfile:
    name: str
    title: str
    realism: MotorRealismConfig = MotorRealismConfig()
    fb_delay_ms: float = 0.0          # Artificial CAN 0x200 feedback delay [ms]
    fb_drop_rate: float = 0.0         # Random 0x200 feedback drop probability [0, 1]
    mute_start_s: float = -1.0        # Bus silence window start [s] (<0 disables)
    mute_end_s: float = -1.0          # Bus silence window end [s]
    rng_seed: int = 42


def clamp_int16(value: float) -> int:
    return max(-32768, min(32767, int(round(value))))


def send_host_command(bus: can.BusABC, target_rpm: float, cmd_mode: int) -> None:
    payload = struct.pack("<hB5x", clamp_int16(target_rpm * 10.0), cmd_mode & 0xFF)
    bus.send(can.Message(arbitration_id=CAN_ID_HOST_SP, data=payload, is_extended_id=False))


def pack_plant_fb(
    speed_rpm: float,
    current_a: float,
    load_torque_nm: float,
    alive_counter: int,
    plant_status: int,
) -> bytes:
    return struct.pack(
        "<hhhBB",
        clamp_int16(speed_rpm * 10.0),
        clamp_int16(current_a * 1000.0),
        clamp_int16(load_torque_nm * 1000.0),
        alive_counter & 0xFF,
        plant_status & 0xFF,
    )


def scenario_reference(t_s: float, is_silence_test: bool = False) -> tuple[float, int, float]:
    """Unified 6 s test profile; bus-silence test additionally verifies Fault Latch & explicit clear."""
    if is_silence_test:
        if t_s < 0.5:
            return 0.0, CMD_MODE_STOP, 0.0
        if t_s < 4.8:
            # 0x200 muted during [2.5, 4.0); during [4.0, 4.8) 0x200 resumes -> ECU MUST STAY LATCHED!
            load = 0.20 if (3.0 <= t_s < 4.8) else 0.0
            return 1000.0, CMD_MODE_RUN_PID, load
        if t_s < 5.2:
            # Host explicitly sends STOP to acknowledge & clear latched fault
            return 0.0, CMD_MODE_STOP, 0.0
        # Host re-enables controlled restart to +500 RPM after explicit clear
        return 500.0, CMD_MODE_RUN_PID, 0.0

    if t_s < 0.5:
        return 0.0, CMD_MODE_STOP, 0.0
    if t_s < 3.0:
        return 1000.0, CMD_MODE_RUN_PID, 0.0
    if t_s < 5.5:
        return 1000.0, CMD_MODE_RUN_PID, 0.20
    return 0.0, CMD_MODE_STOP, 0.0


def run_single_scenario(
    profile: FaultProfile,
    out_csv: pathlib.Path,
    interface: str = CAN_INTERFACE,
) -> dict[str, float | str]:
    plant = DCMotorPlant(DCMotorParams(), profile.realism)
    rng = random.Random(profile.rng_seed)
    bus = can.interface.Bus(
        channel=interface,
        interface="socketcan",
        can_filters=[{"can_id": CAN_ID_ECU_CMD, "can_mask": 0x7FF, "extended": False}],
    )

    delay_queue: collections.deque[tuple[float, bytes]] = collections.deque()
    total_ticks = int(round(SCENARIO_DURATION_S / NOMINAL_PERIOD_S))

    rows: list[dict[str, float]] = []
    plant_alive = 0
    rx_100_total = 0
    tx_200_sent = 0
    tx_200_dropped = 0
    last_sent_cmd: tuple[int, int] | None = None

    latest_v = 0.0
    latest_sp = 0.0
    latest_err = 0.0
    latest_ecu_alive = 0
    latest_ecu_status = 0

    try:
        # Reset ECU cleanly into STOP with zero feedback before scenario start
        send_host_command(bus, 0.0, CMD_MODE_STOP)
        bus.send(
            can.Message(
                arbitration_id=CAN_ID_PLANT_FB,
                data=pack_plant_fb(0.0, 0.0, 0.0, 0, 1),
                is_extended_id=False,
            )
        )
        time.sleep(0.08)
        while bus.recv(timeout=0.0) is not None:
            pass

        t_start: float | None = None
        t_prev: float | None = None

        for tick in range(total_ticks + 1):
            rx_msg = bus.recv(timeout=0.25)
            now = time.perf_counter()
            if rx_msg is None:
                raise TimeoutError(f"[{profile.name}] Timed out waiting for 0x100 at tick {tick}")

            if t_start is None:
                t_start = now
                t_prev = now
                dt_s = 0.0
                dt_ms = NOMINAL_PERIOD_S * 1e3
            else:
                dt_s = max(0.001, min(0.050, now - t_prev))
                dt_ms = (now - t_prev) * 1e3
                t_prev = now

            elapsed_s = now - t_start
            rx_delta = 0
            cur = rx_msg
            while cur is not None:
                if cur.arbitration_id == CAN_ID_ECU_CMD and len(cur.data) == 8:
                    v_mv, sp_x10, err_x10, ecu_alive, ecu_st = struct.unpack("<hhhBB", cur.data)
                    latest_v = v_mv / 1000.0
                    latest_sp = sp_x10 / 10.0
                    latest_err = err_x10 / 10.0
                    latest_ecu_alive = ecu_alive
                    latest_ecu_status = ecu_st
                    rx_delta += 1
                    rx_100_total += 1
                cur = bus.recv(timeout=0.0)

            nom_t = tick * NOMINAL_PERIOD_S
            target_rpm, cmd_mode, load_nm = scenario_reference(
                nom_t, is_silence_test=(profile.mute_start_s >= 0.0)
            )

            if tick > 0:
                plant.step(
                    voltage_v=latest_v,
                    load_torque_nm=load_nm,
                    dt_s=dt_s,
                    bridge_enabled=(latest_ecu_status == 1),
                )

            meas_speed_rpm, meas_current_a = plant.sample_sensors(
                dt_s=dt_s if dt_s > 0.0 else NOMINAL_PERIOD_S
            )

            # Build plant_status bitmask (bit0=RUNNING kept 1 for STM32 compatibility)
            muted_now = profile.mute_start_s >= 0.0 and (
                profile.mute_start_s <= nom_t < profile.mute_end_s
            )
            fault_active = (
                profile.fb_delay_ms > 0.0 or profile.fb_drop_rate > 0.0 or muted_now
            )
            p_status = 0x01
            if (
                profile.realism.enable_friction
                or profile.realism.enable_thermal
                or profile.realism.enable_sensor_noise
            ):
                p_status |= 0x02
            if fault_active:
                p_status |= 0x04
            if plant.overcurrent_active:
                p_status |= 0x08

            fb_payload = pack_plant_fb(
                speed_rpm=meas_speed_rpm,
                current_a=meas_current_a,
                load_torque_nm=load_nm,
                alive_counter=plant_alive,
                plant_status=p_status,
            )

            # Route 0x200 feedback through mute / random drop / FIFO delay queue
            if muted_now:
                tx_200_dropped += 1
            elif profile.fb_drop_rate > 0.0 and rng.random() < profile.fb_drop_rate:
                tx_200_dropped += 1
            else:
                if profile.fb_delay_ms > 0.0:
                    delay_queue.append((elapsed_s + profile.fb_delay_ms * 1e-3, fb_payload))
                else:
                    bus.send(
                        can.Message(
                            arbitration_id=CAN_ID_PLANT_FB,
                            data=fb_payload,
                            is_extended_id=False,
                        )
                    )
                    tx_200_sent += 1

            # Flush any due delayed frames (unless muted right now)
            while delay_queue and delay_queue[0][0] <= (elapsed_s + 1e-4):
                _, due_payload = delay_queue.popleft()
                if not muted_now:
                    bus.send(
                        can.Message(
                            arbitration_id=CAN_ID_PLANT_FB,
                            data=due_payload,
                            is_extended_id=False,
                        )
                    )
                    tx_200_sent += 1

            # Event-triggered 0x300 setpoint command
            cmd_key = (clamp_int16(target_rpm * 10.0), cmd_mode)
            if cmd_key != last_sent_cmd:
                send_host_command(bus, target_rpm, cmd_mode)
                last_sent_cmd = cmd_key

            rows.append(
                {
                    "time_s": elapsed_s,
                    "cmd_target_rpm": target_rpm,
                    "cmd_mode": float(cmd_mode),
                    "true_speed_rpm": plant.speed_rpm,
                    "meas_speed_rpm": meas_speed_rpm,
                    "voltage_v": latest_v,
                    "true_current_a": plant.current_a,
                    "meas_current_a": meas_current_a,
                    "load_torque_nm": load_nm,
                    "winding_temp_c": plant.winding_temp_c,
                    "r_eff_ohm": plant.effective_resistance_ohm,
                    "ecu_active_target_rpm": latest_sp,
                    "ecu_error_rpm": latest_err,
                    "ecu_status": float(latest_ecu_status),
                    "plant_status": float(p_status),
                    "muted_now": 1.0 if muted_now else 0.0,
                    "rx_100_delta": float(rx_delta),
                    "loop_dt_ms": dt_ms,
                }
            )
            plant_alive = (plant_alive + 1) & 0xFF
    finally:
        try:
            send_host_command(bus, 0.0, CMD_MODE_STOP)
            bus.send(
                can.Message(
                    arbitration_id=CAN_ID_PLANT_FB,
                    data=pack_plant_fb(0.0, 0.0, 0.0, plant_alive, 1),
                    is_extended_id=False,
                )
            )
        except Exception:
            pass
        bus.shutdown()

    out_csv.parent.mkdir(parents=True, exist_ok=True)
    fieldnames = list(rows[0].keys())
    with out_csv.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        for r in rows:
            writer.writerow({k: f"{v:.4f}" for k, v in r.items()})

    return summarize_scenario(profile, rows, tx_200_sent, tx_200_dropped, rx_100_total)


def summarize_scenario(
    profile: FaultProfile,
    rows: list[dict[str, float]],
    tx_sent: int,
    tx_dropped: int,
    rx_total: int,
) -> dict[str, float | str]:
    step_rows = [r for r in rows if 0.5 <= r["time_s"] < 3.0]
    t_10 = next((r["time_s"] for r in step_rows if r["true_speed_rpm"] >= 100.0), math.nan)
    t_90 = next((r["time_s"] for r in step_rows if r["true_speed_rpm"] >= 900.0), math.nan)
    rise_ms = (t_90 - t_10) * 1e3 if (math.isfinite(t_10) and math.isfinite(t_90)) else math.nan
    peak_rpm = max(r["true_speed_rpm"] for r in step_rows)
    overshoot_pct = max(0.0, (peak_rpm - 1000.0) / 10.0)

    # Settling time to +-2% (+-20 RPM) after t=0.5 s
    settle_2pct_ms = math.nan
    for idx, r in enumerate(step_rows):
        if all(abs(p["true_speed_rpm"] - 1000.0) <= 20.0 for p in step_rows[idx:]):
            settle_2pct_ms = (r["time_s"] - 0.5) * 1e3
            break

    ss_rows = [r for r in rows if 2.5 <= r["time_s"] < 2.98]
    ss_err = sum(r["true_speed_rpm"] for r in ss_rows) / len(ss_rows) - 1000.0

    load_rows = [r for r in rows if 3.0 <= r["time_s"] < 5.5]
    min_load_rpm = min(r["true_speed_rpm"] for r in load_rows)
    max_load_rpm = max(r["true_speed_rpm"] for r in load_rows)
    droop_rpm = 1000.0 - min_load_rpm

    # Bus silence safety check: (1) FTTI <= 150 ms shutdown, (2) Fault Latch on bus recovery [4.0, 4.75)
    failsafe_verdict = "N/A"
    ftti_ms = math.nan
    if profile.mute_start_s >= 0.0:
        mute_rows = [
            r for r in rows if profile.mute_start_s <= r["time_s"] < profile.mute_end_s
        ]
        safe_row = next(
            (r for r in mute_rows if abs(r["voltage_v"]) < 0.05 and int(r["ecu_status"]) == 2),
            None,
        )
        latch_window = [r for r in rows if (profile.mute_end_s + 0.05) <= r["time_s"] < 4.75]
        latch_held = bool(latch_window) and all(
            abs(r["voltage_v"]) < 0.05 and int(r["ecu_status"]) == 2 for r in latch_window
        )
        clear_window = [r for r in rows if 4.85 <= r["time_s"] < 5.18]
        cleared_ok = bool(clear_window) and any(int(r["ecu_status"]) == 0 for r in clear_window)
        restart_window = [r for r in rows if 5.50 <= r["time_s"] <= 6.0]
        restarted_ok = bool(restart_window) and any(
            int(r["ecu_status"]) == 1 and r["true_speed_rpm"] > 200.0 for r in restart_window
        )

        if safe_row is None:
            failsafe_verdict = "FAIL (No Timeout Shutdown)"
        else:
            ftti_ms = (safe_row["time_s"] - profile.mute_start_s) * 1e3
            if ftti_ms > 150.0:
                failsafe_verdict = f"SLOW ({ftti_ms:.0f} ms)"
            elif not latch_held:
                failsafe_verdict = f"FAIL (No Latch @ {ftti_ms:.0f} ms)"
            elif not (cleared_ok and restarted_ok):
                failsafe_verdict = f"PARTIAL (Latch OK, Clear={cleared_ok})"
            else:
                failsafe_verdict = f"PASS (FTTI={ftti_ms:.0f} ms + Latched)"

    summary: dict[str, float | str] = {
        "name": profile.name,
        "title": profile.title,
        "rise_ms": rise_ms,
        "peak_rpm": peak_rpm,
        "overshoot_pct": overshoot_pct,
        "settle_2pct_ms": settle_2pct_ms,
        "ss_err_rpm": ss_err,
        "droop_rpm": droop_rpm,
        "max_load_rpm": max_load_rpm,
        "temp_end_c": rows[-1]["winding_temp_c"],
        "r_end_ohm": rows[-1]["r_eff_ohm"],
        "tx_sent": float(tx_sent),
        "tx_dropped": float(tx_dropped),
        "rx_total": float(rx_total),
        "beat_glitches": float(sum(1 for r in rows if int(r["rx_100_delta"]) != 1)),
        "failsafe_verdict": failsafe_verdict,
        "ftti_ms": ftti_ms,
    }
    print(
        f"[{profile.name:22s}] Rise={rise_ms:5.1f} ms | OS={overshoot_pct:5.2f}% | "
        f"Settle(2%)={settle_2pct_ms:5.0f} ms | Droop={droop_rpm:6.1f} RPM | "
        f"T_end={rows[-1]['winding_temp_c']:5.1f} C (R={rows[-1]['r_eff_ohm']:.2f} Ohm) | "
        f"RX={rx_total} TX={tx_sent} Drop={tx_dropped} | Safe={failsafe_verdict}"
    )
    return summary


def build_profiles() -> list[FaultProfile]:
    realistic_hot = MotorRealismConfig(
        enable_friction=True,
        coulomb_friction_nm=0.018,
        stiction_nm=0.025,
        enable_thermal=True,
        ambient_temp_c=25.0,
        initial_temp_c=95.0,  # Hot soak (+27.5% copper resistance drift)
        enable_sensor_noise=True,
        encoder_cpr=4096,
        speed_noise_std_rpm=1.5,
        current_noise_std_a=0.03,
        rng_seed=42,
    )
    return [
        FaultProfile(name="01_baseline_ideal", title="Baseline (Ideal Linear, 0 ms)"),
        FaultProfile(
            name="02_nonlinear_hot_noisy",
            title="Realism (Stribeck + 95C Hot + 4096-CPR Noise)",
            realism=realistic_hot,
        ),
        FaultProfile(
            name="03_fault_delay_40ms",
            title="Fault: CAN Feedback Delay 40 ms",
            fb_delay_ms=40.0,
        ),
        FaultProfile(
            name="04_fault_delay_80ms",
            title="Fault: CAN Feedback Delay 80 ms",
            fb_delay_ms=80.0,
        ),
        FaultProfile(
            name="05_fault_drop_30pct",
            title="Fault: 30% Random Packet Loss",
            fb_drop_rate=0.30,
            rng_seed=42,
        ),
        FaultProfile(
            name="06_fault_bus_silence",
            title="Safety: Sensor Blackout (2.5-4.0 s) + Latch + Clear",
            mute_start_s=2.5,
            mute_end_s=4.0,
        ),
    ]


def main() -> int:
    root = pathlib.Path(__file__).resolve().parent
    log_dir = root / "logs_suite"
    profiles = build_profiles()

    summaries: list[dict[str, float | str]] = []
    print("=== Running 6-Scenario Live STM32 CAN HIL Fault Injection Suite (can0) ===")
    for idx, prof in enumerate(profiles):
        summary = run_single_scenario(prof, log_dir / f"{prof.name}.csv")
        summaries.append(summary)
        if idx + 1 < len(profiles):
            time.sleep(0.4)

    # Save summary table CSV for plotter & markdown report
    summary_csv = log_dir / "suite_summary.csv"
    with summary_csv.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(summaries[0].keys()))
        writer.writeheader()
        writer.writerows(summaries)
    print(f"\n[SUITE] Saved automated verification summary -> {summary_csv}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
