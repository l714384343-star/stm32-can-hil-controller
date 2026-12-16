#!/usr/bin/env python3
"""Phase-locked 100 Hz CAN HIL runner for STM32 ECU on can0 (supports hard-step and industrial ramp)."""

from __future__ import annotations

import argparse
import csv
import math
import pathlib
import struct
import sys
import time
from dataclasses import dataclass

import can

from motor_plant import DCMotorParams, DCMotorPlant

CAN_INTERFACE = "can0"
CAN_ID_ECU_CMD = 0x100
CAN_ID_PLANT_FB = 0x200
CAN_ID_HOST_SP = 0x300

NOMINAL_PERIOD_S = 0.01  # 100 Hz (locked to STM32 0x100 cadence)
TEST_DURATION_S = 10.0

CMD_MODE_STOP = 0
CMD_MODE_RUN_PID = 1
PLANT_STATUS_OK = 1


@dataclass
class LogRow:
    time_s: float
    cmd_target_rpm: float
    cmd_mode: int
    ecu_active_target_rpm: float
    ecu_error_rpm: float
    speed_rpm: float
    voltage_v: float
    current_a: float
    load_torque_nm: float
    plant_alive: int
    ecu_alive: int
    ecu_status: int
    rx_100_delta: int
    rx_100_total: int
    loop_dt_ms: float


def clamp_int16(value: float) -> int:
    rounded = int(round(value))
    return max(-32768, min(32767, rounded))


def scenario_step_locked(t_s: float) -> tuple[float, int, float]:
    """Hard-step 10 s benchmark identical in timing to baseline (0 -> +1000 -> +0.20 Nm -> -500 -> STOP)."""
    if t_s < 1.0:
        return 0.0, CMD_MODE_STOP, 0.0
    if t_s < 4.0:
        return 1000.0, CMD_MODE_RUN_PID, 0.0
    if t_s < 7.0:
        return 1000.0, CMD_MODE_RUN_PID, 0.20
    if t_s < 9.0:
        return -500.0, CMD_MODE_RUN_PID, 0.20
    return 0.0, CMD_MODE_STOP, 0.0


def scenario_ramp_industrial(t_s: float, max_slew_rpm_s: float = 2500.0) -> tuple[float, int, float]:
    """Industrial trapezoidal velocity profile with controlled ramp-to-zero before High-Z STOP."""
    if t_s < 1.0:
        return 0.0, CMD_MODE_STOP, 0.0
    if t_s < 4.0:
        sp = min(1000.0, max_slew_rpm_s * (t_s - 1.0))
        return sp, CMD_MODE_RUN_PID, 0.0
    if t_s < 7.0:
        return 1000.0, CMD_MODE_RUN_PID, 0.20
    if t_s < 9.0:
        sp = max(-500.0, 1000.0 - max_slew_rpm_s * (t_s - 7.0))
        return sp, CMD_MODE_RUN_PID, 0.20
    if t_s < 9.65:
        # Release load at 9.0 s and actively brake along ramp to 0.0 RPM before High-Z bridge cutoff
        sp = min(0.0, -500.0 + max_slew_rpm_s * (t_s - 9.0))
        return sp, CMD_MODE_RUN_PID, 0.0
    return 0.0, CMD_MODE_STOP, 0.0


def send_host_command(bus: can.BusABC, target_rpm: float, cmd_mode: int) -> None:
    payload = struct.pack("<hB5x", clamp_int16(target_rpm * 10.0), cmd_mode & 0xFF)
    msg = can.Message(arbitration_id=CAN_ID_HOST_SP, data=payload, is_extended_id=False)
    bus.send(msg)


def send_plant_feedback(
    bus: can.BusABC,
    speed_rpm: float,
    current_a: float,
    load_torque_nm: float,
    alive_counter: int,
) -> None:
    payload = struct.pack(
        "<hhhBB",
        clamp_int16(speed_rpm * 10.0),
        clamp_int16(current_a * 1000.0),
        clamp_int16(load_torque_nm * 1000.0),
        alive_counter & 0xFF,
        PLANT_STATUS_OK,
    )
    msg = can.Message(arbitration_id=CAN_ID_PLANT_FB, data=payload, is_extended_id=False)
    bus.send(msg)


def run_phase_locked_session(
    mode: str,
    csv_path: pathlib.Path,
    interface: str = CAN_INTERFACE,
    slew_rpm_s: float = 2500.0,
) -> list[LogRow]:
    plant = DCMotorPlant(DCMotorParams())
    bus = can.interface.Bus(
        channel=interface,
        interface="socketcan",
        can_filters=[{"can_id": CAN_ID_ECU_CMD, "can_mask": 0x7FF, "extended": False}],
    )

    rows: list[LogRow] = []
    plant_alive = 0
    rx_100_total = 0

    latest_voltage_v = 0.0
    latest_active_target_rpm = 0.0
    latest_error_rpm = 0.0
    latest_ecu_alive = 0
    latest_ecu_status = 0

    last_sent_cmd: tuple[int, int] | None = None
    total_ticks = int(round(TEST_DURATION_S / NOMINAL_PERIOD_S))

    try:
        # Ensure ECU starts cleanly in STOP with zero plant feedback before t=0
        send_host_command(bus, 0.0, CMD_MODE_STOP)
        send_plant_feedback(bus, 0.0, 0.0, 0.0, 0)
        time.sleep(0.05)

        # Drain any pre-test frames from kernel RX queue
        while bus.recv(timeout=0.0) is not None:
            pass

        t_start: float | None = None
        t_prev: float | None = None

        for tick in range(total_ticks + 1):
            # Phase-lock directly to STM32's 100 Hz 0x100 TX cadence (eliminates async beat glitches)
            rx_msg = bus.recv(timeout=0.25)
            now = time.perf_counter()
            if rx_msg is None:
                raise TimeoutError(f"Timed out waiting for STM32 0x100 frame at tick {tick}")

            if t_start is None:
                t_start = now
                t_prev = now
                dt_s = 0.0
                loop_dt_ms = NOMINAL_PERIOD_S * 1e3
            else:
                dt_s = max(0.001, min(0.050, now - t_prev))
                loop_dt_ms = (now - t_prev) * 1e3
                t_prev = now

            elapsed_s = now - t_start

            # Decode arriving 0x100 frame and drain any back-to-back frame (expected delta == 1)
            rx_100_delta = 0
            cur_msg: can.Message | None = rx_msg
            while cur_msg is not None:
                if cur_msg.arbitration_id == CAN_ID_ECU_CMD and len(cur_msg.data) == 8:
                    v_mv, active_sp_x10, err_x10, ecu_alive, ecu_status = struct.unpack(
                        "<hhhBB", cur_msg.data
                    )
                    latest_voltage_v = v_mv / 1000.0
                    latest_active_target_rpm = active_sp_x10 / 10.0
                    latest_error_rpm = err_x10 / 10.0
                    latest_ecu_alive = ecu_alive
                    latest_ecu_status = ecu_status
                    rx_100_delta += 1
                    rx_100_total += 1
                cur_msg = bus.recv(timeout=0.0)

            nom_time_s = tick * NOMINAL_PERIOD_S
            if mode == "step_locked":
                target_rpm, cmd_mode, load_torque_nm = scenario_step_locked(nom_time_s)
            elif mode == "ramp_industrial":
                target_rpm, cmd_mode, load_torque_nm = scenario_ramp_industrial(
                    nom_time_s, max_slew_rpm_s=slew_rpm_s
                )
            else:
                raise ValueError(f"Unknown mode: {mode}")

            # Integrate 2nd-order DC motor using true High-Z cutoff when ECU is in STOP (ecu_status == 0)
            if tick > 0:
                plant.step(
                    voltage_v=latest_voltage_v,
                    load_torque_nm=load_torque_nm,
                    dt_s=dt_s,
                    bridge_enabled=(latest_ecu_status != 0),
                )

            # Immediately reply with 0x200 (<1 ms turnaround -> minimal 1-tick closed-loop delay)
            send_plant_feedback(
                bus,
                speed_rpm=plant.speed_rpm,
                current_a=plant.current_a,
                load_torque_nm=load_torque_nm,
                alive_counter=plant_alive,
            )

            # Event-triggered 0x300 update on setpoint or mode change
            cmd_key = (clamp_int16(target_rpm * 10.0), cmd_mode)
            if cmd_key != last_sent_cmd:
                send_host_command(bus, target_rpm, cmd_mode)
                last_sent_cmd = cmd_key

            rows.append(
                LogRow(
                    time_s=elapsed_s,
                    cmd_target_rpm=target_rpm,
                    cmd_mode=cmd_mode,
                    ecu_active_target_rpm=latest_active_target_rpm,
                    ecu_error_rpm=latest_error_rpm,
                    speed_rpm=plant.speed_rpm,
                    voltage_v=latest_voltage_v,
                    current_a=plant.current_a,
                    load_torque_nm=load_torque_nm,
                    plant_alive=plant_alive,
                    ecu_alive=latest_ecu_alive,
                    ecu_status=latest_ecu_status,
                    rx_100_delta=rx_100_delta,
                    rx_100_total=rx_100_total,
                    loop_dt_ms=loop_dt_ms,
                )
            )
            plant_alive = (plant_alive + 1) & 0xFF
    finally:
        try:
            send_host_command(bus, 0.0, CMD_MODE_STOP)
            send_plant_feedback(bus, 0.0, 0.0, 0.0, plant_alive)
        except Exception:
            pass
        bus.shutdown()

    csv_path.parent.mkdir(parents=True, exist_ok=True)
    with csv_path.open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(
            [
                "time_s",
                "cmd_target_rpm",
                "cmd_mode",
                "ecu_active_target_rpm",
                "ecu_error_rpm",
                "speed_rpm",
                "voltage_v",
                "current_a",
                "load_torque_nm",
                "plant_alive",
                "ecu_alive",
                "ecu_status",
                "rx_100_delta",
                "rx_100_total",
                "loop_dt_ms",
            ]
        )
        for r in rows:
            writer.writerow(
                [
                    f"{r.time_s:.6f}",
                    f"{r.cmd_target_rpm:.2f}",
                    r.cmd_mode,
                    f"{r.ecu_active_target_rpm:.2f}",
                    f"{r.ecu_error_rpm:.2f}",
                    f"{r.speed_rpm:.3f}",
                    f"{r.voltage_v:.4f}",
                    f"{r.current_a:.4f}",
                    f"{r.load_torque_nm:.4f}",
                    r.plant_alive,
                    r.ecu_alive,
                    r.ecu_status,
                    r.rx_100_delta,
                    r.rx_100_total,
                    f"{r.loop_dt_ms:.3f}",
                ]
            )
    print(f"[HIL:{mode}] Saved telemetry CSV -> {csv_path} ({len(rows)} rows)")
    return rows


def print_summary(label: str, rows: list[LogRow]) -> None:
    step_rows = [r for r in rows if 1.0 <= r.time_s < 4.0]
    t_10 = next((r.time_s for r in step_rows if r.speed_rpm >= 100.0), None)
    t_90 = next((r.time_s for r in step_rows if r.speed_rpm >= 900.0), None)
    rise_10_90 = (t_90 - t_10) * 1e3 if (t_10 is not None and t_90 is not None) else math.nan
    max_spd = max(r.speed_rpm for r in step_rows)
    ss_step = sum(r.speed_rpm for r in rows if 3.5 <= r.time_s < 4.0) / max(
        1, sum(1 for r in rows if 3.5 <= r.time_s < 4.0)
    )

    load_rows = [r for r in rows if 4.0 <= r.time_s < 7.0]
    min_load = min(load_rows, key=lambda r: r.speed_rpm)
    droop = 1000.0 - min_load.speed_rpm
    post_min = [r for r in load_rows if r.time_s >= min_load.time_s]
    rec_ms = math.nan
    for idx, r in enumerate(post_min):
        if all(abs(p.speed_rpm - 1000.0) <= 5.0 for p in post_min[idx:]):
            rec_ms = (r.time_s - 4.0) * 1e3
            break

    ss_rev_rows = [r for r in rows if 8.5 <= r.time_s < 9.0]
    ss_rev = sum(r.speed_rpm for r in ss_rev_rows) / max(1, len(ss_rev_rows))

    peak_pos_i = max(r.current_a for r in rows)
    peak_neg_i = min(r.current_a for r in rows)
    stop_max_i = max((abs(r.current_a) for r in rows if r.time_s >= 9.05 and r.ecu_status == 0), default=0.0)
    beat_glitches = sum(1 for r in rows if r.rx_100_delta != 1)
    fault_ticks = sum(1 for r in rows if r.ecu_status > 1)
    dts = [r.loop_dt_ms for r in rows[1:]]

    print(f"\n=== Summary [{label}] ===")
    print(f"  +1000 RPM Step     : Rise(10-90%)={rise_10_90:.1f} ms | Peak={max_spd:.2f} RPM | SS Err={ss_step - 1000.0:+.2f} RPM")
    print(f"  +0.20 Nm Load @4s  : Droop={droop:.2f} RPM (min {min_load.speed_rpm:.2f} @ {min_load.time_s:.2f}s) | Rec(+-5 RPM)={rec_ms:.1f} ms")
    print(f"  -500 RPM Reversal  : SS(8.5-9s)={ss_rev:.2f} RPM (Err={ss_rev + 500.0:+.2f} RPM)")
    print(f"  Current Envelope   : Peak +I={peak_pos_i:+.2f} A | Peak -I={peak_neg_i:+.2f} A | STOP High-Z |I|={stop_max_i:.3f} A")
    print(f"  Sync & CAN Health  : RX 0x100={rows[-1].rx_100_total} | Beat glitches(rx!=1)={beat_glitches} | Fault ticks={fault_ticks} | Mean dt={sum(dts)/len(dts):.3f} ms")


def parse_args() -> argparse.Namespace:
    root = pathlib.Path(__file__).resolve().parent
    parser = argparse.ArgumentParser(description="Run phase-locked 100 Hz CAN HIL test on can0.")
    parser.add_argument(
        "--mode",
        choices=("step_locked", "ramp_industrial", "both"),
        default="both",
        help="Scenario mode to execute on live CAN bus",
    )
    parser.add_argument("--interface", default=CAN_INTERFACE, help="SocketCAN interface")
    parser.add_argument("--slew-rpm-s", type=float, default=2500.0, help="Ramp slew rate [RPM/s]")
    parser.add_argument("--out-dir", default=str(root), help="Output directory for CSV logs")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    out_dir = pathlib.Path(args.out_dir)

    if args.mode in ("step_locked", "both"):
        rows_step = run_phase_locked_session(
            "step_locked", out_dir / "hil_log_step_locked.csv", interface=args.interface
        )
        print_summary("Phase-Locked Hard Step + High-Z STOP", rows_step)
        if args.mode == "both":
            time.sleep(0.6)

    if args.mode in ("ramp_industrial", "both"):
        rows_ramp = run_phase_locked_session(
            "ramp_industrial",
            out_dir / "hil_log_ramp_industrial.csv",
            interface=args.interface,
            slew_rpm_s=args.slew_rpm_s,
        )
        print_summary(f"Phase-Locked Industrial Ramp ({args.slew_rpm_s:.0f} RPM/s)", rows_ramp)

    return 0


if __name__ == "__main__":
    sys.exit(main())
