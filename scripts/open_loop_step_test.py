#!/usr/bin/env python3
"""Drive an open-loop torque step over SocketCAN (vcan0/can0) against hil_plant and verify E2E feedback."""

from __future__ import annotations

import argparse
import pathlib
import subprocess
import sys
import time

import can
import cantools

from validate_dbc import crc8_e2e_frame


def parse_args() -> argparse.Namespace:
    repo_root = pathlib.Path(__file__).resolve().parent.parent
    parser = argparse.ArgumentParser(
        description="Run an open-loop torque step test over SocketCAN with E2E verification."
    )
    parser.add_argument("--interface", default="vcan0", help="SocketCAN interface (default: vcan0)")
    parser.add_argument(
        "--dbc",
        default=str(repo_root / "dbc" / "hil_actuator.dbc"),
        help="Path to hil_actuator.dbc",
    )
    parser.add_argument(
        "--plant-bin",
        default=str(repo_root / "hil_plant_linux" / "build" / "hil_plant"),
        help="Path to hil_plant executable (used with --spawn-plant)",
    )
    parser.add_argument(
        "--spawn-plant",
        action="store_true",
        help="Automatically spawn and manage hil_plant during the test",
    )
    parser.add_argument(
        "--log-csv",
        default=str(repo_root / "logs" / "open_loop_step.csv"),
        help="CSV telemetry output path passed to hil_plant",
    )
    parser.add_argument("--step-torque-nm", type=float, default=1.0, help="Step torque tau_0 [Nm]")
    parser.add_argument("--pre-step-s", type=float, default=0.25, help="Zero-torque baseline [s]")
    parser.add_argument("--step-duration-s", type=float, default=2.50, help="Active step duration [s]")
    parser.add_argument("--period-ms", type=float, default=10.0, help="CAN command TX period [ms]")
    parser.add_argument("--inertia", type=float, default=0.005, help="Plant inertia J [kg*m^2]")
    parser.add_argument("--damping", type=float, default=0.02, help="Plant damping b [N*m*s/rad]")
    parser.add_argument("--max-torque", type=float, default=5.0, help="Plant tau_max [Nm]")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    db = cantools.database.load_file(args.dbc, strict=True)
    msg_cmd = db.get_message_by_frame_id(0x100)
    msg_fb = db.get_message_by_frame_id(0x101)

    total_duration_s = args.pre_step_s + args.step_duration_s
    log_path = pathlib.Path(args.log_csv)
    log_path.parent.mkdir(parents=True, exist_ok=True)

    plant_proc: subprocess.Popen[str] | None = None
    if args.spawn_plant:
        plant_cmd = [
            args.plant_bin,
            "--interface",
            args.interface,
            "--tx-period-ms",
            f"{args.period_ms:.3f}",
            "--inertia",
            f"{args.inertia}",
            "--damping",
            f"{args.damping}",
            "--max-torque",
            f"{args.max_torque}",
            "--duration-s",
            f"{total_duration_s + 0.35:.3f}",
            "--log-csv",
            str(log_path),
        ]
        print(f"[RUNNER] Spawning plant: {' '.join(plant_cmd)}")
        plant_proc = subprocess.Popen(plant_cmd)
        time.sleep(0.15)
        if plant_proc.poll() is not None:
            print(f"[ERROR] hil_plant exited prematurely with code {plant_proc.returncode}", file=sys.stderr)
            return 1

    bus = can.interface.Bus(
        channel=args.interface,
        interface="socketcan",
        can_filters=[{"can_id": 0x101, "can_mask": 0x7FF, "extended": False}],
    )

    tx_counter = 0
    tx_count = 0
    rx_fb_count = 0
    rx_crc_errors = 0
    rx_rc_errors = 0
    last_rx_rc: int | None = None
    last_decoded_speed = 0.0

    period_s = args.period_ms * 1e-3
    t_start = time.monotonic()
    next_tick = t_start

    try:
        while True:
            now = time.monotonic()
            elapsed = now - t_start
            if elapsed >= total_duration_s:
                break

            cmd_torque = args.step_torque_nm if elapsed >= args.pre_step_s else 0.0
            raw = bytearray(
                msg_cmd.encode(
                    {
                        "Target_Torque_Nm": cmd_torque,
                        "ECU_State": 1,  # ACTIVE
                        "Fault_Code": 0,
                        "Rolling_Counter": tx_counter,
                        "CRC8": 0,
                    },
                    strict=True,
                )
            )
            raw[7] = crc8_e2e_frame(0x100, bytes(raw[:7]))
            tx_counter = (tx_counter + 1) & 0x0F

            frame = can.Message(
                arbitration_id=0x100,
                data=bytes(raw),
                is_extended_id=False,
            )
            bus.send(frame)
            tx_count += 1

            # Drain incoming 0x101 feedback frames until next transmit deadline
            next_tick += period_s
            while True:
                remaining = next_tick - time.monotonic()
                rx_msg = bus.recv(timeout=max(0.0, remaining))
                if rx_msg is None:
                    break
                if rx_msg.arbitration_id != 0x101 or len(rx_msg.data) != 8:
                    continue
                rx_bytes = bytes(rx_msg.data)
                expected_crc = crc8_e2e_frame(0x101, rx_bytes[:7])
                if expected_crc != rx_bytes[7]:
                    rx_crc_errors += 1
                    continue
                decoded = msg_fb.decode(rx_bytes, decode_choices=False)
                rc = int(decoded["Rolling_Counter"])
                if last_rx_rc is not None:
                    delta = (rc - last_rx_rc) & 0x0F
                    if delta != 1:
                        rx_rc_errors += 1
                last_rx_rc = rc
                last_decoded_speed = float(decoded["Motor_Speed_RadS"])
                rx_fb_count += 1
    finally:
        bus.shutdown()
        if plant_proc is not None:
            plant_proc.wait(timeout=5.0)
            if plant_proc.returncode != 0:
                print(f"[ERROR] hil_plant returned non-zero exit code: {plant_proc.returncode}", file=sys.stderr)
                return 1

    print(
        f"[RUNNER] Completed on {args.interface} | "
        f"TX 0x100={tx_count} | RX 0x101={rx_fb_count} "
        f"(CRC err={rx_crc_errors}, RC err={rx_rc_errors}) | "
        f"Final wire speed={last_decoded_speed:.2f} rad/s"
    )

    if rx_fb_count == 0:
        print("[FAIL] No 0x101 PLANT_SENSOR_FB frames received!", file=sys.stderr)
        return 1
    if rx_crc_errors > 0 or rx_rc_errors > 0:
        print("[FAIL] Wire-level E2E integrity errors detected!", file=sys.stderr)
        return 1

    print("[PASS] Open-loop CAN step test wire-level E2E check PASSED.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
