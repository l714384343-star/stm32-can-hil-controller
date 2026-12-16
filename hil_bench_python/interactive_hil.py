#!/usr/bin/env python3
"""Interactive real-time 100 Hz CAN HIL bench console for live STM32 experimentation on can0."""

from __future__ import annotations

import argparse
import collections
import dataclasses
import pathlib
import random
import re
import readline  # noqa: F401 - enables arrow-key editing & command history in input()
import select
import struct
import sys
import threading
import time

import can
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from motor_plant import DCMotorParams, DCMotorPlant, MotorRealismConfig

CAN_ID_ECU_CMD = 0x100
CAN_ID_PLANT_FB = 0x200
CAN_ID_HOST_SP = 0x300

CMD_MODE_STOP = 0
CMD_MODE_RUN_PID = 1

ECU_STATE_NAMES = {
    0: "STOP",
    1: "ACTIVE",
    2: "FAULT_LATCHED",
}


def clamp_int16(value: float) -> int:
    return max(-32768, min(32767, int(round(value))))


@dataclasses.dataclass
class LiveControls:
    target_rpm: float = 0.0
    cmd_mode: int = CMD_MODE_STOP
    ramp_rpm_s: float = 0.0         # 0 = hard step; >0 = trapezoidal slew limit
    load_torque_nm: float = 0.0
    fb_delay_ms: float = 0.0
    fb_drop_rate: float = 0.0
    mute_tx: bool = False
    realism_enabled: bool = False
    inertia_kg_m2: float = 0.001
    pending_temp_c: float | None = None


@dataclasses.dataclass
class TelemetrySample:
    t_s: float
    target_rpm: float
    ramped_rpm: float
    true_speed_rpm: float
    meas_speed_rpm: float
    voltage_v: float
    current_a: float
    load_nm: float
    temp_c: float
    r_eff_ohm: float
    ecu_status: int
    rx_total: int
    tx_dropped: int


class LiveHilBench:
    """Background 100 Hz phase-locked CAN HIL engine controlled interactively from a CLI REPL."""

    def __init__(self, interface: str = "can0", history_seconds: float = 60.0) -> None:
        self.interface = interface
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None
        self._error: Exception | None = None

        self.ctrl = LiveControls()
        self._history: collections.deque[TelemetrySample] = collections.deque(
            maxlen=int(history_seconds * 100)
        )
        self._latest: TelemetrySample | None = None

    def start(self) -> None:
        self._thread = threading.Thread(target=self._run_loop, name="hil_can_loop", daemon=True)
        self._thread.start()
        # Wait up to 1.0 s for first STM32 0x100 frame
        deadline = time.perf_counter() + 1.0
        while time.perf_counter() < deadline:
            if self._error is not None:
                raise self._error
            if self._latest is not None:
                return
            time.sleep(0.02)
        if self._error is not None:
            raise self._error
        raise TimeoutError(
            f"No 0x100 frames received from STM32 on '{self.interface}' within 1.0 s. "
            "Check 'ip link show can0' and STM32 power/wiring."
        )

    def stop(self) -> None:
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)

    def latest(self) -> TelemetrySample | None:
        with self._lock:
            return self._latest

    def snapshot_history(self, last_seconds: float) -> list[TelemetrySample]:
        with self._lock:
            if not self._history:
                return []
            t_end = self._history[-1].t_s
            return [s for s in self._history if s.t_s >= (t_end - last_seconds)]

    def update_controls(self, **kwargs: object) -> LiveControls:
        with self._lock:
            for k, v in kwargs.items():
                setattr(self.ctrl, k, v)
            return dataclasses.replace(self.ctrl)

    def get_controls(self) -> LiveControls:
        with self._lock:
            return dataclasses.replace(self.ctrl)

    def _run_loop(self) -> None:
        try:
            bus = can.interface.Bus(
                channel=self.interface,
                interface="socketcan",
                can_filters=[{"can_id": CAN_ID_ECU_CMD, "can_mask": 0x7FF, "extended": False}],
            )
        except Exception as exc:
            self._error = exc
            return

        rng = random.Random(42)
        delay_queue: collections.deque[tuple[float, bytes]] = collections.deque()

        params = DCMotorParams()
        realism_off = MotorRealismConfig()
        realism_on = MotorRealismConfig(
            enable_friction=True,
            coulomb_friction_nm=0.018,
            stiction_nm=0.025,
            enable_thermal=True,
            ambient_temp_c=25.0,
            initial_temp_c=25.0,
            enable_sensor_noise=True,
            encoder_cpr=4096,
            speed_noise_std_rpm=1.5,
            current_noise_std_a=0.03,
            rng_seed=42,
        )
        plant = DCMotorPlant(params, realism_off)

        plant_alive = 0
        rx_total = 0
        tx_dropped = 0
        ramped_sp = 0.0
        last_sent_cmd: tuple[int, int] | None = None
        last_realism_flag = False
        last_inertia = params.inertia_kg_m2

        try:
            # Start cleanly in STOP
            bus.send(
                can.Message(
                    arbitration_id=CAN_ID_HOST_SP,
                    data=struct.pack("<hB5x", 0, CMD_MODE_STOP),
                    is_extended_id=False,
                )
            )
            while bus.recv(timeout=0.0) is not None:
                pass

            t_start: float | None = None
            t_prev: float | None = None
            latest_v = 0.0
            latest_ecu_st = 0

            while not self._stop_event.is_set():
                rx_msg = bus.recv(timeout=0.25)
                if rx_msg is None:
                    continue
                now = time.perf_counter()
                if t_start is None:
                    t_start = now
                    t_prev = now
                    dt_s = 0.0
                else:
                    dt_s = max(0.001, min(0.050, now - t_prev))
                    t_prev = now
                elapsed_s = now - t_start

                # Drain 0x100 frames
                cur: can.Message | None = rx_msg
                while cur is not None:
                    if cur.arbitration_id == CAN_ID_ECU_CMD and len(cur.data) == 8:
                        v_mv, _sp, _err, _alive, ecu_st = struct.unpack("<hhhBB", cur.data)
                        latest_v = v_mv / 1000.0
                        latest_ecu_st = ecu_st
                        rx_total += 1
                    cur = bus.recv(timeout=0.0)

                with self._lock:
                    c = dataclasses.replace(self.ctrl)
                    if self.ctrl.pending_temp_c is not None:
                        plant.winding_temp_c = self.ctrl.pending_temp_c
                        self.ctrl.pending_temp_c = None

                # Live parameter switches
                if c.realism_enabled != last_realism_flag:
                    plant.realism = realism_on if c.realism_enabled else realism_off
                    last_realism_flag = c.realism_enabled
                if abs(c.inertia_kg_m2 - last_inertia) > 1e-9:
                    plant.params = dataclasses.replace(plant.params, inertia_kg_m2=c.inertia_kg_m2)
                    last_inertia = c.inertia_kg_m2

                # Optional trapezoidal ramp on target speed
                if c.cmd_mode == CMD_MODE_STOP:
                    ramped_sp = 0.0
                elif c.ramp_rpm_s > 0.0 and dt_s > 0.0:
                    max_delta = c.ramp_rpm_s * dt_s
                    diff = c.target_rpm - ramped_sp
                    if abs(diff) <= max_delta:
                        ramped_sp = c.target_rpm
                    else:
                        ramped_sp += max_delta if diff > 0.0 else -max_delta
                else:
                    ramped_sp = c.target_rpm

                # Step physics
                if dt_s > 0.0:
                    plant.step(
                        voltage_v=latest_v,
                        load_torque_nm=c.load_torque_nm,
                        dt_s=dt_s,
                        bridge_enabled=(latest_ecu_st == 1),
                    )

                meas_spd, meas_curr = plant.sample_sensors(dt_s if dt_s > 0.0 else 0.01)

                p_status = 0x01
                if c.realism_enabled:
                    p_status |= 0x02
                if c.fb_delay_ms > 0.0 or c.fb_drop_rate > 0.0 or c.mute_tx:
                    p_status |= 0x04
                if plant.overcurrent_active:
                    p_status |= 0x08

                fb_payload = struct.pack(
                    "<hhhBB",
                    clamp_int16(meas_spd * 10.0),
                    clamp_int16(meas_curr * 1000.0),
                    clamp_int16(c.load_torque_nm * 1000.0),
                    plant_alive & 0xFF,
                    p_status,
                )

                # Fault injection routing for 0x200
                if c.mute_tx:
                    tx_dropped += 1
                    delay_queue.clear()
                elif c.fb_drop_rate > 0.0 and rng.random() < c.fb_drop_rate:
                    tx_dropped += 1
                else:
                    if c.fb_delay_ms > 0.0:
                        delay_queue.append((elapsed_s + c.fb_delay_ms * 1e-3, fb_payload))
                    else:
                        delay_queue.clear()
                        bus.send(
                            can.Message(
                                arbitration_id=CAN_ID_PLANT_FB,
                                data=fb_payload,
                                is_extended_id=False,
                            )
                        )

                while delay_queue and delay_queue[0][0] <= (elapsed_s + 1e-4):
                    _, due_payload = delay_queue.popleft()
                    if not c.mute_tx:
                        bus.send(
                            can.Message(
                                arbitration_id=CAN_ID_PLANT_FB,
                                data=due_payload,
                                is_extended_id=False,
                            )
                        )

                # Event-triggered 0x300
                cmd_key = (clamp_int16(ramped_sp * 10.0), c.cmd_mode)
                if cmd_key != last_sent_cmd:
                    bus.send(
                        can.Message(
                            arbitration_id=CAN_ID_HOST_SP,
                            data=struct.pack("<hB5x", cmd_key[0], cmd_key[1] & 0xFF),
                            is_extended_id=False,
                        )
                    )
                    last_sent_cmd = cmd_key

                sample = TelemetrySample(
                    t_s=elapsed_s,
                    target_rpm=c.target_rpm,
                    ramped_rpm=ramped_sp,
                    true_speed_rpm=plant.speed_rpm,
                    meas_speed_rpm=meas_spd,
                    voltage_v=latest_v,
                    current_a=plant.current_a,
                    load_nm=c.load_torque_nm,
                    temp_c=plant.winding_temp_c,
                    r_eff_ohm=plant.effective_resistance_ohm,
                    ecu_status=latest_ecu_st,
                    rx_total=rx_total,
                    tx_dropped=tx_dropped,
                )
                with self._lock:
                    self._latest = sample
                    self._history.append(sample)

                plant_alive = (plant_alive + 1) & 0xFF
        except Exception as exc:
            self._error = exc
        finally:
            try:
                bus.send(
                    can.Message(
                        arbitration_id=CAN_ID_HOST_SP,
                        data=struct.pack("<hB5x", 0, CMD_MODE_STOP),
                        is_extended_id=False,
                    )
                )
            except Exception:
                pass
            bus.shutdown()


def format_sample_line(s: TelemetrySample, c: LiveControls) -> str:
    st_name = ECU_STATE_NAMES.get(s.ecu_status, f"UNK({s.ecu_status})")
    faults = []
    if c.fb_delay_ms > 0:
        faults.append(f"dly={c.fb_delay_ms:.0f}ms")
    if c.fb_drop_rate > 0:
        faults.append(f"drop={c.fb_drop_rate*100:.0f}%")
    if c.mute_tx:
        faults.append("MUTED")
    if c.realism_enabled:
        faults.append("REALISM")
    fault_str = ",".join(faults) if faults else "clean"
    return (
        f"t={s.t_s:6.2f}s | SP={s.ramped_rpm:6.1f} | Spd={s.true_speed_rpm:7.1f} RPM | "
        f"V={s.voltage_v:6.2f}V | I={s.current_a:6.2f}A | Load={s.load_nm:4.2f}Nm | "
        f"T={s.temp_c:4.1f}C({s.r_eff_ohm:.2f}Ω) | ECU={st_name:13s} | [{fault_str}]"
    )


def observe_transient(bench: LiveHilBench, duration_s: float = 1.0, interval_s: float = 0.15) -> None:
    """Stream brief live telemetry after a command so the user immediately sees the response."""
    end_t = time.perf_counter() + duration_s
    while time.perf_counter() < end_t:
        s = bench.latest()
        if s is not None:
            print("  " + format_sample_line(s, bench.get_controls()))
        time.sleep(interval_s)


def save_live_plot(bench: LiveHilBench, last_seconds: float, out_path: pathlib.Path) -> None:
    samples = bench.snapshot_history(last_seconds)
    if len(samples) < 5:
        print("[PLOT] Not enough samples captured yet.")
        return

    t0 = samples[0].t_s
    t = [s.t_s - t0 for s in samples]
    fig, axes = plt.subplots(3, 1, figsize=(10.5, 8.5), sharex=True, constrained_layout=True)

    axes[0].plot(t, [s.ramped_rpm for s in samples], "--", color="#1f77b4", linewidth=1.6, label="Target Speed [RPM]")
    axes[0].plot(t, [s.true_speed_rpm for s in samples], color="#d62728", linewidth=1.8, label="Motor Speed [RPM]")
    axes[0].set_title(f"Interactive CAN HIL Live Capture (Last {t[-1]:.1f} s)", fontsize=11.5, fontweight="bold")
    axes[0].set_ylabel("Speed [RPM]")
    axes[0].grid(True, linestyle="--", alpha=0.45)
    axes[0].legend(loc="best", fontsize=8.8)

    axes[1].plot(t, [s.voltage_v for s in samples], color="#2ca02c", linewidth=1.6, label="STM32 Voltage [V]")
    axes[1].set_ylabel("Voltage [V]")
    axes[1].grid(True, linestyle="--", alpha=0.45)
    axes[1].legend(loc="best", fontsize=8.8)

    axes[2].plot(t, [s.current_a for s in samples], color="#ff7f0e", linewidth=1.6, label="Armature Current [A]")
    axes[2].set_ylabel("Current [A]", color="#d95f02")
    axes[2].set_xlabel("Window Time [s]")
    axes[2].grid(True, linestyle="--", alpha=0.45)
    ax2_r = axes[2].twinx()
    ax2_r.step(t, [s.load_nm for s in samples], where="post", linestyle="-.", color="#9467bd", linewidth=1.5, label="Load Torque [Nm]")
    ax2_r.set_ylabel("Load [Nm]", color="#9467bd")
    h1, l1 = axes[2].get_legend_handles_labels()
    h2, l2 = ax2_r.get_legend_handles_labels()
    axes[2].legend(h1 + h2, l1 + l2, loc="best", fontsize=8.8)

    fig.savefig(out_path, dpi=180, bbox_inches="tight")
    plt.close(fig)
    print(f"[PLOT] Saved live capture ({len(samples)} ticks) -> {out_path}")


HELP_TEXT = """
=== Interactive CAN HIL Bench Commands ===
  run                 Enable STM32 closed-loop PID (0x300 RUN_PID)
  stop                Stop motor (0 RPM, STOP) & clear ISO 26262 FAULT_LATCHED
  sp <rpm>            Set target speed in RPM (e.g., 'sp 1000', 'sp -500')
  ramp <rpm/s>        Set ramp slew rate (e.g., 'ramp 2500'; 'ramp 0' = hard step)
  load <Nm>           Apply external load torque (e.g., 'load 0.20', 'load 0')
  delay <ms>          Inject CAN 0x200 delay (try 'delay 30', 'delay 40', 'delay 0')
  drop <0..1>         Inject random packet loss (e.g., 'drop 0.3', 'drop 0')
  mute on|off         Cut/restore 0x200 sensor frames (tests 100 ms FAULT_LATCHED!)
  realism on|off      Toggle Stribeck friction + thermal R(T) + 4096-CPR encoder noise
  temp <degC>         Set winding temperature (enable realism to see R(T) drift!)
  inertia <kg*m^2>    Change rotor inertia live (default 0.001; try 'inertia 0.003')
  st                  Print instant telemetry snapshot
  watch               Live 5 Hz monitor (press Enter to stop watching)
  plot [sec]          Save 3-panel plot of last [sec] seconds (default 15 s)
  reset               Clear all faults/load and send STOP
  help | quit         Show this help or safely shut down
"""


def main() -> int:
    parser = argparse.ArgumentParser(description="Interactive live 100 Hz CAN HIL bench console.")
    parser.add_argument("--interface", default="can0", help="SocketCAN interface (default: can0)")
    args = parser.parse_args()

    out_dir = pathlib.Path(__file__).resolve().parent
    bench = LiveHilBench(interface=args.interface)
    print(f"[HIL] Connecting phase-locked 100 Hz motor plant on '{args.interface}'...")
    try:
        bench.start()
    except Exception as exc:
        print(f"[ERROR] {exc}", file=sys.stderr)
        return 1

    print("[HIL] Connected to live STM32 ECU! Type 'help' for commands.")
    print("  Try: sp 1000 -> run -> load 0.2 -> delay 35 -> delay 0 -> mute on -> mute off -> stop")

    try:
        while True:
            try:
                raw = input("\nhil> ").strip()
            except EOFError:
                break
            except KeyboardInterrupt:
                print()
                break

            # Strip any accidental ANSI/control sequences or non-breaking spaces
            cleaned = re.sub(r"\x1b\[[0-9;]*[A-Za-z]", "", raw).replace("\u00a0", " ").strip()
            if not cleaned:
                continue
            parts = cleaned.split()
            cmd = parts[0].lower()

            try:
                if cmd in ("quit", "exit", "q"):
                    break
                elif cmd == "help":
                    print(HELP_TEXT)
                elif cmd == "st":
                    s = bench.latest()
                    if s:
                        print("  " + format_sample_line(s, bench.get_controls()))
                elif cmd == "run":
                    bench.update_controls(cmd_mode=CMD_MODE_RUN_PID)
                    observe_transient(bench, duration_s=0.9, interval_s=0.15)
                elif cmd == "stop":
                    bench.update_controls(cmd_mode=CMD_MODE_STOP, target_rpm=0.0)
                    observe_transient(bench, duration_s=0.6, interval_s=0.15)
                elif cmd == "sp" and len(parts) >= 2:
                    val = float(parts[1])
                    if len(parts) >= 3 and parts[2].lower() == "run":
                        bench.update_controls(target_rpm=val, cmd_mode=CMD_MODE_RUN_PID)
                    else:
                        bench.update_controls(target_rpm=val)
                    observe_transient(bench, duration_s=0.9, interval_s=0.15)
                elif cmd == "ramp" and len(parts) >= 2:
                    val = max(0.0, float(parts[1]))
                    bench.update_controls(ramp_rpm_s=val)
                    print(f"[OK] Setpoint ramp = {val:.0f} RPM/s ({'hard step' if val == 0 else 'trapezoidal'})")
                elif cmd == "load" and len(parts) >= 2:
                    val = float(parts[1])
                    bench.update_controls(load_torque_nm=val)
                    observe_transient(bench, duration_s=0.9, interval_s=0.15)
                elif cmd == "delay" and len(parts) >= 2:
                    val = max(0.0, float(parts[1]))
                    bench.update_controls(fb_delay_ms=val)
                    observe_transient(bench, duration_s=1.2, interval_s=0.15)
                elif cmd == "drop" and len(parts) >= 2:
                    val = max(0.0, min(1.0, float(parts[1])))
                    bench.update_controls(fb_drop_rate=val)
                    observe_transient(bench, duration_s=0.9, interval_s=0.15)
                elif cmd == "mute" and len(parts) >= 2:
                    flag = parts[1].lower() in ("on", "1", "true")
                    bench.update_controls(mute_tx=flag)
                    observe_transient(bench, duration_s=0.6, interval_s=0.12)
                elif cmd == "realism" and len(parts) >= 2:
                    flag = parts[1].lower() in ("on", "1", "true")
                    bench.update_controls(realism_enabled=flag)
                    observe_transient(bench, duration_s=0.6, interval_s=0.15)
                elif cmd == "temp" and len(parts) >= 2:
                    val = float(parts[1])
                    bench.update_controls(realism_enabled=True, pending_temp_c=val)
                    observe_transient(bench, duration_s=0.5, interval_s=0.15)
                elif cmd == "inertia" and len(parts) >= 2:
                    val = float(parts[1])
                    if val <= 0.0:
                        raise ValueError("Inertia must be > 0")
                    bench.update_controls(inertia_kg_m2=val)
                    print(f"[OK] Rotor inertia J = {val:.5f} kg*m^2")
                elif cmd == "watch":
                    print("[WATCH] Live 5 Hz monitor (press Enter to return to prompt)...")
                    while True:
                        s = bench.latest()
                        if s:
                            print("  " + format_sample_line(s, bench.get_controls()))
                        if select.select([sys.stdin], [], [], 0.2)[0]:
                            sys.stdin.readline()
                            break
                elif cmd == "plot":
                    sec = float(parts[1]) if len(parts) >= 2 else 15.0
                    save_live_plot(bench, sec, out_dir / "live_capture.png")
                elif cmd == "reset":
                    bench.update_controls(
                        target_rpm=0.0,
                        cmd_mode=CMD_MODE_STOP,
                        ramp_rpm_s=0.0,
                        load_torque_nm=0.0,
                        fb_delay_ms=0.0,
                        fb_drop_rate=0.0,
                        mute_tx=False,
                        realism_enabled=False,
                        inertia_kg_m2=0.001,
                        pending_temp_c=25.0,
                    )
                    observe_transient(bench, duration_s=0.4, interval_s=0.2)
                    print("[OK] Reset to clean baseline (STOP).")
                else:
                    print(f"Unknown command {cmd!r} or missing argument. Type 'help'.")
            except ValueError as exc:
                print(f"[ERR] {exc}")
    finally:
        print("[HIL] Sending safe STOP and shutting down CAN interface...")
        bench.stop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
