# Industrial-Grade CAN HIL Controller

A dual-node **Hardware-in-the-Loop (HIL)** real-time motor control, fault-injection, and ISO 26262 functional-safety verification bench built on **STM32 NUCLEO-F446RE** and **Raspberry Pi 5** over **500 kbps Classical CAN (SocketCAN)**.

Engineered following German automotive / robotics V-Model workflows: **DBC Single Source of Truth -> MIL Control Calibration -> Live Dual-Node CAN HIL -> Fault Injection & Safety Regression**.

---

## System Architecture

```mermaid
flowchart LR
    subgraph ECU["Target ECU: STM32 NUCLEO-F446RE (HSE 180 MHz, bxCAN 500 kbps)"]
        CTRL["100 Hz PI + Back-EMF FF<br/>Conditional Anti-Windup"]
        FSM["ISO 26262 Safety FSM<br/>STOP / ACTIVE / FAULT_LATCHED<br/>100 ms FTTI"]
        CAN1["CAN1 PB9/PB8<br/>SN65HVD230 (120 Ohm)"]
        CTRL <--> FSM
        FSM <--> CAN1
    end

    subgraph BUS["500 kbps CAN 2.0A Bus (60 Ohm Effective Termination)"]
        WIRE["CANH / CANL / Common GND<br/>430,499 frames | 0 bus errors"]
    end

    subgraph RPI["HIL Plant & Test Runner: Raspberry Pi 5 (Debian Trixie ARM64)"]
        SH["DSD TECH SH-C30G<br/>Isolated USB-CAN (can0, 120 Ohm)"]
        PLANT["Phase-Locked 2nd-Order DC Motor<br/>20-Substep RK4 + High-Z Cutoff<br/>Stribeck + Thermal R(T) + 4096-CPR"]
        FI["Fault Injection Engine<br/>40/80 ms Delay | 30% Drop | Blackout"]
        CPP["C++17 Real-Time Plant (hil_plant_linux)<br/>AUTOSAR E2E Profile 1 (CRC-8 SAE-J1850)<br/>CLOCK_MONOTONIC + 38 Unit Tests"]
        SH <--> PLANT
        PLANT <--> FI
    end

    CAN1 <--> WIRE
    WIRE <--> SH
```

---

## Live Hardware V-Model Regression Results (`can0` @ 500 kbps)

Following the V-Model cycle, our automated HIL fault-injection suite first exposed an **ISO 26262 auto-restart surge hazard** (`v1` firmware automatically slammed `+24 V` upon CAN recovery without latching) alongside conservative PI bandwidth. After MIL pre-verification, `v2` firmware was flashed to the STM32F446RE and verified on real `can0`:

| Verification Metric | STM32 v1 (PI Only, 200 ms Unlatched) | STM32 v2 (PI + Back-EMF FF + ISO 26262 Latch) | Delta / Verdict |
| :--- | :---: | :---: | :---: |
| `+1000 RPM` Rise Time (`10% -> 90%`) | `209.8 ms` | **`90.2 ms`** | **2.33x faster** |
| `+1000 RPM` Settling Time (`±2%`) | `550 ms` | **`140 ms`** | **3.93x faster** |
| Step Overshoot | `0.00%` | **`1.96%`** | `< 5%` spec |
| `+0.20 Nm` Load Step Max Droop | `76.6 RPM` | **`44.6 RPM`** | **-41.8% droop** |
| `+0.20 Nm` Recovery Time (`±5 RPM`) | `760 ms` | **`240 ms`** | **3.17x faster** |
| `2500 RPM/s` Ramp Max Tracking Lag | `183.8 RPM` | **`60.2 RPM`** | **3.05x tighter** |
| `-500 RPM` Loaded Reversal SS Error | `+0.65 RPM` | **`-0.03 RPM`** | **20x more accurate** |
| `95°C` Hot Winding (+25% R) + Stribeck + 4096-CPR Noise | Droop `89.5 RPM` | **`OS=2.83%`, Droop `51.4 RPM`** | **PASS** |
| `30%` Random Packet Loss (`192/601` frames dropped) | Settle `540 ms` | **`OS=2.58%`, Settle `230 ms`, Droop `44.6 RPM`** | **PASS** |
| **Sensor Blackout (`2.5–4.0 s` Mute)** | `200 ms`, **UNSAFE `+24 V` auto-restart** | **`100 ms` FTTI + Latched `0 V` -> Explicit `STOP` Clear** | **ISO 26262 PASS** |
| **Physical CAN Bus Integrity (`430,499` frames)** | `ERROR-ACTIVE` | **`0` bus / RX / TX / drop errors** | **100% Zero-Error** |

### 1. V-Model Firmware Regression (`v1 -> v2`)
![V-Model Closed-Loop HIL Regression](docs/hil_vmodel_regression.png)

### 2. Six-Scenario Fault Injection & Physical Robustness Suite (`v2`)
Full machine-generated table in [docs/fault_injection_report.md](docs/fault_injection_report.md).
![Real-Hardware CAN HIL Fault Injection Suite](docs/hil_fault_injection_report.png)

### 3. HIL Plant Architecture Optimization (Async vs. Phase-Locked + High-Z + Industrial Ramp)
See also the standalone 4-panel industrial response figure in [docs/hil_response.png](docs/hil_response.png).
![Real-Hardware CAN HIL Optimization Comparison](docs/hil_comparison.png)

### 4. C++17 RK4 Plant Analytical Open-Loop Validation (`vcan0`, RMSE = 0.031 mrad/s)
![Open-Loop DC Servo Analytical Validation](docs/open_loop_step_validation.png)

---

## Real Hardware Engineering & Root-Cause Debugging Highlights

1. **Physical CAN Layer (`HSI` Clock Drift Root-Cause)**:
   Initial 500 kbps bring-up suffered `bit-stuffing-error` and `crc-sequence` bursts (`REC = 255`, `ERROR-PASSIVE`). Measuring incoming frame deltas (`491.7 ms` vs. nominal `500.0 ms`) proved a **+1.67% system clock offset** from STM32's internal HSI RC oscillator (exceeding ISO 11898's `±0.31%` tolerance at `SJW = 1 TQ`). Switching RCC to **HSE Bypass (8 MHz ST-LINK MCO)** restored exact `500.00 ms ± 0.03 ms` periodicity and **0 errors across 430,000+ frames**.
2. **Async 100 Hz Beat-Frequency Elimination**:
   Independent 100 Hz loops on Pi and STM32 produced **17 `rx=0/2` beat glitches** in 10 s plus 10 ms extra phase lag. Switching the HIL plant to **`0x100` RX phase-locked stepping** eliminated all beat glitches (`17 -> 0`) and immediately reduced load droop (`82.0 -> 76.6 RPM`) before touching ECU firmware.
3. **MOSFET High-Z Bridge Cutoff on `STOP`**:
   Applying `V = 0 V` to a spinning motor modeled short-circuit dynamic braking (`+2.32 A` reverse hook on shutdown). Implementing true open-circuit **High-Z coasting** (`bridge_enabled = (ecu_status == ACTIVE)`) eliminated the shutdown current spike (`0.000 A`).
4. **Bandwidth vs. Delay Margin Trade-off**:
   Doubling control bandwidth in `v2` slashed settling and recovery times by 3–4x under nominal 10 ms CAN timing while predictably reducing delay margin under extreme 40–80 ms injected bus latency (Panel B above), empirically validating why deterministic 100 Hz transport and `100 ms` FTTI supervision are mandatory.

---

## Repository Structure

```text
stm32-can-hil-controller/
├── dbc/
│   ├── hil_dc_motor_bench.dbc          # Live STM32 bench CAN contract (0x100, 0x200, 0x300)
│   └── hil_actuator.dbc                # AUTOSAR E2E Profile 1 (CRC-8 SAE-J1850) contract
├── hil_bench_python/                   # Live can0 100 Hz phase-locked DC motor HIL & fault suite
│   ├── motor_plant.py                  # 2nd-order RK4 + High-Z + Stribeck + thermal + 4096-CPR encoder
│   ├── run_hil_test.py                 # Phase-locked hard-step & 2500 RPM/s industrial ramp runner
│   ├── run_fault_suite.py              # 6-scenario automated fault injection & ISO 26262 Latch runner
│   ├── interactive_hil.py              # Live interactive CLI bench console (sp/load/delay/drop/mute/plot)
│   ├── web_hil_dashboard.py            # Self-contained live Web UI & real-time oscilloscope dashboard (:8080)
│   ├── plot_comparison.py              # Async vs phase-locked vs industrial ramp plotter
│   ├── plot_fault_report.py            # 2x2 fault injection & safety report generator
│   └── plot_vmodel_regression.py       # V-Model v1 -> v2 regression comparison generator
├── hil_plant_linux/                    # C++17 + CMake real-time HIL plant, E2E CRC8 & 38 unit tests
├── ecu_stm32_f446re/
│   ├── README.md                       # HSE Bypass 180 MHz / bxCAN 500 kbps setup & pinout
│   └── Core_Control_Reference/
│       └── ecu_control_v2.c            # Verified v2 PI+FF & ISO 26262 latched fail-safe C99 module
├── scripts/                            # Strict cantools DBC validator & C++ open-loop verifier
└── docs/                               # Wiring spec, automated Markdown report & all PNG figures
```

---

## Quick Start

### 0. Create Project Python Environment
```bash
python3 -m venv .venv
.venv/bin/pip install -r scripts/requirements.txt
```

### 1. Validate Both `.dbc` Contracts (`cantools` Strict Mode)
```bash
.venv/bin/python scripts/validate_dbc.py
```

### 2. Build & Run C++17 HIL Plant Unit Tests (`-Wall -Wextra -Wpedantic -Wconversion -Werror`)
```bash
cmake -S hil_plant_linux -B hil_plant_linux/build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build hil_plant_linux/build
ctest --test-dir hil_plant_linux/build --output-on-failure
```

### 3. Run Live Dual-Node HIL Suite on `can0` (500 kbps)
```bash
sudo ip link set can0 type can bitrate 500000
sudo ip link set can0 up

.venv/bin/python hil_bench_python/run_hil_test.py --mode both
.venv/bin/python hil_bench_python/run_fault_suite.py
.venv/bin/python hil_bench_python/plot_fault_report.py

# Or launch the live Web UI Control Desk (open http://<rpi-ip>:8080 in your browser):
.venv/bin/python hil_bench_python/web_hil_dashboard.py --interface can0 --port 8080

# Or launch the live interactive CLI bench console:
.venv/bin/python hil_bench_python/interactive_hil.py --interface can0
```

For full hardware pinout, 60 Ohm termination topology, and AUTOSAR E2E CRC-8 specification, see [docs/wiring_and_protocol.md](docs/wiring_and_protocol.md).
