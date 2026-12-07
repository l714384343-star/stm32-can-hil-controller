# Industrial-Grade CAN HIL Controller

A dual-node **Hardware-in-the-Loop (HIL)** real-time closed-loop control and fault-injection bench engineered to German automotive / industrial robotics development standards (ISO 11898 / AUTOSAR E2E Profile 1).

## Architecture

- **HIL Plant & Supervisory Host (`hil_plant_linux/`, Raspberry Pi 5, Debian Trixie ARM64)**
  - Real-time C++17 second-order DC servo actuator model ($J$, $b$, $\tau_{\max}$, $\tau_{\text{load}}$) integrated via **RK4** with fixed micro-step sub-stepping driven by `CLOCK_MONOTONIC` (`clock_nanosleep(TIMER_ABSTIME)`).
  - Numerical safety: per-step `std::isfinite()` sentinels prevent `NaN`/`Inf` propagation onto the CAN bus.
  - Native Linux **SocketCAN** (`PF_CAN` / `SOCK_RAW`) with runtime-selectable interface (`--interface vcan0` offline or `--interface can0` for hardware bench).
  - Deterministic **Fault Injection Engine**: bus delay FIFO queue (`10-30 ms`), random packet drop, Gaussian sensor noise, external step load torque disturbance, frame mute, CRC-8 corruption, and rolling counter freeze.
  - Monotonic-timestamped CSV telemetry logging + Python verification suite (`cantools`, `python-can`, `pandas`, `matplotlib`).
- **Target ECU (`ecu_stm32_f446re/`, STM32 NUCLEO-F446RE — reserved for STM32CubeIDE firmware)**
  - FreeRTOS deterministic 10 ms control loop, 500 kbps `CAN1` (`PB9`/`PB8`) via `SN65HVD230`, discrete PID with anti-windup, hardware `IWDG`, and `INIT -> ACTIVE -> SAFE_STATE -> FAULT` safety state machine.

## Repository Layout

```text
stm32-can-hil-controller/
├── dbc/
│   └── hil_actuator.dbc          # Canonical 500 kbps CAN contract (0x100, 0x101, 0x102)
├── hil_plant_linux/              # C++17 + CMake real-time HIL plant & unit tests
├── ecu_stm32_f446re/             # Reserved for STM32CubeIDE ECU firmware
├── scripts/                      # Python DBC validation, step runner & analytical verifier
└── docs/                         # Wiring guide, protocol spec & validation plots
```

## Quick Start (Offline `vcan0` Verification)

### 1. Bring up `vcan0`
```bash
sudo modprobe vcan
sudo ip link add dev vcan0 type vcan
sudo ip link set up vcan0
```

### 2. Validate DBC Contract
```bash
.venv/bin/python scripts/validate_dbc.py
```

### 3. Build & Run C++17 Unit Tests
```bash
cmake -S hil_plant_linux -B hil_plant_linux/build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build hil_plant_linux/build
ctest --test-dir hil_plant_linux/build --output-on-failure
```

### 4. Run Open-Loop Step Test & Generate Analytical Comparison Plot
```bash
.venv/bin/python scripts/open_loop_step_test.py --interface vcan0 --spawn-plant
.venv/bin/python scripts/analyze_open_loop.py
```

For hardware pinout, bus termination, and AUTOSAR E2E CRC-8 specification, see [docs/wiring_and_protocol.md](docs/wiring_and_protocol.md).
