# STM32 NUCLEO-F446RE Real-Time ECU Firmware

Hardware target: **STM32F446RET6 (NUCLEO-F446RE)** connected via **Waveshare SN65HVD230** (3.3 V CAN transceiver, 120 Ohm termination) to a Raspberry Pi 5 running **DSD TECH SH-C30G** (`gs_usb`, `can0`, 120 Ohm termination).

## Verified Clock & `bxCAN` Configuration (500 kbps)

- **Clock Source**: **HSE Bypass (8 MHz MCO from ST-LINK/V2-1)** — *critical for ISO 11898 CAN bus tolerance; internal HSI RC oscillator exhibited +1.67% drift (`491.7 ms` vs `500.0 ms`), causing `bit-stuffing-error` and `REC = 255`.*
- **PLL / Bus Clocks**: `SYSCLK = 180 MHz`, `APB1 = 45 MHz`
- **`CAN1` (`PB9` TX / `PB8` RX, AF9, Normal Mode)**:
  - `Prescaler = 6`, `TimeSeg1 = 12 TQ`, `TimeSeg2 = 2 TQ`, `SJW = 1 TQ` -> **500.000 kbps**, Sample Point = **86.7%** (verified across **430,499 frames** with **0 bus errors**).

## Firmware v2 Control & Safety Architecture

Reference implementation archived in [`Core_Control_Reference/ecu_control_v2.c`](Core_Control_Reference/ecu_control_v2.c):

- **100 Hz Deterministic Control Law**: Discrete PI + Back-EMF speed feedforward (`Kp = 0.065 V/RPM`, `Ki = 0.65 V/(RPM*s)`, `Kff = 0.01152 V/RPM`) with conditional-integration anti-windup and `±24 V` supply rail clamp.
- **ISO 26262 Safety State Machine (`STOP -> ACTIVE -> FAULT_LATCHED`)**:
  - **100 ms FTTI**: Loss of `0x200` plant feedback for `>= 100 ms` (or overspeed `|speed| >= 2500 RPM`) immediately cuts output to `0.0 V` and latches `ECU_STATE_FAULT_LATCHED (2)`.
  - **No Auto-Restart Hazard**: Latched state holds `0.0 V` even when CAN frames resume; recovery requires explicit host `0x300 (STOP)` clear before re-enabling `RUN_PID`.
