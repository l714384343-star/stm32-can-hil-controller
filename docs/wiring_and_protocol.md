# Hardware Wiring & CAN E2E Protocol Specification

## 1. Dual-Node HIL Bench Topology

- **HIL Plant & Supervisory Host**: Raspberry Pi 5 (Debian Trixie 64-bit ARM64)
  - Isolated USB-CAN adapter: **DSD TECH SH-C30G** (`gs_usb`, Linux `can0`)
  - Adapter DIP switches: `R120 = ON`, `Boot = OFF`
- **Target ECU (Real Controller)**: **STM32 NUCLEO-F446RE**
  - 3.3V CAN transceiver: **Waveshare SN65HVD230** (integrated 120 Ohm termination resistor)
  - Effective bus termination: 120 Ohm (SH-C30G) || 120 Ohm (SN65HVD230) = **60 Ohm**

## 2. Physical Pinout & Wiring Table

| STM32 NUCLEO-F446RE | SN65HVD230 Transceiver | DSD TECH SH-C30G (Terminal) | Notes |
| :--- | :--- | :--- | :--- |
| `PB9` / `D14` (`CAN1_TX`) | `CTX` | - | Push-pull AF9 |
| `PB8` / `D15` (`CAN1_RX`) | `CRX` | - | AF9 |
| `3V3` | `3V3` | - | SN65HVD230 is 3.3V-native |
| `GND` | `GND` | `GND` (green terminal) | Mandatory common ground reference |
| - | `CANH` | `CANH` | Twisted pair recommended |
| - | `CANL` | `CANL` | Twisted pair recommended |
| - | - | `5V0` | **Leave unconnected (NC)** |

## 3. CAN Bus Timing (500 kbps, ISO 11898 / CiA Standard)

- Nominal bitrate: **500,000 bit/s**
- Target sample point: **87.5%** (or closest integer TQ match on STM32 `bxCAN`)
- Linux `can0` bring-up command (production HIL mode, loopback disabled; note `gs_usb` firmware does not support `restart-ms`):
  ```bash
  sudo ip link set can0 down
  sudo ip link set can0 type can bitrate 500000 sample-point 0.875 loopback off
  sudo ip link set can0 up
  ```
- STM32F446RE clock & `bxCAN` recommendation (**must use HSE Bypass 8 MHz MCO from ST-LINK/V2-1**, not internal HSI RC):
  - `SYSCLK = 180 MHz`, `APB1 = 45 MHz`
  - `Prescaler = 6`, `TimeSeg1 = 12 TQ`, `TimeSeg2 = 2 TQ`, `SJW = 1 TQ`
  - Bit time = `1 + 12 + 2 = 15 TQ` -> `45 MHz / (6 * 15) = 500.000 kbps`, Sample Point = `13 / 15 = 86.7%`

## 4. End-to-End (E2E) Protection Contract

All frames in `dbc/hil_actuator.dbc` use **Classical CAN 2.0A (11-bit standard ID)**, **Fixed DLC = 8**, **Intel Little-Endian (`@1`)**, with uniform E2E fields:
- **Byte 6 `[3:0]`**: 4-bit `Rolling_Counter` (`0..15`, wrapping)
- **Byte 7 `[7:0]`**: 8-bit `CRC8` (**CRC-8/SAE-J1850**, AUTOSAR E2E Profile 1)
  - Polynomial: `0x1D`, Init: `0xFF`, XorOut: `0xFF`, RefIn/RefOut: `false`
  - Standard check value: `CRC8("123456789") = 0x4B`
  - Data ID inclusion: CRC is computed over the 9-byte sequence `[CAN_ID & 0xFF, (CAN_ID >> 8) & 0xFF, Payload[0..6]]` to prevent cross-ID masquerading.

## 5. Virtual DC Servo Plant Baseline Parameters

| Parameter | Symbol | Default Value | Units |
| :--- | :---: | :---: | :--- |
| Rotor + load inertia | $J$ | `0.005` | `kg*m^2` |
| Viscous damping | $b$ | `0.02` | `N*m*s/rad` |
| Torque saturation limit | $\tau_{\max}$ | `5.0` | `N*m` |
| Mechanical time constant | $\tau_m = J / b$ | `0.250` | `s` |
| CAN loop period | $T_{\text{can}}$ | `10` | `ms` (100 Hz) |
| RK4 integration micro-step | $h_{\text{sub}}$ | `1` | `ms` (1000 Hz) |
