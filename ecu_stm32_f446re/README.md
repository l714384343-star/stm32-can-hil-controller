# STM32 NUCLEO-F446RE Real-Time ECU Firmware (Reserved)

This directory is reserved for the STM32CubeIDE firmware project targeting **STM32F446RET6 (NUCLEO-F446RE)**.

## Planned Firmware Architecture

- **RTOS**: FreeRTOS (CMSIS-RTOS v2) with deterministic 10 ms (100 Hz) control task
- **CAN Interface**: `CAN1` (`PB9` TX / `PB8` RX, AF9) at 500 kbps via Waveshare `SN65HVD230`
- **Control Law**: Discrete-time PID speed controller with conditional integration / back-calculation anti-windup and actuator torque clamping (`±5.0 Nm`)
- **Safety Supervision**:
  - Hardware Independent Watchdog (`IWDG`)
  - Safety state machine: `INIT -> ACTIVE -> SAFE_STATE -> FAULT`
  - AUTOSAR E2E Profile 1 verification (`CRC-8/SAE-J1850` with CAN ID Data ID + 4-bit `Rolling_Counter` + RX timeout monitor)
- **Protocol Contract**: Strictly aligned with `../dbc/hil_actuator.dbc` and `../docs/wiring_and_protocol.md`.
