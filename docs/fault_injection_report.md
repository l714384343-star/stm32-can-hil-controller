# Live STM32 CAN HIL Fault Injection & Robustness Verification Report

- **DUT (ECU)**: STM32 NUCLEO-F446RE (100 Hz closed-loop PID over 500 kbps CAN1)
- **HIL Plant**: Raspberry Pi 5 (Phase-locked 2nd-order DC servo + 20-substep RK4 + High-Z bridge cutoff)
- **Profile**: 0.5 s Idle -> +1000 RPM Step -> +0.20 Nm Load Disturbance @ 3.0 s -> High-Z STOP @ 5.5 s

| Scenario | Rise 10-90% [ms] | Overshoot [%] | Settle (±2%) [ms] | +0.20 Nm Droop [RPM] | End Temp [°C] / R [Ω] | Safety Verdict |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| `01_baseline_ideal` | 90.2 | 1.96 | 140 | 44.6 | 25.0 / 2.00 | **N/A** |
| `02_nonlinear_hot_noisy` | 119.9 | 2.83 | 310 | 51.4 | 84.2 / 2.47 | **N/A** |
| `03_fault_delay_40ms` | 90.2 | 19.94 | N/A | 345.4 | 25.0 / 2.00 | **N/A** |
| `04_fault_delay_80ms` | 90.0 | 35.97 | N/A | 635.8 | 25.0 / 2.00 | **N/A** |
| `05_fault_drop_30pct` | 89.8 | 2.58 | 230 | 44.6 | 25.0 / 2.00 | **N/A** |
| `06_fault_bus_silence` | 89.9 | 1.94 | N/A | 2933.9 | 25.0 / 2.00 | **PASS (FTTI=100 ms + Latched)** |
