# Live STM32 CAN HIL Fault Injection & Robustness Verification Report

- **DUT (ECU)**: STM32 NUCLEO-F446RE — Firmware v2 (`100 Hz` PI + Back-EMF Feedforward + ISO 26262 `100 ms` Latched Fail-Safe over `500 kbps` CAN1)
- **HIL Plant**: Raspberry Pi 5 (`can0`, Phase-Locked 2nd-Order Electromechanical DC Motor + 20-Substep RK4 + High-Z Cutoff)
- **Profile**: `0.5 s` Idle -> `+1000 RPM` Step -> `+0.20 Nm` Load Disturbance @ `3.0 s` -> High-Z STOP @ `5.5 s` (Safety scenario: `0x200` blackout `2.5–4.0 s`, latch hold `4.0–4.8 s`, explicit `STOP` clear @ `4.8 s`, safe restart @ `5.2 s`)

| Scenario | Rise 10-90% [ms] | Overshoot [%] | Settle (±2%) [ms] | +0.20 Nm Droop [RPM] | End Temp [°C] / R [Ω] | Engineering Verdict |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| `01_baseline_ideal` | 90.2 | 1.96 | 140 | 44.6 | 25.0 / 2.00 | **PASS (Nominal Baseline)** |
| `02_nonlinear_hot_noisy` | 119.9 | 2.83 | 310 | 51.4 | 84.2 / 2.47 | **PASS (Thermal/Friction/Noise Robust)** |
| `03_fault_delay_40ms` | 90.2 | 19.94 | N/A | 345.4 | 25.0 / 2.00 | **OBSERVED (PM Eroded at 40 ms Delay)** |
| `04_fault_delay_80ms` | 90.0 | 35.97 | N/A | 635.8 | 25.0 / 2.00 | **OBSERVED (Oscillatory Beyond Delay Margin)** |
| `05_fault_drop_30pct` | 89.8 | 2.58 | 230 | 44.6 | 25.0 / 2.00 | **PASS (Resilient Under 30% Drop)** |
| `06_fault_bus_silence` | 89.9 | 1.94 | N/A | N/A (High-Z Coast) | 25.0 / 2.00 | **PASS (FTTI=100 ms + Latched)** |
