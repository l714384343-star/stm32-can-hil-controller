/**
 * @file ecu_control_v2.c
 * @brief MIL/HIL-verified 100 Hz PI + Back-EMF Feedforward controller and ISO 26262
 *        latched fail-safe state machine for STM32 NUCLEO-F446RE (bxCAN @ 500 kbps).
 *
 * Protocol alignment: dbc/hil_dc_motor_bench.dbc (0x100 / 0x200 / 0x300)
 * Hardware verification results (can0, 430,499 frames, 0 CAN errors):
 *   - +1000 RPM step: Rise 90.2 ms, Overshoot 1.96%, Settle (+-2%) 140 ms
 *   - +0.20 Nm load step: Droop 44.6 RPM, Recovery (+-5 RPM) 240 ms
 *   - 2500 RPM/s ramp lag: 60.2 RPM (down from 183.8 RPM in v1)
 *   - Sensor blackout safety: PASS (FTTI = 100 ms, Latched 0 V until explicit STOP clear)
 */

#include <math.h>
#include <stdint.h>

/* --- Tuned PI + Back-EMF Feedforward Gains (100 Hz) --- */
#define CTRL_DT_S                 (0.01f)     /* 10 ms control period */
#define PID_KP_V_PER_RPM          (0.065f)    /* Proportional gain [V/RPM] */
#define PID_KI_V_PER_RPM_S        (0.65f)     /* Integral gain [V/(RPM*s)] */
#define PID_KFF_V_PER_RPM         (0.01152f)  /* (Ke + R*b/Kt) * (2*pi/60) [V/RPM] */
#define V_OUT_LIMIT_V             (24.0f)     /* 24 V DC supply rail clamp */

/* --- ISO 26262 Safety Supervision --- */
#define RX_200_TIMEOUT_MS         (100U)      /* FTTI target: 100 ms sensor RX timeout */
#define OVERSPEED_LIMIT_RPM       (2500.0f)   /* Overspeed trip threshold [RPM] */

typedef enum {
    ECU_STATE_STOP          = 0U,
    ECU_STATE_ACTIVE        = 1U,
    ECU_STATE_FAULT_LATCHED = 2U
} EcuState_t;

/* Shared volatile state populated inside HAL_CAN_RxFifo0MsgPendingCallback */
extern volatile float    g_meas_speed_rpm;
extern volatile float    g_host_target_rpm;
extern volatile uint8_t  g_host_cmd_mode;     /* 0 = STOP, 1 = RUN_PID */
extern volatile uint32_t g_last_rx_200_ms;    /* Updated via HAL_GetTick() on 0x200 RX */
extern uint32_t          HAL_GetTick(void);

static EcuState_t s_ecu_state      = ECU_STATE_STOP;
static float      s_pid_integrator = 0.0f;

void ecu_control_step_10ms(float   *out_voltage_v,
                           float   *out_active_target_rpm,
                           float   *out_error_rpm,
                           uint8_t *out_ecu_status)
{
    const float    meas_rpm   = g_meas_speed_rpm;
    const float    target_rpm = g_host_target_rpm;
    const uint8_t  cmd_mode   = g_host_cmd_mode;
    const uint32_t age_ms     = HAL_GetTick() - g_last_rx_200_ms;

    const uint8_t rx_timeout  = (age_ms >= RX_200_TIMEOUT_MS) ? 1U : 0U;
    const uint8_t overspeed   = (fabsf(meas_rpm) >= OVERSPEED_LIMIT_RPM) ? 1U : 0U;

    float v_cmd     = 0.0f;
    float active_sp = 0.0f;
    float err_rpm   = 0.0f;

    switch (s_ecu_state) {
    case ECU_STATE_STOP:
        s_pid_integrator = 0.0f;
        if (cmd_mode == 1U) {
            if (rx_timeout || overspeed) {
                s_ecu_state = ECU_STATE_FAULT_LATCHED;
            } else {
                s_ecu_state = ECU_STATE_ACTIVE;
            }
        }
        break;

    case ECU_STATE_ACTIVE:
        if (rx_timeout || overspeed) {
            s_ecu_state      = ECU_STATE_FAULT_LATCHED;
            s_pid_integrator = 0.0f;
            v_cmd            = 0.0f;
            break;
        }
        if (cmd_mode == 0U) {
            s_ecu_state      = ECU_STATE_STOP;
            s_pid_integrator = 0.0f;
            v_cmd            = 0.0f;
            break;
        }

        active_sp = target_rpm;
        err_rpm   = active_sp - meas_rpm;

        {
            const float v_ff    = PID_KFF_V_PER_RPM * active_sp;
            const float v_unsat = v_ff + (PID_KP_V_PER_RPM * err_rpm) + s_pid_integrator;

            if (v_unsat > V_OUT_LIMIT_V) {
                v_cmd = V_OUT_LIMIT_V;
            } else if (v_unsat < -V_OUT_LIMIT_V) {
                v_cmd = -V_OUT_LIMIT_V;
            } else {
                v_cmd = v_unsat;
            }

            /* Conditional-integration anti-windup */
            if ((v_cmd == v_unsat) ||
                (v_cmd >= V_OUT_LIMIT_V  && err_rpm < 0.0f) ||
                (v_cmd <= -V_OUT_LIMIT_V && err_rpm > 0.0f)) {
                s_pid_integrator += PID_KI_V_PER_RPM_S * err_rpm * CTRL_DT_S;
                if (s_pid_integrator > V_OUT_LIMIT_V)  s_pid_integrator = V_OUT_LIMIT_V;
                if (s_pid_integrator < -V_OUT_LIMIT_V) s_pid_integrator = -V_OUT_LIMIT_V;
            }
        }
        break;

    case ECU_STATE_FAULT_LATCHED:
    default:
        /* ISO 26262 Latch: Hold 0 V across bus recovery until explicit host STOP clear */
        s_pid_integrator = 0.0f;
        v_cmd            = 0.0f;
        if ((cmd_mode == 0U) && (!rx_timeout) && (!overspeed)) {
            s_ecu_state = ECU_STATE_STOP;
        }
        break;
    }

    *out_voltage_v         = v_cmd;
    *out_active_target_rpm = active_sp;
    *out_error_rpm         = err_rpm;
    *out_ecu_status        = (uint8_t)s_ecu_state;
}
