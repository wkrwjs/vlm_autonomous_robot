#ifndef INC_PID_H_
#define INC_PID_H_

#include "main.h"
#include "motor.h"
#include <stdint.h>
#include <stdbool.h>

/* ============================================================
 * Steering PID Controller  (v2.0)
 * ============================================================
 * - Encoder: 13 PPR x 4 (quadrature) x 176 (gear) = 9152 counts/rev
 * - Target range: -30 deg ~ +30 deg  (steering hard limit)
 * - Control period: 10ms (100Hz) via TIM7
 *
 * v2.0 Changes:
 *   #1  duty rounding (truncation → round-to-nearest)
 *   #2  apply_output: removed unused 'error' parameter
 *   #3  PID_OUT_MAX now derived from MOTOR_DUTY_LIMIT
 *   #5  ISR race condition fix (__disable_irq critical sections)
 *   #7  Conditional Integration + corrected integral limit
 *   #11 D-term 1st-order LPF (anti-noise)
 *
 * v2.2 Changes:
 *   - Autotune module removed.
 *   - Single-side steering: PID_SetTargetSingle() drives one motor while
 *     the other holds position (worm-gear self-locking).
 * ============================================================ */

/* === Encoder / Angle Constants === */
#define COUNTS_PER_REV       9152.0f
#define COUNTS_PER_DEG       (COUNTS_PER_REV / 360.0f)   /* ≈ 25.4222 */
#define DEG_PER_COUNT        (360.0f / COUNTS_PER_REV)   /* ≈ 0.03933 */

/* === Control Parameters === */
#define PID_PERIOD_S         0.01f      /* 10ms */

/* #3: PID output limit synced to motor driver hard limit */
#define PID_OUT_MAX          ((float)MOTOR_DUTY_LIMIT)

/* === Default Gains ===
 * 조향(steering) 특성상 Kp가 크면 토크/속도가 과해져 주행이 불안정해지므로
 * Kp는 0.5를 상한으로 고정한다. 이 값에서는 ±30° 전 구간에서 비례출력이
 * MinDuty(≈17%)보다 작아 사실상 MinDuty 고정 구동이 되지만, 이는 의도된
 * 동작이며 웜기어 자기잠금 + 데드밴드로 정착한다.
 *   - Kp = 2.0
 *   - Ki = 0.0
 *   - Kd = 0.0
 */
#define PID_KP_DEFAULT       2.0f
#define PID_KI_DEFAULT       0.0f
#define PID_KD_DEFAULT       0.0f

/* Integral limit. Ki=0이면 0으로 나누기가 되므로 가드를 둔다.
 */
#define PID_INTEGRAL_LIMIT   ((PID_KI_DEFAULT > 0.0001f) \
                              ? (PID_OUT_MAX / PID_KI_DEFAULT) : 1000.0f)

/* === Default Runtime Values (튜닝 시작점) === */
#define PID_DEADBAND_DEG_DEFAULT   0.08f
#define PID_MIN_DUTY_L_DEFAULT     20.0f
#define PID_MIN_DUTY_R_DEFAULT     20.0f

/* D-term LPF coefficient
 * y[n] = (1-α)·y[n-1] + α·x[n]
 * α=0.3 @ 100Hz  →  cutoff ≈ 5.7 Hz
 */
#define PID_D_LPF_ALPHA      0.3f

/* === PID Structure === */
typedef struct {
    /* Gains */
    float Kp, Ki, Kd;
    /* State */
    float setpoint;
    float measurement;
    float prev_measurement;
    float error;
    float prev_error;
    float integral;
    float output;
    float d_filt;        /* #11: filtered derivative of measurement */
} PID_t;

/* === Public API === */
void  PID_Init(void);
void  PID_Reset(void);
void  PID_SetTarget(float angle_deg);

/* Single-side steering: move only one motor toward angle_deg; the other
 * motor is held (output forced to 0, worm gear locks it in place). */
void  PID_SetTargetSingle(Motor_ID_t id, float angle_deg);

void  PID_Enable(bool en);
bool  PID_IsEnabled(void);
void  PID_SetGains(float Kp, float Ki, float Kd);
void  PID_GetGains(float *Kp, float *Ki, float *Kd);

/* Runtime tuning API */
void  PID_SetMinDuty(float min_L, float min_R);
void  PID_GetMinDuty(float *min_L, float *min_R);
void  PID_SetDeadband(float deadband_deg);
float PID_GetDeadband(void);

/* Called every 10ms from TIM7 ISR */
void  PID_ControlLoop(void);

/* Status getters (×100 scaled int for printf) */
int32_t PID_GetMeasL_x100(void);
int32_t PID_GetMeasR_x100(void);
int32_t PID_GetSetpoint_x100(void);
int32_t PID_GetErrorL_x100(void);
int32_t PID_GetErrorR_x100(void);
int32_t PID_GetOutputL_x100(void);
int32_t PID_GetOutputR_x100(void);

/* Zero-point: reset encoder counters & PID state */
void  PID_SetZero(void);

/* Sync (cross-coupling) gain: u_L -= Ksync*e_sync, u_R += Ksync*e_sync */
#define PID_KSYNC_DEFAULT   1.00f      /* 0 = sync off (tune later) */

/* --- Per-motor gain API (autotune이 L/R 따로 세팅) --- */
void  PID_SetGainsLR(float KpL, float KiL, float KdL,
                     float KpR, float KiR, float KdR);
void  PID_GetGainsL(float *Kp, float *Ki, float *Kd);
void  PID_GetGainsR(float *Kp, float *Ki, float *Kd);

/* --- Sync gain --- */
void  PID_SetKsync(float ksync);
float PID_GetKsync(void);

/* --- MinDuty/Deadband single-motor setters (autotune Phase A/D) --- */
void  PID_SetMinDutyL(float min_L);
void  PID_SetMinDutyR(float min_R);

/* --- Raw measurement access for autotune (deg) --- */
float PID_GetMeasL_deg(void);
float PID_GetMeasR_deg(void);
float PID_GetSyncErr_deg(void);   /* pos_L - pos_R */

/* --- Open-loop drive for Phase A (MinDuty 식별, PID 우회) --- */
void  PID_ManualDrive(Motor_ID_t id, float signed_duty);

#endif /* INC_PID_H_ */
