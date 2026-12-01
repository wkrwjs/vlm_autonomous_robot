#include "pid.h"
#include "motor.h"
#include <math.h>
#include <stdlib.h>
#include "stm32f4xx_hal.h"   /* for __disable_irq / __enable_irq */

/* External timer handles from main.c */
extern TIM_HandleTypeDef htim2;   /* Right encoder */
extern TIM_HandleTypeDef htim5;   /* Left  encoder */

/* === Internal state === */
static PID_t pid_L = {0};
static PID_t pid_R = {0};
static volatile bool g_pid_enabled = false;

/* Per-motor "active" flags for single-side steering.
 * When a motor is inactive its output is forced to 0; because the steering
 * stage is a self-locking worm gear, a stopped motor holds its position.
 * This lets one side be steered while the other stays put. */
static volatile bool g_active_L = true;
static volatile bool g_active_R = true;

/* === Runtime-tunable parameters === */
static float g_min_duty_L = PID_MIN_DUTY_L_DEFAULT;
static float g_min_duty_R = PID_MIN_DUTY_R_DEFAULT;
static float g_deadband   = PID_DEADBAND_DEG_DEFAULT;
static float g_integral_limit = PID_INTEGRAL_LIMIT;
static float g_ksync = PID_KSYNC_DEFAULT;   /* cross-coupling gain */

/* ============================================================
 * Critical-section helpers
 * Used when main-loop code touches state shared with TIM7 ISR
 * ============================================================ */
#define PID_ENTER_CRITICAL()   uint32_t _pm = __get_PRIMASK(); __disable_irq()
#define PID_EXIT_CRITICAL()    __set_PRIMASK(_pm)

/* ============================================================
 * Helper: encoder count → angle (deg)
 * ============================================================ */
static inline int32_t read_enc_L(void) {
    return (int32_t)__HAL_TIM_GET_COUNTER(&htim5);
}
static inline int32_t read_enc_R(void) {
    return (int32_t)__HAL_TIM_GET_COUNTER(&htim2);
}
static inline float count_to_deg(int32_t cnt) {
    return (float)cnt * DEG_PER_COUNT;
}

/* ============================================================
 * Apply PID output (signed duty) to motor
 * round-to-nearest casting
 * ============================================================ */
static void apply_output(Motor_ID_t id, float output, float min_duty)
{
    /* Clamp to safe range */
    if (output >  PID_OUT_MAX) output =  PID_OUT_MAX;
    if (output < -PID_OUT_MAX) output = -PID_OUT_MAX;

    float mag = fabsf(output);

    /* Deadband: complete stop (compute_pid already sets output=0) */
    if (mag < 0.1f) {
        Motor_Stop(id);
        return;
    }

    /* Friction compensation: guarantee MinDuty outside deadband */
    if (mag < min_duty) {
        mag = min_duty;
    }

    /* Final hard clamp before cast */
    if (mag > PID_OUT_MAX) mag = PID_OUT_MAX;

    /*  Round-to-nearest instead of truncation */
    uint8_t duty = (uint8_t)(mag + 0.5f);

    Motor_Dir_t dir = (output > 0.0f) ? MOTOR_DIR_FORWARD : MOTOR_DIR_REVERSE;
    Motor_SetSpeed(id, dir, duty);
}

/* ============================================================
 * One-step PID computation
 * Conditional Integration (anti-windup)
 * 1st-order LPF on derivative of measurement
 * ============================================================ */
static void compute_pid(PID_t *p, float dt)
{
    p->error = p->setpoint - p->measurement;

    /* === Deadband: complete stop & state freeze === */
    if (fabsf(p->error) < g_deadband) {
        p->output           = 0.0f;
        p->integral         = 0.0f;
        p->prev_error       = p->error;
        p->prev_measurement = p->measurement;
        p->d_filt           = 0.0f;   /* #11: reset filter in deadband */
        return;
    }

    /* === Derivative on Measurement, low-pass filtered === */
    float dM_raw  = (p->measurement - p->prev_measurement) / dt;
    p->d_filt     = (1.0f - PID_D_LPF_ALPHA) * p->d_filt
                  + PID_D_LPF_ALPHA          * dM_raw;

    /* === Provisional output (P + previous-I − D·dM/dt) ===
     * Compute first WITHOUT updating integral, so we can decide
     * whether to integrate this cycle (Conditional Integration).
     */
    float p_term = p->Kp * p->error;
    float i_term = p->Ki * p->integral;
    float d_term = p->Kd * p->d_filt;
    float u      = p_term + i_term - d_term;

    /* === Conditional Integration === */
    bool saturated_high = (u >=  PID_OUT_MAX) && (p->error > 0.0f);
    bool saturated_low  = (u <= -PID_OUT_MAX) && (p->error < 0.0f);
    if (!saturated_high && !saturated_low) {
        p->integral += p->error * dt;
        if (p->integral >  g_integral_limit) p->integral =  g_integral_limit;
        if (p->integral < -g_integral_limit) p->integral = -g_integral_limit;

        /* Recompute with updated integral */
        i_term   = p->Ki * p->integral;
        u        = p_term + i_term - d_term;
    }

    /* Output saturation */
    if (u >  PID_OUT_MAX) u =  PID_OUT_MAX;
    if (u < -PID_OUT_MAX) u = -PID_OUT_MAX;
    p->output = u;

    p->prev_error       = p->error;
    p->prev_measurement = p->measurement;
}

/* ============================================================
 * Public API implementations
 * ============================================================ */
void PID_Init(void)
{
    pid_L.Kp = PID_KP_DEFAULT;
    pid_L.Ki = PID_KI_DEFAULT;
    pid_L.Kd = PID_KD_DEFAULT;
    pid_R.Kp = PID_KP_DEFAULT;
    pid_R.Ki = PID_KI_DEFAULT;
    pid_R.Kd = PID_KD_DEFAULT;

    g_min_duty_L = PID_MIN_DUTY_L_DEFAULT;
    g_min_duty_R = PID_MIN_DUTY_R_DEFAULT;
    g_deadband   = PID_DEADBAND_DEG_DEFAULT;

    if (PID_KI_DEFAULT > 0.01f) {
        g_integral_limit = PID_OUT_MAX / PID_KI_DEFAULT;
    } else {
        g_integral_limit = 1000.0f;
    }

    PID_Reset();
    g_pid_enabled = false;
}

void PID_Reset(void)
{
    PID_ENTER_CRITICAL();
    pid_L.setpoint = 0; pid_L.measurement = 0; pid_L.prev_measurement = 0;
    pid_L.error = 0; pid_L.prev_error = 0;
    pid_L.integral = 0; pid_L.output = 0; pid_L.d_filt = 0;

    pid_R.setpoint = 0; pid_R.measurement = 0; pid_R.prev_measurement = 0;
    pid_R.error = 0; pid_R.prev_error = 0;
    pid_R.integral = 0; pid_R.output = 0; pid_R.d_filt = 0;

    /* Default: both motors active (steer both) */
    g_active_L = true;
    g_active_R = true;
    PID_EXIT_CRITICAL();
}

void PID_SetTarget(float angle_deg)
{
    if (angle_deg >  ANGLE_LIMIT_DEG) angle_deg =  ANGLE_LIMIT_DEG;
    if (angle_deg < -ANGLE_LIMIT_DEG) angle_deg = -ANGLE_LIMIT_DEG;

    /* Atomic update — ISR must not see half-updated state */
    PID_ENTER_CRITICAL();
    pid_L.setpoint         = angle_deg;
    pid_R.setpoint         = angle_deg;
    pid_L.integral         = 0.0f;
    pid_R.integral         = 0.0f;
    pid_L.prev_measurement = pid_L.measurement;
    pid_R.prev_measurement = pid_R.measurement;
    pid_L.d_filt           = 0.0f;
    pid_R.d_filt           = 0.0f;
    g_active_L             = true;     /* steer both */
    g_active_R             = true;
    PID_EXIT_CRITICAL();
}

/* Single-side steering: drive only `id` to angle_deg; hold the other side. */
void PID_SetTargetSingle(Motor_ID_t id, float angle_deg)
{
    if (angle_deg >  ANGLE_LIMIT_DEG) angle_deg =  ANGLE_LIMIT_DEG;
    if (angle_deg < -ANGLE_LIMIT_DEG) angle_deg = -ANGLE_LIMIT_DEG;

    PID_ENTER_CRITICAL();
    if (id == MOTOR_LEFT) {
        /* L active, R held at its current position */
        pid_L.setpoint         = angle_deg;
        pid_L.integral         = 0.0f;
        pid_L.prev_measurement = pid_L.measurement;
        pid_L.d_filt           = 0.0f;
        g_active_L             = true;

        pid_R.setpoint         = pid_R.measurement;  /* hold here */
        pid_R.integral         = 0.0f;
        pid_R.output           = 0.0f;
        pid_R.d_filt           = 0.0f;
        g_active_R             = false;
    } else {
        /* R active, L held at its current position */
        pid_R.setpoint         = angle_deg;
        pid_R.integral         = 0.0f;
        pid_R.prev_measurement = pid_R.measurement;
        pid_R.d_filt           = 0.0f;
        g_active_R             = true;

        pid_L.setpoint         = pid_L.measurement;  /* hold here */
        pid_L.integral         = 0.0f;
        pid_L.output           = 0.0f;
        pid_L.d_filt           = 0.0f;
        g_active_L             = false;
    }
    PID_EXIT_CRITICAL();
}

void PID_Enable(bool en)
{
    if (en && !g_pid_enabled) {
        PID_ENTER_CRITICAL();
        pid_L.integral         = 0.0f;
        pid_R.integral         = 0.0f;
        pid_L.prev_measurement = pid_L.measurement;
        pid_R.prev_measurement = pid_R.measurement;
        pid_L.d_filt           = 0.0f;
        pid_R.d_filt           = 0.0f;
        PID_EXIT_CRITICAL();
        Motor_EnableAll();
    }
    if (!en && g_pid_enabled) {
        Motor_StopAll();
    }
    g_pid_enabled = en;
}

bool PID_IsEnabled(void) { return g_pid_enabled; }

void PID_SetGains(float Kp, float Ki, float Kd)
{
    PID_ENTER_CRITICAL();
    pid_L.Kp = pid_R.Kp = Kp;
    pid_L.Ki = pid_R.Ki = Ki;
    pid_L.Kd = pid_R.Kd = Kd;
    pid_L.integral = pid_R.integral = 0.0f;
    pid_L.d_filt   = pid_R.d_filt   = 0.0f;

    if (Ki > 0.01f) {
        g_integral_limit = PID_OUT_MAX / Ki;
    } else {
        g_integral_limit = 1000.0f;  /* Ki~0: integral has no effect anyway */
    }

    PID_EXIT_CRITICAL();
}

void PID_GetGains(float *Kp, float *Ki, float *Kd)
{
    if (Kp) *Kp = pid_L.Kp;
    if (Ki) *Ki = pid_L.Ki;
    if (Kd) *Kd = pid_L.Kd;
}

void PID_SetMinDuty(float min_L, float min_R)
{
    if (min_L >= 5.0f && min_L <= 30.0f) g_min_duty_L = min_L;
    if (min_R >= 5.0f && min_R <= 30.0f) g_min_duty_R = min_R;
}

void PID_GetMinDuty(float *min_L, float *min_R)
{
    if (min_L) *min_L = g_min_duty_L;
    if (min_R) *min_R = g_min_duty_R;
}

void PID_SetDeadband(float deadband_deg)
{
    if (deadband_deg >= 0.05f && deadband_deg <= 2.0f) {
        g_deadband = deadband_deg;
    }
}

float PID_GetDeadband(void) { return g_deadband; }

void PID_SetZero(void)
{
    PID_ENTER_CRITICAL();
    __HAL_TIM_SET_COUNTER(&htim2, 0);
    __HAL_TIM_SET_COUNTER(&htim5, 0);
    PID_EXIT_CRITICAL();
    PID_Reset();   /* Reset already has its own critical section */
}

/* ============================================================
 * Called from TIM7 ISR every 10ms
 * ============================================================ */
void PID_ControlLoop(void)
{
    /* 1. Read encoder → angle */
    pid_L.measurement = count_to_deg(read_enc_L());
    pid_R.measurement = count_to_deg(read_enc_R());

    if (!g_pid_enabled) return;

    /* 2. Compute PID.
     *    비활성 모터는 출력 0 → apply 단계에서 정지. */
    if (g_active_L) compute_pid(&pid_L, PID_PERIOD_S);
    else            pid_L.output = 0.0f;

    if (g_active_R) compute_pid(&pid_R, PID_PERIOD_S);
    else            pid_R.output = 0.0f;

    /* 3. Cross-coupled synchronization
     *    e_sync = pos_L - pos_R  (목표차=0) */
    if (g_ksync > 0.0001f && g_active_L && g_active_R) {
        float e_sync = pid_L.measurement - pid_R.measurement;
        float u_sync = g_ksync * e_sync;

        /* deadband 안(output==0)인 모터는 보정도 멈춰 chatter 방지 */
        if (pid_L.output != 0.0f) pid_L.output -= u_sync;
        if (pid_R.output != 0.0f) pid_R.output += u_sync;

        /* 보정 후 재포화 */
        if (pid_L.output >  PID_OUT_MAX) pid_L.output =  PID_OUT_MAX;
        if (pid_L.output < -PID_OUT_MAX) pid_L.output = -PID_OUT_MAX;
        if (pid_R.output >  PID_OUT_MAX) pid_R.output =  PID_OUT_MAX;
        if (pid_R.output < -PID_OUT_MAX) pid_R.output = -PID_OUT_MAX;
    }

    /* 4. Apply with motor-specific min_duty */
    if (g_active_L) apply_output(MOTOR_LEFT,  pid_L.output, g_min_duty_L);
    else            Motor_Stop(MOTOR_LEFT);

    if (g_active_R) apply_output(MOTOR_RIGHT, pid_R.output, g_min_duty_R);
    else            Motor_Stop(MOTOR_RIGHT);
}

/* ===== per-motor gains ===== */
void PID_SetGainsLR(float KpL, float KiL, float KdL,
                    float KpR, float KiR, float KdR)
{
    PID_ENTER_CRITICAL();
    pid_L.Kp = KpL; pid_L.Ki = KiL; pid_L.Kd = KdL;
    pid_R.Kp = KpR; pid_R.Ki = KiR; pid_R.Kd = KdR;
    pid_L.integral = pid_R.integral = 0.0f;
    pid_L.d_filt   = pid_R.d_filt   = 0.0f;

    /* integral limit: 두 모터 Ki 중 큰 값 기준으로 보수적 산정 */
    float ki_max = (KiL > KiR) ? KiL : KiR;
    g_integral_limit = (ki_max > 0.01f) ? (PID_OUT_MAX / ki_max) : 1000.0f;
    PID_EXIT_CRITICAL();
}
void PID_GetGainsL(float *Kp, float *Ki, float *Kd){ if(Kp)*Kp=pid_L.Kp; if(Ki)*Ki=pid_L.Ki; if(Kd)*Kd=pid_L.Kd; }
void PID_GetGainsR(float *Kp, float *Ki, float *Kd){ if(Kp)*Kp=pid_R.Kp; if(Ki)*Ki=pid_R.Ki; if(Kd)*Kd=pid_R.Kd; }

/* ===== sync gain ===== */
void  PID_SetKsync(float ksync){ if(ksync>=0.0f && ksync<=20.0f) g_ksync=ksync; }
float PID_GetKsync(void){ return g_ksync; }

/* ===== single-motor minduty ===== */
void PID_SetMinDutyL(float m){ if(m>=5.0f && m<=30.0f) g_min_duty_L=m; }
void PID_SetMinDutyR(float m){ if(m>=5.0f && m<=30.0f) g_min_duty_R=m; }

/* ===== raw measurement (deg) ===== */
float PID_GetMeasL_deg(void){ return pid_L.measurement; }
float PID_GetMeasR_deg(void){ return pid_R.measurement; }
float PID_GetSyncErr_deg(void){ return pid_L.measurement - pid_R.measurement; }

/* ===== open-loop drive (Phase A) =====
 * PID가 disabled일 때만 동작. signed_duty: +forward / -reverse (%) */
void PID_ManualDrive(Motor_ID_t id, float signed_duty)
{
    if (g_pid_enabled) return;            /* 안전: PID 켜진 중엔 무시 */
    float mag = fabsf(signed_duty);
    if (mag > PID_OUT_MAX) mag = PID_OUT_MAX;
    if (mag < 0.5f) { Motor_Stop(id); return; }
    uint8_t duty = (uint8_t)(mag + 0.5f);
    Motor_Dir_t dir = (signed_duty > 0.0f) ? MOTOR_DIR_FORWARD : MOTOR_DIR_REVERSE;
    Motor_SetSpeed(id, dir, duty);
}

/* ============================================================
 * Status getters (×100 scaled int for printf without %f)
 * ============================================================ */
int32_t PID_GetMeasL_x100(void)     { return (int32_t)(pid_L.measurement * 100.0f); }
int32_t PID_GetMeasR_x100(void)     { return (int32_t)(pid_R.measurement * 100.0f); }
int32_t PID_GetSetpoint_x100(void)  { return (int32_t)(pid_L.setpoint    * 100.0f); }
int32_t PID_GetErrorL_x100(void)    { return (int32_t)(pid_L.error       * 100.0f); }
int32_t PID_GetErrorR_x100(void)    { return (int32_t)(pid_R.error       * 100.0f); }
int32_t PID_GetOutputL_x100(void)   { return (int32_t)(pid_L.output      * 100.0f); }
int32_t PID_GetOutputR_x100(void)   { return (int32_t)(pid_R.output      * 100.0f); }
