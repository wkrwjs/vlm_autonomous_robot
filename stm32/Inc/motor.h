#ifndef INC_MOTOR_H_
#define INC_MOTOR_H_

#include "main.h"
#include <stdint.h>

/* ============================================================
 * Motor Control Module for IBT-2 (BTS7960) x 2
 * ============================================================
 * - Motor 1 (Left)  : TIM1 CH1/CH2 (PE9/PE11),  EN: PB0/PB1
 * - Motor 2 (Right) : TIM8 CH1/CH2 (PC6/PC7),   EN: PB12/PB13
 * - PWM ARR (Period): 8399  → 20kHz
 * ============================================================ */

#define MOTOR_PWM_MAX       8399    /* TIM ARR value (100% duty)         */
#define MOTOR_DUTY_LIMIT    80      /* Safety: max 80% during testing    */

typedef enum {
    MOTOR_LEFT  = 0,
    MOTOR_RIGHT = 1
} Motor_ID_t;

typedef enum {
    MOTOR_DIR_STOP    = 0,
    MOTOR_DIR_FORWARD = 1,   /* RPWM active, LPWM = 0 */
    MOTOR_DIR_REVERSE = 2    /* LPWM active, RPWM = 0 */
} Motor_Dir_t;

/* Initialization */
void Motor_Init(void);

/* Enable/Disable IBT-2 driver (EN pins) */
void Motor_Enable(Motor_ID_t id);
void Motor_Disable(Motor_ID_t id);
void Motor_EnableAll(void);
void Motor_DisableAll(void);

/* Main control: direction + duty (0~100%) */
void Motor_SetSpeed(Motor_ID_t id, Motor_Dir_t dir, uint8_t duty_percent);

/* Quick stop (PWM=0, EN still on) */
void Motor_Stop(Motor_ID_t id);
void Motor_StopAll(void);

#endif /* INC_MOTOR_H_ */
