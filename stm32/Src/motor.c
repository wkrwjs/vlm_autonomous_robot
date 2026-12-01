/*
 * motor.c
 *
 *  Created on: May 13, 2026
 *      Author: woals
 */

#include "motor.h"
/* htim1, htim8 are declared in main.c (extern below) */

extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim8;

/* -------- Internal: duty(%) -> CCR value -------- */
static uint32_t duty_to_ccr(uint8_t duty_percent)
{
    if (duty_percent > MOTOR_DUTY_LIMIT) {
        duty_percent = MOTOR_DUTY_LIMIT;   /* Safety clamp */
    }
    return ((uint32_t)duty_percent * MOTOR_PWM_MAX) / 100U;
}

/* -------- Initialization -------- */
void Motor_Init(void)
{
    /* Start all 4 PWM channels with 0% duty */
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);   /* M1 RPWM (PE9)  */
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);   /* M1 LPWM (PE11) */
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_1);   /* M2 RPWM (PC6)  */
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_2);   /* M2 LPWM (PC7)  */

    /* All CCR = 0, EN = LOW (already set in MX_GPIO_Init) */
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);
    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_2, 0);
}

/* -------- Enable/Disable (EN pins) -------- */
void Motor_Enable(Motor_ID_t id)
{
    if (id == MOTOR_LEFT) {
        HAL_GPIO_WritePin(M1_R_EN_GPIO_Port, M1_R_EN_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(M1_L_EN_GPIO_Port, M1_L_EN_Pin, GPIO_PIN_SET);
    } else {
        HAL_GPIO_WritePin(M2_R_EN_GPIO_Port, M2_R_EN_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(M2_L_EN_GPIO_Port, M2_L_EN_Pin, GPIO_PIN_SET);
    }
}

void Motor_Disable(Motor_ID_t id)
{
    Motor_Stop(id);  /* Set PWM=0 first for safety */
    if (id == MOTOR_LEFT) {
        HAL_GPIO_WritePin(M1_R_EN_GPIO_Port, M1_R_EN_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(M1_L_EN_GPIO_Port, M1_L_EN_Pin, GPIO_PIN_RESET);
    } else {
        HAL_GPIO_WritePin(M2_R_EN_GPIO_Port, M2_R_EN_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(M2_L_EN_GPIO_Port, M2_L_EN_Pin, GPIO_PIN_RESET);
    }
}

void Motor_EnableAll(void)  { Motor_Enable(MOTOR_LEFT);  Motor_Enable(MOTOR_RIGHT);  }
void Motor_DisableAll(void) { Motor_Disable(MOTOR_LEFT); Motor_Disable(MOTOR_RIGHT); }

/* -------- Main control -------- */
void Motor_SetSpeed(Motor_ID_t id, Motor_Dir_t dir, uint8_t duty_percent)
{
    uint32_t ccr = duty_to_ccr(duty_percent);
    TIM_HandleTypeDef *tim = (id == MOTOR_LEFT) ? &htim1 : &htim8;

    switch (dir)
    {
        case MOTOR_DIR_FORWARD:
            __HAL_TIM_SET_COMPARE(tim, TIM_CHANNEL_1, ccr);   /* RPWM */
            __HAL_TIM_SET_COMPARE(tim, TIM_CHANNEL_2, 0);     /* LPWM */
            break;

        case MOTOR_DIR_REVERSE:
            __HAL_TIM_SET_COMPARE(tim, TIM_CHANNEL_1, 0);     /* RPWM */
            __HAL_TIM_SET_COMPARE(tim, TIM_CHANNEL_2, ccr);   /* LPWM */
            break;

        case MOTOR_DIR_STOP:
        default:
            __HAL_TIM_SET_COMPARE(tim, TIM_CHANNEL_1, 0);
            __HAL_TIM_SET_COMPARE(tim, TIM_CHANNEL_2, 0);
            break;
    }
}

void Motor_Stop(Motor_ID_t id)
{
    Motor_SetSpeed(id, MOTOR_DIR_STOP, 0);
}

void Motor_StopAll(void)
{
    Motor_Stop(MOTOR_LEFT);
    Motor_Stop(MOTOR_RIGHT);
}

