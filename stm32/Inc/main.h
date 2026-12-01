/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define M1_R_EN_Pin GPIO_PIN_0
#define M1_R_EN_GPIO_Port GPIOB
#define M1_L_EN_Pin GPIO_PIN_1
#define M1_L_EN_GPIO_Port GPIOB
#define M2_R_EN_Pin GPIO_PIN_12
#define M2_R_EN_GPIO_Port GPIOB
#define M2_L_EN_Pin GPIO_PIN_13
#define M2_L_EN_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */
// === Steering System Constants ===
#define COUNTS_PER_REV      9152.0f
#define COUNTS_PER_DEG      (COUNTS_PER_REV / 360.0f)  // ≈ 25.4222
#define DEG_PER_COUNT       (360.0f / COUNTS_PER_REV)  // ≈ 0.03933
// === 조향 각도 하드 리밋  ===
#define ANGLE_LIMIT_DEG     45.0f                          // 조향 한계 ±45.0도
#define ANGLE_LIMIT_X10     ((int)(ANGLE_LIMIT_DEG * 10.0f))
#define CONTROL_PERIOD_S    0.01f    // 10ms = 100Hz

// === PWM Limits ===
#define PWM_MAX_DUTY        50.0f    // 최대 50% (안전 마진)
#define PWM_MIN_EFFECTIVE   12.0f    // 데드존 보상 (마찰 극복 최소값)
#define PWM_DEADBAND_DEG    0.5f     // ±0.5° 이내면 정지

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
