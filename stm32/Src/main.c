/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "motor.h"
#include "debug_uart.h"
#include "pid.h"
#include "can_comm.h"
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
CAN_HandleTypeDef hcan1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim5;
TIM_HandleTypeDef htim7;
TIM_HandleTypeDef htim8;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_CAN1_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM5_Init(void);
static void MX_TIM7_Init(void);
static void MX_TIM8_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */
static void process_command(const char *cmd);
static void print_help(void);
static void monitor_tick(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_CAN1_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM5_Init();
  MX_TIM7_Init();
  MX_TIM8_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  Motor_Init();
  DBG_Init();
  PID_Init();
  CAN_Comm_Init();

  HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);  // Right encoder
  HAL_TIM_Encoder_Start(&htim5, TIM_CHANNEL_ALL);  // Left  encoder

  __HAL_TIM_SET_COUNTER(&htim2, 0);
  __HAL_TIM_SET_COUNTER(&htim5, 0);

  HAL_TIM_Base_Start_IT(&htim7);

  HAL_Delay(100);  /* Wait for UART to settle */
  DBG_Printf("\r\n");
  DBG_Printf("========================================\r\n");
  DBG_Printf("  STM32F407 Steering Motor Test\r\n");
  DBG_Printf("  PWM: 20kHz | Safety Duty Limit: %d%%\r\n", MOTOR_DUTY_LIMIT);
  DBG_Printf("  CAN1: 500kbps | RX ID=103 (VLM_TO_DRIVE)\r\n");
  DBG_Printf("========================================\r\n");
  print_help();
  DBG_Printf("> ");
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
      if (DBG_CommandReady()) {
          process_command(DBG_GetCommand());
          DBG_ClearCommand();
          DBG_Printf("> ");
      }
      CAN_Comm_Process();
      monitor_tick();
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief CAN1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_CAN1_Init(void)
{

  /* USER CODE BEGIN CAN1_Init 0 */

  /* USER CODE END CAN1_Init 0 */

  /* USER CODE BEGIN CAN1_Init 1 */

  /* USER CODE END CAN1_Init 1 */
  hcan1.Instance = CAN1;
  hcan1.Init.Prescaler = 6;
  hcan1.Init.Mode = CAN_MODE_NORMAL;
  hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan1.Init.TimeSeg1 = CAN_BS1_11TQ;
  hcan1.Init.TimeSeg2 = CAN_BS2_2TQ;
  hcan1.Init.TimeTriggeredMode = DISABLE;
  hcan1.Init.AutoBusOff = ENABLE;
  hcan1.Init.AutoWakeUp = DISABLE;
  hcan1.Init.AutoRetransmission = ENABLE;
  hcan1.Init.ReceiveFifoLocked = DISABLE;
  hcan1.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN1_Init 2 */

  /* USER CODE END CAN1_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 8399;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 4294967295;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 4;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 4;
  if (HAL_TIM_Encoder_Init(&htim2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief TIM5 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM5_Init(void)
{

  /* USER CODE BEGIN TIM5_Init 0 */

  /* USER CODE END TIM5_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM5_Init 1 */

  /* USER CODE END TIM5_Init 1 */
  htim5.Instance = TIM5;
  htim5.Init.Prescaler = 0;
  htim5.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim5.Init.Period = 4294967295;
  htim5.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim5.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 4;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 4;
  if (HAL_TIM_Encoder_Init(&htim5, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim5, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM5_Init 2 */

  /* USER CODE END TIM5_Init 2 */

}

/**
  * @brief TIM7 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM7_Init(void)
{

  /* USER CODE BEGIN TIM7_Init 0 */

  /* USER CODE END TIM7_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM7_Init 1 */

  /* USER CODE END TIM7_Init 1 */
  htim7.Instance = TIM7;
  htim7.Init.Prescaler = 8399;
  htim7.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim7.Init.Period = 99;
  htim7.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim7) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim7, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM7_Init 2 */

  /* USER CODE END TIM7_Init 2 */

}

/**
  * @brief TIM8 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM8_Init(void)
{

  /* USER CODE BEGIN TIM8_Init 0 */

  /* USER CODE END TIM8_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM8_Init 1 */

  /* USER CODE END TIM8_Init 1 */
  htim8.Instance = TIM8;
  htim8.Init.Prescaler = 0;
  htim8.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim8.Init.Period = 8399;
  htim8.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim8.Init.RepetitionCounter = 0;
  htim8.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_PWM_Init(&htim8) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim8, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim8, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim8, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim8, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM8_Init 2 */

  /* USER CODE END TIM8_Init 2 */
  HAL_TIM_MspPostInit(&htim8);

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, M1_R_EN_Pin|M1_L_EN_Pin|M2_R_EN_Pin|M2_L_EN_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : M1_R_EN_Pin M1_L_EN_Pin M2_R_EN_Pin M2_L_EN_Pin */
  GPIO_InitStruct.Pin = M1_R_EN_Pin|M1_L_EN_Pin|M2_R_EN_Pin|M2_L_EN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
/* ============================================================
 * TIM7 Period Elapsed Callback (10ms)
 * Calls PID control loop
 * ============================================================ */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM7) {
        PID_ControlLoop();
    }
}

/* ============================================================
 * Monitor mode: periodic status print
 * ============================================================ */
static volatile bool     g_monitor_on  = false;
static volatile bool     g_csv_on      = false;
static uint32_t          g_last_monitor_tick = 0;
static uint32_t          g_csv_t0 = 0;

static void monitor_tick(void)
{
    uint32_t now = HAL_GetTick();

    if (g_csv_on) {
        static uint32_t last_csv = 0;
        if ((now - last_csv) >= 20) {          /* 20ms */
            last_csv = now;
            DBG_Printf("%lu,%ld,%ld,%ld\r\n",
                (now - g_csv_t0),
                (long)PID_GetMeasL_x100(),
                (long)PID_GetMeasR_x100(),
                (long)(PID_GetMeasL_x100() - PID_GetMeasR_x100()));
        }
        return;   /* CSV 모드 중엔 사람용 MON 출력 안 함 */
    }

    if (!g_monitor_on) return;
    if ((now - g_last_monitor_tick) < 200) return;
    g_last_monitor_tick = now;

    int32_t setp = PID_GetSetpoint_x100();
    int32_t mL = PID_GetMeasL_x100();
    int32_t mR = PID_GetMeasR_x100();
    int32_t eL = PID_GetErrorL_x100();
    int32_t eR = PID_GetErrorR_x100();
    int32_t oL = PID_GetOutputL_x100();
    int32_t oR = PID_GetOutputR_x100();

    DBG_Printf("[MON] tgt=%ld.%02ld | "
               "L:cur=%ld.%02ld err=%ld.%02ld out=%ld.%02ld | "
               "R:cur=%ld.%02ld err=%ld.%02ld out=%ld.%02ld\r\n",
        setp/100, labs(setp)%100,
        mL/100, labs(mL)%100, eL/100, labs(eL)%100, oL/100, labs(oL)%100,
        mR/100, labs(mR)%100, eR/100, labs(eR)%100, oR/100, labs(oR)%100);
}


static void print_help(void)
{
    DBG_Printf("\r\n--- Commands ---\r\n");
    DBG_Printf("  e          : Enable all motors\r\n");
    DBG_Printf("  d          : Disable all motors\r\n");
    DBG_Printf("  s          : Stop all motors (also disables PID)\r\n");
    DBG_Printf("  lf <duty>  : Left motor  Forward (0-%d%%)\r\n", MOTOR_DUTY_LIMIT);
    DBG_Printf("  lr <duty>  : Left motor  Reverse (0-%d%%)\r\n", MOTOR_DUTY_LIMIT);
    DBG_Printf("  rf <duty>  : Right motor Forward (0-%d%%)\r\n", MOTOR_DUTY_LIMIT);
    DBG_Printf("  rr <duty>  : Right motor Reverse (0-%d%%)\r\n", MOTOR_DUTY_LIMIT);
    DBG_Printf("  bf <duty>  : Both  motors Forward\r\n");
    DBG_Printf("  br <duty>  : Both  motors Reverse\r\n");
    DBG_Printf("  enc        : Read encoder counts (L/R)\r\n");
    DBG_Printf("  encr       : Reset encoder counters\r\n");
    DBG_Printf("  spinLF <d> <ms> / spinLR / spinRF / spinRR\r\n");
    DBG_Printf("  test       : Auto test sequence\r\n");
    DBG_Printf("--- Steering PID ---\r\n");
    DBG_Printf("  setzero            : Set current pos as 0 deg\r\n");
    DBG_Printf("  steer <deg*10>     : Steer BOTH (-%d~+%d deg), e.g. 'steer 300'=30.0deg\r\n",
               (int)ANGLE_LIMIT_DEG, (int)ANGLE_LIMIT_DEG);
    DBG_Printf("  steer l <deg*10>   : Steer LEFT only  (right side held)\r\n");
    DBG_Printf("  steer r <deg*10>   : Steer RIGHT only (left side held)\r\n");
    DBG_Printf("  stop               : Disable PID, stop motors\r\n");
    DBG_Printf("  getpos             : Show current angle (L/R)\r\n");
    DBG_Printf("  pidset <Kp*100> <Ki*100> <Kd*100>\r\n");
    DBG_Printf("                     : Set PID gains (x100 int)\r\n");
    DBG_Printf("                       e.g. 'pidset 500 50 10' = 5.0/0.5/0.1\r\n");
    DBG_Printf("  pidget             : Show current PID gains\r\n");
    DBG_Printf("  status             : Full PID status snapshot\r\n");
    DBG_Printf("  mon                : Toggle periodic monitor\r\n");
    DBG_Printf("--- Misc ---\r\n");
    DBG_Printf("  csv           : Toggle 20ms CSV log\r\n");
    DBG_Printf("  pidsetlr ...  : Set L/R gains separately (x100)\r\n");
    DBG_Printf("  ksync <x100>  : Set sync gain\r\n");
    DBG_Printf("  can           : Show CAN RX status (count/target/road/risk/link)\r\n");
    DBG_Printf("  h or ?     : Show this help\r\n");
    DBG_Printf("\r\n");
}

static uint8_t parse_duty(const char *s)
{
    int v = atoi(s);
    if (v < 0)   v = 0;
    if (v > 100) v = 100;
    return (uint8_t)v;
}

static void run_test_sequence(void)
{
    const uint8_t duty = 30;
    DBG_Printf("\r\n[TEST] Starting auto sequence (duty=%d%%)\r\n", duty);
    Motor_EnableAll(); HAL_Delay(200);

    DBG_Printf("[TEST] LEFT  forward 2s\r\n");
    Motor_SetSpeed(MOTOR_LEFT, MOTOR_DIR_FORWARD, duty); HAL_Delay(2000);
    Motor_Stop(MOTOR_LEFT); HAL_Delay(500);

    DBG_Printf("[TEST] LEFT  reverse 2s\r\n");
    Motor_SetSpeed(MOTOR_LEFT, MOTOR_DIR_REVERSE, duty); HAL_Delay(2000);
    Motor_Stop(MOTOR_LEFT); HAL_Delay(500);

    DBG_Printf("[TEST] RIGHT forward 2s\r\n");
    Motor_SetSpeed(MOTOR_RIGHT, MOTOR_DIR_FORWARD, duty); HAL_Delay(2000);
    Motor_Stop(MOTOR_RIGHT); HAL_Delay(500);

    DBG_Printf("[TEST] RIGHT reverse 2s\r\n");
    Motor_SetSpeed(MOTOR_RIGHT, MOTOR_DIR_REVERSE, duty); HAL_Delay(2000);
    Motor_Stop(MOTOR_RIGHT);

    DBG_Printf("[TEST] Done.\r\n");
}

static void process_command(const char *cmd)
{
    DBG_Printf("\r\n");

    /* === Single-letter / simple === */
    if (strcmp(cmd, "h") == 0 || strcmp(cmd, "?") == 0) { print_help(); return; }
    if (strcmp(cmd, "e") == 0)   { Motor_EnableAll();  DBG_Printf("[OK] Motors ENABLED\r\n");  return; }
    if (strcmp(cmd, "d") == 0)   { PID_Enable(false); Motor_DisableAll(); DBG_Printf("[OK] Motors DISABLED\r\n"); return; }
    if (strcmp(cmd, "s") == 0)   { PID_Enable(false); Motor_StopAll(); DBG_Printf("[OK] STOPPED (PID off)\r\n");  return; }

    if (strcmp(cmd, "enc") == 0) {
        int32_t left_cnt  = (int32_t)__HAL_TIM_GET_COUNTER(&htim5);
        int32_t right_cnt = (int32_t)__HAL_TIM_GET_COUNTER(&htim2);
        DBG_Printf("[ENC] L=%ld  R=%ld\r\n", left_cnt, right_cnt);
        return;
    }
    if (strcmp(cmd, "encr") == 0) {
        __HAL_TIM_SET_COUNTER(&htim5, 0);
        __HAL_TIM_SET_COUNTER(&htim2, 0);
        DBG_Printf("[OK] Encoder counters RESET\r\n");
        return;
    }
    if (strcmp(cmd, "test") == 0){ run_test_sequence(); return; }

    /* === Steering PID Commands === */
    if (strcmp(cmd, "setzero") == 0) {
        PID_SetZero();
        DBG_Printf("[OK] Zero point set (L=0, R=0 deg)\r\n");
        return;
    }
    if (strcmp(cmd, "stop") == 0) {
        PID_Enable(false);
        Motor_StopAll();
        DBG_Printf("[OK] PID disabled, motors stopped\r\n");
        return;
    }
    if (strcmp(cmd, "getpos") == 0) {
        int32_t mL = PID_GetMeasL_x100();
        int32_t mR = PID_GetMeasR_x100();
        DBG_Printf("[POS] L=%ld.%02ld deg | R=%ld.%02ld deg\r\n",
                   mL/100, abs(mL)%100, mR/100, abs(mR)%100);
        return;
    }
    if (strncmp(cmd, "steer", 5) == 0) {
        char side;
        int target_x10;

        /* --- steer l <deg*10> / steer r <deg*10> : 한쪽만 조향 --- */
        if (sscanf(cmd, "steer %c %d", &side, &target_x10) == 2 &&
            (side == 'l' || side == 'L' || side == 'r' || side == 'R')) {

            if (target_x10 >  ANGLE_LIMIT_X10) target_x10 =  ANGLE_LIMIT_X10;  /* ±ANGLE_LIMIT_DEG */
            if (target_x10 < -ANGLE_LIMIT_X10) target_x10 = -ANGLE_LIMIT_X10;

            float target_deg = (float)target_x10 / 10.0f;
            Motor_ID_t id = (side == 'l' || side == 'L') ? MOTOR_LEFT : MOTOR_RIGHT;

            PID_SetTargetSingle(id, target_deg);
            PID_Enable(true);

            DBG_Printf("[STEER %s] Target=%d.%d deg (other side held), PID enabled\r\n",
                       (id == MOTOR_LEFT) ? "L" : "R",
                       target_x10/10, abs(target_x10)%10);
            return;
        }

        /* --- steer <deg*10> : 양쪽 동시 조향 --- */
        if (sscanf(cmd, "steer %d", &target_x10) == 1) {
            /* 조향 리미트: main.h의 ANGLE_LIMIT_DEG에서 파생 */
            if (target_x10 >  ANGLE_LIMIT_X10) target_x10 =  ANGLE_LIMIT_X10;
            if (target_x10 < -ANGLE_LIMIT_X10) target_x10 = -ANGLE_LIMIT_X10;

            float target_deg = (float)target_x10 / 10.0f;
            PID_SetTarget(target_deg);
            PID_Enable(true);

            DBG_Printf("[STEER] Target=%d.%d deg (both), PID enabled\r\n",
                       target_x10/10, abs(target_x10)%10);
        } else {
            DBG_Printf("[ERR] Usage: steer <deg*10> | steer l <deg*10> | steer r <deg*10>\r\n");
            DBG_Printf("      e.g. 'steer 300'=both 30.0deg, 'steer l 300'=left only\r\n");
        }
        return;
    }
    if (strncmp(cmd, "pidset", 6) == 0) {
        int kp_x100, ki_x100, kd_x100;
        if (sscanf(cmd, "pidset %d %d %d", &kp_x100, &ki_x100, &kd_x100) == 3) {
            PID_SetGains(kp_x100/100.0f, ki_x100/100.0f, kd_x100/100.0f);
            DBG_Printf("[OK] PID Kp=%d.%02d Ki=%d.%02d Kd=%d.%02d\r\n",
                       kp_x100/100, abs(kp_x100)%100,
                       ki_x100/100, abs(ki_x100)%100,
                       kd_x100/100, abs(kd_x100)%100);
        } else {
            DBG_Printf("[ERR] Usage: pidset <Kp*100> <Ki*100> <Kd*100>\r\n");
        }
        return;
    }

    /* ===== 진단/로그 ===== */
    if (strcmp(cmd, "can") == 0) {
        int32_t t = CAN_GetLastTargetX10();
        DBG_Printf("[CAN] rx=%lu  last_target=%ld.%01ld deg  road=%u risk=%u  link=%s\r\n",
                   (unsigned long)CAN_GetRxCount(),
                   (long)(t/10), (long)(labs(t)%10),
                   (unsigned)CAN_GetLastRoad(), (unsigned)CAN_GetLastRisk(),
                   CAN_IsLinkAlive(100) ? "ALIVE" : "DEAD");
        return;
    }
    if (strcmp(cmd, "csv") == 0) {                   /* 20ms CSV 토글 */
        g_csv_on = !g_csv_on;
        g_csv_t0 = HAL_GetTick();
        DBG_Printf("# CSV %s : time_ms,posL_x100,posR_x100,syncErr_x100\r\n",
                   g_csv_on ? "ON" : "OFF");
        return;
    }

    /* ===== 모터별 게인 / 동기 게인 ===== */
    if (strncmp(cmd, "pidsetlr ", 9) == 0) {
        int a,b,c,d,e,f;
        if (sscanf(cmd+9,"%d %d %d %d %d %d",&a,&b,&c,&d,&e,&f)==6){
            PID_SetGainsLR(a/100.0f,b/100.0f,c/100.0f, d/100.0f,e/100.0f,f/100.0f);
            DBG_Printf("[OK] L=%d/%d/%d R=%d/%d/%d (x100)\r\n",a,b,c,d,e,f);
        } else {
            DBG_Printf("[ERR] usage: pidsetlr KpL KiL KdL KpR KiR KdR\r\n");
        }
        return;
    }
    if (strncmp(cmd, "ksync ", 6) == 0) {
        int v = atoi(cmd+6);
        PID_SetKsync(v/100.0f);
        DBG_Printf("[OK] Ksync=%d.%02d\r\n", v/100, abs(v)%100);
        return;
    }

    if (strcmp(cmd, "pidget") == 0) {
        float Kp, Ki, Kd;
        PID_GetGains(&Kp, &Ki, &Kd);
        int32_t kp_x100 = (int32_t)(Kp * 100.0f);
        int32_t ki_x100 = (int32_t)(Ki * 100.0f);
        int32_t kd_x100 = (int32_t)(Kd * 100.0f);
        DBG_Printf("[PID] Kp=%ld.%02ld Ki=%ld.%02ld Kd=%ld.%02ld\r\n",
                   kp_x100/100, abs(kp_x100)%100,
                   ki_x100/100, abs(ki_x100)%100,
                   kd_x100/100, abs(kd_x100)%100);
        return;
    }
    if (strcmp(cmd, "status") == 0) {
        int32_t setp = PID_GetSetpoint_x100();
        int32_t mL = PID_GetMeasL_x100(), mR = PID_GetMeasR_x100();
        int32_t eL = PID_GetErrorL_x100(), eR = PID_GetErrorR_x100();
        int32_t oL = PID_GetOutputL_x100(), oR = PID_GetOutputR_x100();
        DBG_Printf("[STATUS] PID=%s  Target=%ld.%02ld deg\r\n",
                   PID_IsEnabled() ? "ON" : "OFF",
                   setp/100, abs(setp)%100);
        DBG_Printf("  L: cur=%ld.%02ld  err=%ld.%02ld  out=%ld.%02ld%%\r\n",
                   mL/100, abs(mL)%100, eL/100, abs(eL)%100, oL/100, abs(oL)%100);
        DBG_Printf("  R: cur=%ld.%02ld  err=%ld.%02ld  out=%ld.%02ld%%\r\n",
                   mR/100, abs(mR)%100, eR/100, abs(eR)%100, oR/100, abs(oR)%100);
        return;
    }
    if (strcmp(cmd, "mon") == 0) {
        g_monitor_on = !g_monitor_on;
        DBG_Printf("[OK] Monitor %s\r\n", g_monitor_on ? "ON (200ms)" : "OFF");
        return;
    }
    /* === minduty <L*10> <R*10>  e.g. "minduty 120 150" => L=12.0%, R=15.0% === */
    if (strncmp(cmd, "minduty", 7) == 0) {
        int l_x10, r_x10;
        if (sscanf(cmd, "minduty %d %d", &l_x10, &r_x10) == 2) {
            float L = (float)l_x10 / 10.0f;
            float R = (float)r_x10 / 10.0f;
            PID_SetMinDuty(L, R);

            float cL, cR;
            PID_GetMinDuty(&cL, &cR);
            int cL_x10 = (int)(cL * 10.0f);
            int cR_x10 = (int)(cR * 10.0f);
            DBG_Printf("[OK] MinDuty L=%d.%d R=%d.%d (percent)\r\n",
                       cL_x10/10, abs(cL_x10)%10,
                       cR_x10/10, abs(cR_x10)%10);
        } else {
            DBG_Printf("[ERR] Usage: minduty <L*10> <R*10>\r\n");
            DBG_Printf("      e.g. 'minduty 120 150' => L=12.0%%, R=15.0%%\r\n");
        }
        return;
    }

    /* === deadband <deg*100>  e.g. "deadband 30" => 0.30 deg === */
    if (strncmp(cmd, "deadband", 8) == 0) {
        int db_x100;
        if (sscanf(cmd, "deadband %d", &db_x100) == 1) {
            float db = (float)db_x100 / 100.0f;
            PID_SetDeadband(db);

            int cur_x100 = (int)(PID_GetDeadband() * 100.0f);
            DBG_Printf("[OK] Deadband=%d.%02d deg\r\n",
                       cur_x100/100, abs(cur_x100)%100);
        } else {
            DBG_Printf("[ERR] Usage: deadband <deg*100>\r\n");
            DBG_Printf("      e.g. 'deadband 30' => 0.30 deg, 'deadband 50' => 0.50 deg\r\n");
        }
        return;
    }

    /* === params === */
    if (strcmp(cmd, "params") == 0) {
        float kp, ki, kd, mL, mR;
        PID_GetGains(&kp, &ki, &kd);
        PID_GetMinDuty(&mL, &mR);

        int kp_x100 = (int)(kp * 100.0f);
        int ki_x100 = (int)(ki * 100.0f);
        int kd_x100 = (int)(kd * 100.0f);
        int mL_x10  = (int)(mL * 10.0f);
        int mR_x10  = (int)(mR * 10.0f);
        int db_x100 = (int)(PID_GetDeadband() * 100.0f);

        DBG_Printf("[PARAMS]\r\n");
        DBG_Printf("  Gains   : Kp=%d.%02d Ki=%d.%02d Kd=%d.%02d\r\n",
                   kp_x100/100, abs(kp_x100)%100,
                   ki_x100/100, abs(ki_x100)%100,
                   kd_x100/100, abs(kd_x100)%100);
        DBG_Printf("  MinDuty : L=%d.%d R=%d.%d (percent)\r\n",
                   mL_x10/10, abs(mL_x10)%10,
                   mR_x10/10, abs(mR_x10)%10);
        DBG_Printf("  Deadband: %d.%02d deg\r\n",
                   db_x100/100, abs(db_x100)%100);
        return;
    }
    /* === spinXX <duty> <ms> === */
    if (strncmp(cmd, "spin", 4) == 0 && strlen(cmd) >= 8 && cmd[6] == ' ') {
        char side = cmd[4], dir = cmd[5];
        if ((side != 'L' && side != 'R') || (dir != 'F' && dir != 'R')) {
            DBG_Printf("[ERR] Usage: spinLF/spinLR/spinRF/spinRR <duty> <ms>\r\n");
            return;
        }
        int duty, ms;
        if (sscanf(&cmd[7], "%d %d", &duty, &ms) != 2) {
            DBG_Printf("[ERR] Usage: spin<L|R><F|R> <duty> <ms>\r\n");
            return;
        }
        if (duty < 0) duty = 0;
        if (duty > MOTOR_DUTY_LIMIT) duty = MOTOR_DUTY_LIMIT;
        if (ms < 0) ms = 0;
        if (ms > 10000) ms = 10000;

        /* Spin commands ignore PID; ensure PID is off */
        PID_Enable(false);

        __HAL_TIM_SET_COUNTER(&htim5, 0);
        __HAL_TIM_SET_COUNTER(&htim2, 0);

        Motor_EnableAll(); HAL_Delay(50);

        Motor_ID_t  m  = (side == 'L') ? MOTOR_LEFT : MOTOR_RIGHT;
        Motor_Dir_t md = (dir == 'F')  ? MOTOR_DIR_FORWARD : MOTOR_DIR_REVERSE;
        Motor_SetSpeed(m, md, (uint8_t)duty);
        HAL_Delay((uint32_t)ms);
        Motor_StopAll();
        HAL_Delay(500);

        int32_t l = (int32_t)__HAL_TIM_GET_COUNTER(&htim5);
        int32_t r = (int32_t)__HAL_TIM_GET_COUNTER(&htim2);
        DBG_Printf("[SPIN %c%c] duty=%d%%, time=%dms -> L=%ld, R=%ld\r\n",
                   side, dir, duty, ms, l, r);
        return;
    }

    /* === Two-letter duty commands === */
    if (strlen(cmd) >= 3 && cmd[2] == ' ') {
        /* Manual duty commands disable PID first */
        uint8_t duty = parse_duty(&cmd[3]);

        if      (strncmp(cmd, "lf", 2) == 0) { PID_Enable(false); Motor_SetSpeed(MOTOR_LEFT,  MOTOR_DIR_FORWARD, duty); DBG_Printf("[OK] LEFT  FWD %d%%\r\n", duty); return; }
        else if (strncmp(cmd, "lr", 2) == 0) { PID_Enable(false); Motor_SetSpeed(MOTOR_LEFT,  MOTOR_DIR_REVERSE, duty); DBG_Printf("[OK] LEFT  REV %d%%\r\n", duty); return; }
        else if (strncmp(cmd, "rf", 2) == 0) { PID_Enable(false); Motor_SetSpeed(MOTOR_RIGHT, MOTOR_DIR_FORWARD, duty); DBG_Printf("[OK] RIGHT FWD %d%%\r\n", duty); return; }
        else if (strncmp(cmd, "rr", 2) == 0) { PID_Enable(false); Motor_SetSpeed(MOTOR_RIGHT, MOTOR_DIR_REVERSE, duty); DBG_Printf("[OK] RIGHT REV %d%%\r\n", duty); return; }
        else if (strncmp(cmd, "bf", 2) == 0) { PID_Enable(false); Motor_SetSpeed(MOTOR_LEFT, MOTOR_DIR_FORWARD, duty); Motor_SetSpeed(MOTOR_RIGHT, MOTOR_DIR_FORWARD, duty); DBG_Printf("[OK] BOTH FWD %d%%\r\n", duty); return; }
        else if (strncmp(cmd, "br", 2) == 0) { PID_Enable(false); Motor_SetSpeed(MOTOR_LEFT, MOTOR_DIR_REVERSE, duty); Motor_SetSpeed(MOTOR_RIGHT, MOTOR_DIR_REVERSE, duty); DBG_Printf("[OK] BOTH REV %d%%\r\n", duty); return; }
    }

    DBG_Printf("[ERR] Unknown command: '%s'  (type 'h' for help)\r\n", cmd);
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
