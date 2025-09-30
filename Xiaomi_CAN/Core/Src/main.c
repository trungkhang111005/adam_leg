/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
#include "math.h"
#include "bno055.h"
#include "can.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */



/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define L1 210
#define L2 150
#define ANGLE_FB_MIN atan2(sqrt(pow(L1, 2)- pow(L2,2)), L2)
#define ANGLE_FB_MIN_OFFSET M_PI/28
#define TIM2_FREQ 1000
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
CAN_HandleTypeDef hcan1;
CAN_HandleTypeDef hcan2;

TIM_HandleTypeDef htim2;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
volatile uint32_t g_tick = 0;   // <-- the one and only definition
volatile State state = INIT;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_CAN2_Init(void);
static void MX_CAN1_Init(void);
static void MX_TIM2_Init(void);
/* USER CODE BEGIN PFP */



/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
  if (htim->Instance == TIM2) {
    g_tick++;

  }
}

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
  CAN_SetSplit();     // <— set split first
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART2_UART_Init();
  MX_CAN2_Init();
  MX_CAN1_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */
  // 3) Read Euler angles repeatedly
  HAL_TIM_Base_Start_IT(&htim2);
  float heading=0, roll=0, pitch=0;
  float knee_angle = 0, la =0,lb = 0, theta = 0;
  float fb_r_rad = 0, fb_r_deg = 0;
  static float vesc_angle_offset = 0, current_knee_angle = 0;
  int fb_sign = 0;
  uint8_t raw[6];
  if (bno_to_ndof(&huart2) != HAL_OK) {
      while (1) { HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5); HAL_Delay(500); }
    }

 cybergear_set_zero(HOST_ID, CYBER_ID);
  cybergear_enable(HOST_ID, CYBER_ID);
  UnifiedFeedback fb = {0};
  while(fb.src != FB_SRC_VESC)
  {
	  can_read_unified_feedback(&fb, 5);
  }
  vesc_angle_offset = fb.vesc_encoder_raw / 50;
  uint8_t g_t0 = g_tick;
  Traj vesc_init = {0};
  while (state == INIT)
	  {
	  vesc_init = vesc_sine_track(0.0f, 90.0f, 2.0f, g_t0);
	  vesc_mit(VESC_ID, vesc_init.angle_deg + vesc_angle_offset, vesc_init.speed_rpm, 0.02, 0.00015);
	  }
  	  vesc_mit(VESC_ID, vesc_init.angle_deg + vesc_angle_offset, vesc_init.speed_rpm, 0.02, 0.00015);



  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
  	  while (fabs(pitch) < 70.0)
	  {
			  if (bno_read_retry( BNO_EUL_H_LSB, 6, raw, 2) == HAL_OK) {
					int16_t H = (int16_t)((raw[1]<<8)|raw[0]);
					int16_t R = (int16_t)((raw[3]<<8)|raw[2]);
					int16_t P = (int16_t)((raw[5]<<8)|raw[4]);
					heading = H / 16.0f;
					roll    = R / 16.0f;
					pitch   = P / 16.0f;

					// success indicator
					HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5);
				  }

				cybergear_operation_with_fb(CYBER_ID,  0.0, 0.0, 0.0, 0.2, pitch/20.0, &fb, 5);
				fb_r_rad = fmodf(fb.angle_rad, 2*M_PI);
				fb_r_deg = fmodf(fb.angle_deg, 360.0f);

				if (fb_r_rad < 0.0f)
					{
					fb_r_rad *= -1.0f;
					fb_r_deg *= -1.0f;
					fb_sign = -1;
					}
				else fb_sign = 1;
     				if (fb_r_rad > (ANGLE_FB_MIN + ANGLE_FB_MIN_OFFSET) && fb_r_rad < (M_PI - ANGLE_FB_MIN - ANGLE_FB_MIN_OFFSET ))
				{


				la = cos(fb_r_rad)*L1;
				lb = sqrt(pow(L2,2)-pow(la,2));
				theta = atan2( lb , la);
				if (fb_sign <0)
					knee_angle = 180.0 + (fb_r_deg + (theta *180.0/M_PI));
				else
					knee_angle = 180.0 - (fb_r_deg + (theta *180.0/M_PI));

				vesc_mit(VESC_ID, fmodf(knee_angle + vesc_angle_offset,360.0f), 0, 0.02, 0.00015);
				}

     				else if (fb_r_deg >8.0)
     				{
     					if (fb_sign <0)
     					{
     						if (fb_r_deg >8.0 && (fb_r_rad < ANGLE_FB_MIN + ANGLE_FB_MIN_OFFSET))
     										knee_angle = 180.0 + (ANGLE_FB_MIN + ANGLE_FB_MIN_OFFSET + theta) *180.0/M_PI;
     						else if(fb_r_deg < 172.0 && (fb_r_rad > M_PI - ANGLE_FB_MIN - ANGLE_FB_MIN_OFFSET ) )
     								knee_angle = 180.0 + (M_PI - ANGLE_FB_MIN - ANGLE_FB_MIN_OFFSET + theta) *180.0/M_PI;
     					}
     						else
     						{
     							if (fb_r_deg >8.0 && (fb_r_rad < ANGLE_FB_MIN + ANGLE_FB_MIN_OFFSET))
     							     										knee_angle = 180.0 - (ANGLE_FB_MIN + ANGLE_FB_MIN_OFFSET + theta) *180.0/M_PI;
     							     						else if(fb_r_deg < 172.0 && (fb_r_rad > M_PI - ANGLE_FB_MIN - ANGLE_FB_MIN_OFFSET ) )
     							     								knee_angle = 180.0 - (M_PI - ANGLE_FB_MIN - ANGLE_FB_MIN_OFFSET + theta) *180.0/M_PI;
     							     					}
     					current_knee_angle = fmodf(knee_angle + vesc_angle_offset,360.0f);
     					vesc_mit(VESC_ID, current_knee_angle, 0, 0.01, 0.00015);
     					}


	  }
	  cybergear_clear_fault(HOST_ID, CYBER_ID);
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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 16;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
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
  hcan1.Init.Prescaler = 29;
  hcan1.Init.Mode = CAN_MODE_NORMAL;
  hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan1.Init.TimeSeg1 = CAN_BS1_1TQ;
  hcan1.Init.TimeSeg2 = CAN_BS2_1TQ;
  hcan1.Init.TimeTriggeredMode = DISABLE;
  hcan1.Init.AutoBusOff = DISABLE;
  hcan1.Init.AutoWakeUp = DISABLE;
  hcan1.Init.AutoRetransmission = DISABLE;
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
  * @brief CAN2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_CAN2_Init(void)
{

  /* USER CODE BEGIN CAN2_Init 0 */

  /* USER CODE END CAN2_Init 0 */

  /* USER CODE BEGIN CAN2_Init 1 */

  /* USER CODE END CAN2_Init 1 */
  hcan2.Instance = CAN2;
  hcan2.Init.Prescaler = 3;
  hcan2.Init.Mode = CAN_MODE_NORMAL;
  hcan2.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan2.Init.TimeSeg1 = CAN_BS1_11TQ;
  hcan2.Init.TimeSeg2 = CAN_BS2_2TQ;
  hcan2.Init.TimeTriggeredMode = DISABLE;
  hcan2.Init.AutoBusOff = DISABLE;
  hcan2.Init.AutoWakeUp = DISABLE;
  hcan2.Init.AutoRetransmission = DISABLE;
  hcan2.Init.ReceiveFifoLocked = DISABLE;
  hcan2.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN2_Init 2 */

  //CAN_AddFeedbackFilter_Type2_Motor(14, 106, 9);
  //CAN_AddFeedbackFilter_Type2_Motor(15, 106, 16);
  //CAN_AddFeedbackFilter_Type2_Motor(16, 106, 27);
  //CAN_AddFeedbackFilter_Type2_Motor(17, 106, 58);
  //CAN_AddFeedbackFilter_Type2_Motor(18, 106, 14);
  //CAN_AddFeedbackFilter_Type2_Motor(19, 106, 15);
  CAN_AddFeedbackFilter_Type2_Motor(20, 106, 17);
  CAN_AddFeedbackFilter_Type2_Motor(18, 110, 127);

   HAL_CAN_Start(&hcan2);
   HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_BUSOFF | CAN_IT_ERROR);
  /* USER CODE END CAN2_Init 2 */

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

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 83;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 999;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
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
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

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
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, LD2_Pin|CAN1_S_Pin|CAN2_S_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : LD2_Pin CAN1_S_Pin CAN2_S_Pin */
  GPIO_InitStruct.Pin = LD2_Pin|CAN1_S_Pin|CAN2_S_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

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

#ifdef  USE_FULL_ASSERT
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
