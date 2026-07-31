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
#include <stdio.h>
#include <string.h>
#include <math.h>

#include "ICM42670.h"
#include "soft_spi.h"
#include "MadgwickAHRS.h"
#include "lpf.h"
#include "imu_comm.h"
#include "cfg_flash.h"
#include "calculator.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define M_PI 3.1415929
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
TIM_HandleTypeDef htim10;
TIM_HandleTypeDef htim11;
TIM_HandleTypeDef htim12;
TIM_HandleTypeDef htim13;
TIM_HandleTypeDef htim14;

UART_HandleTypeDef huart1;

PCD_HandleTypeDef hpcd_USB_OTG_FS;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USB_OTG_FS_PCD_Init(void);
static void MX_TIM14_Init(void);
static void MX_TIM13_Init(void);
static void MX_TIM12_Init(void);
static void MX_TIM10_Init(void);
static void MX_TIM11_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
icm42670_t icm[9];
uint8_t imu_address[9];
uint8_t imu_ok[9];

/* IMU DEVICE 0----------------------------------------------------------------*/
icm42670_config_t cfg0 = {
  .dev_idx = 0,
  .timeout_ms = 100,
  .accel_range = ICM42670_ACCEL_RANGE_16,
  .accel_odr = ICM42670_ACCEL_ODR_400,
  .accel_lpf = ICM42670_ACCEL_LPF_DISABLE,
  .gyro_range = ICM42670_GYRO_RANGE_2000,
  .gyro_odr = ICM42670_GYRO_ODR_400,
  .gyro_lpf = ICM42670_GYRO_LPF_DISABLE,
};

/* IMU DEVICE 1----------------------------------------------------------------*/
icm42670_config_t cfg1 = {
  .dev_idx = 1,
  .timeout_ms = 100,
  .accel_range = ICM42670_ACCEL_RANGE_16,
  .accel_odr = ICM42670_ACCEL_ODR_400,
  .accel_lpf = ICM42670_ACCEL_LPF_DISABLE,
  .gyro_range = ICM42670_GYRO_RANGE_2000,
  .gyro_odr = ICM42670_GYRO_ODR_400,
  .gyro_lpf = ICM42670_GYRO_LPF_DISABLE,
};

/* IMU DEVICE 2----------------------------------------------------------------*/
icm42670_config_t cfg2 = {
  .dev_idx = 2,
  .timeout_ms = 100,
  .accel_range = ICM42670_ACCEL_RANGE_16,
  .accel_odr = ICM42670_ACCEL_ODR_400,
  .accel_lpf = ICM42670_ACCEL_LPF_DISABLE,
  .gyro_range = ICM42670_GYRO_RANGE_2000,
  .gyro_odr = ICM42670_GYRO_ODR_400,
  .gyro_lpf = ICM42670_GYRO_LPF_DISABLE,
};

/* IMU DEVICE 3----------------------------------------------------------------*/
icm42670_config_t cfg3 = {
  .dev_idx = 3,
  .timeout_ms = 100,
  .accel_range = ICM42670_ACCEL_RANGE_16,
  .accel_odr = ICM42670_ACCEL_ODR_400,
  .accel_lpf = ICM42670_ACCEL_LPF_DISABLE,
  .gyro_range = ICM42670_GYRO_RANGE_2000,
  .gyro_odr = ICM42670_GYRO_ODR_400,
  .gyro_lpf = ICM42670_GYRO_LPF_DISABLE,
};

/* IMU DEVICE 4----------------------------------------------------------------*/
icm42670_config_t cfg4 = {
  .dev_idx = 4,
  .timeout_ms = 100,
  .accel_range = ICM42670_ACCEL_RANGE_16,
  .accel_odr = ICM42670_ACCEL_ODR_400,
  .accel_lpf = ICM42670_ACCEL_LPF_DISABLE,
  .gyro_range = ICM42670_GYRO_RANGE_2000,
  .gyro_odr = ICM42670_GYRO_ODR_400,
  .gyro_lpf = ICM42670_GYRO_LPF_DISABLE,
};

/* IMU DEVICE 5----------------------------------------------------------------*/
icm42670_config_t cfg5 = {
  .dev_idx = 5,
  .timeout_ms = 100,
  .accel_range = ICM42670_ACCEL_RANGE_16,
  .accel_odr = ICM42670_ACCEL_ODR_400,
  .accel_lpf = ICM42670_ACCEL_LPF_DISABLE,
  .gyro_range = ICM42670_GYRO_RANGE_2000,
  .gyro_odr = ICM42670_GYRO_ODR_400,
  .gyro_lpf = ICM42670_GYRO_LPF_DISABLE,
};

/* IMU DEVICE 6----------------------------------------------------------------*/
icm42670_config_t cfg6 = {
  .dev_idx = 6,
  .timeout_ms = 100,
  .accel_range = ICM42670_ACCEL_RANGE_16,
  .accel_odr = ICM42670_ACCEL_ODR_400,
  .accel_lpf = ICM42670_ACCEL_LPF_DISABLE,
  .gyro_range = ICM42670_GYRO_RANGE_2000,
  .gyro_odr = ICM42670_GYRO_ODR_400,
  .gyro_lpf = ICM42670_GYRO_LPF_DISABLE,
};

/* IMU DEVICE 7----------------------------------------------------------------*/
icm42670_config_t cfg7 = {
  .dev_idx = 7,
  .timeout_ms = 100,
  .accel_range = ICM42670_ACCEL_RANGE_16,
  .accel_odr = ICM42670_ACCEL_ODR_400,
  .accel_lpf = ICM42670_ACCEL_LPF_DISABLE,
  .gyro_range = ICM42670_GYRO_RANGE_2000,
  .gyro_odr = ICM42670_GYRO_ODR_400,
  .gyro_lpf = ICM42670_GYRO_LPF_DISABLE,
};

/* IMU DEVICE 8----------------------------------------------------------------*/
icm42670_config_t cfg8 = {
  .dev_idx = 8,
  .timeout_ms = 100,
  .accel_range = ICM42670_ACCEL_RANGE_16,
  .accel_odr = ICM42670_ACCEL_ODR_400,
  .accel_lpf = ICM42670_ACCEL_LPF_DISABLE,
  .gyro_range = ICM42670_GYRO_RANGE_2000,
  .gyro_odr = ICM42670_GYRO_ODR_400,
  .gyro_lpf = ICM42670_GYRO_LPF_DISABLE,
};

void IMU_InitAll(void) {
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_4, 1);  //power on array imu
  HAL_Delay(100);

  softspi_cfg_t scfg = {
    .mode = SOFTSPI_MODE0,
    .miso_pull = GPIO_PULLUP,
    .msb_first = true
  };

  SoftSPI_Init(&scfg);

  HAL_Delay(50);
  imu_ok[0] = icm42670_init(&icm[0], &cfg0);
  HAL_Delay(50);
  imu_ok[1] = icm42670_init(&icm[1], &cfg1);
  HAL_Delay(50);
  imu_ok[2] = icm42670_init(&icm[2], &cfg2);
  HAL_Delay(50);
  imu_ok[3] = icm42670_init(&icm[3], &cfg3);
  HAL_Delay(50);
  imu_ok[4] = icm42670_init(&icm[4], &cfg4);
  HAL_Delay(50);
  imu_ok[5] = icm42670_init(&icm[5], &cfg5);
  HAL_Delay(50);
  imu_ok[6] = icm42670_init(&icm[6], &cfg6);
  HAL_Delay(50);
  imu_ok[7] = icm42670_init(&icm[7], &cfg7);
  HAL_Delay(50);
  imu_ok[8] = icm42670_init(&icm[8], &cfg8);
  HAL_Delay(50);

  HAL_TIM_Base_Start_IT(&htim12);
  HAL_TIM_Base_Start_IT(&htim13);
  HAL_TIM_PWM_Start(&htim14, TIM_CHANNEL_1);
  __HAL_TIM_SET_COMPARE(&htim14, TIM_CHANNEL_1, 100);
}

void check_imu(void) {
  uint8_t buf[64];

  for (int index = 0; index < 9; index++) {
    icm42670_read_whoami(&icm[index], &imu_address[index]);
    HAL_Delay(50);
    while (!(imu_address[index] == 0x67)) {
      icm42670_read_whoami(&icm[index], &imu_address[index]);
      HAL_Delay(50);
    }
  }
  HAL_Delay(100);
}

extern int16_t raw_acc[9][3], raw_gyro[9][3];
extern void filter_init_all(float alpha);
extern float g_angle;
extern float GYRO_OFFSET[9][3];
extern void IMU_SendEulerAveraged_UART(void);
extern uint8_t rx_byte;

int16_t off_xyz[3];
uint8_t mode = 0;

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
  if (GPIO_Pin == GPIO_PIN_0) {
    if (mode == 0) {
      mode = 1;
    }
  } else if (GPIO_Pin == GPIO_PIN_1) {
    if (mode == 1) {
      mode = 0;
    }
  }
}

extern float ax_f, ay_f, az_f;
extern float accel_value;

static volatile bool fault_latched = false;

void anti_collision(void)
{
    float th = accel_value;

    // XY magnitude (tùy scale: n?u ax_f/ay_f là raw 16-bit thì c?n scale dúng)
    float a_xy = sqrtf(ax_f * ax_f + ay_f * ay_f) / 4096.0f;

    if (a_xy <= th) {
        return;
    }

    // Stop motors
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_RESET);
    HAL_TIM_Base_Stop_IT(&htim10);
    HAL_TIM_Base_Stop_IT(&htim11);
    HAL_TIM_Base_Stop_IT(&htim12);
    HAL_TIM_Base_Stop_IT(&htim13);

    fault_latched = true;

    // Impact angle in XY
    float angle_rad = atan2f(ay_f, ax_f);             // [-pi, pi]
    float angle_deg = angle_rad * 180.0f / (float)M_PI;

    uint32_t lastBlink = 0;
    uint32_t lastMsg   = 0;

    while (1) {
        uint32_t now = HAL_GetTick();

        // Blink 1 Hz
        if (now - lastBlink >= 500) { // toggle m?i 500ms -> 1Hz nh?p nháy
            lastBlink = now;
            HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
            HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_14);
        }

        // UART message 1 Hz
        if (now - lastMsg >= 1000) {
            lastMsg = now;
            char msg[96];
            int n = snprintf(msg, sizeof(msg),
                             "ERR: COLLISION, Mag=%.2f, Angle=%.1f deg\r\n",
                             a_xy, angle_deg);
            if (n > 0) {
                HAL_UART_Transmit(&huart1, (uint8_t*)msg, (uint16_t)strlen(msg), 50);
            }
        }

        __WFI();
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

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART1_UART_Init();
  MX_USB_OTG_FS_PCD_Init();
  MX_TIM14_Init();
  MX_TIM13_Init();
  MX_TIM12_Init();
  MX_TIM10_Init();
  MX_TIM11_Init();
  /* USER CODE BEGIN 2 */

  IMU_InitAll();
  check_imu();
  filter_init_all(1);

  HAL_TIM_Base_Start_IT(&htim10);

  HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
  cfg_load();

  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0, 0);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, 1);

  mode = 1;

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1) {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    if (mode == 0) {
      IMU_SendEulerAveraged_UART();
    } else if (mode == 1) {
      IMU_SendData();
    }
		HAL_Delay(2);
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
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
  * @brief TIM10 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM10_Init(void)
{

  /* USER CODE BEGIN TIM10_Init 0 */

  /* USER CODE END TIM10_Init 0 */

  /* USER CODE BEGIN TIM10_Init 1 */

  /* USER CODE END TIM10_Init 1 */
  htim10.Instance = TIM10;
  htim10.Init.Prescaler = 100 - 1;
  htim10.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim10.Init.Period = 16800 - 1;
  htim10.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim10.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim10) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM10_Init 2 */

  /* USER CODE END TIM10_Init 2 */

}

/**
  * @brief TIM11 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM11_Init(void)
{

  /* USER CODE BEGIN TIM11_Init 0 */

  /* USER CODE END TIM11_Init 0 */

  /* USER CODE BEGIN TIM11_Init 1 */

  /* USER CODE END TIM11_Init 1 */
  htim11.Instance = TIM11;
  htim11.Init.Prescaler = 100 - 1;
  htim11.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim11.Init.Period = 16800 - 1;
  htim11.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim11.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim11) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM11_Init 2 */

  /* USER CODE END TIM11_Init 2 */

}

/**
  * @brief TIM12 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM12_Init(void)
{

  /* USER CODE BEGIN TIM12_Init 0 */

  /* USER CODE END TIM12_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};

  /* USER CODE BEGIN TIM12_Init 1 */

  /* USER CODE END TIM12_Init 1 */
  htim12.Instance = TIM12;
  htim12.Init.Prescaler = 420 - 1;
  htim12.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim12.Init.Period = 1000 - 1;
  htim12.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim12.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim12) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim12, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM12_Init 2 */

  /* USER CODE END TIM12_Init 2 */

}

/**
  * @brief TIM13 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM13_Init(void)
{

  /* USER CODE BEGIN TIM13_Init 0 */

  /* USER CODE END TIM13_Init 0 */

  /* USER CODE BEGIN TIM13_Init 1 */

  /* USER CODE END TIM13_Init 1 */
  htim13.Instance = TIM13;
  htim13.Init.Prescaler = 210 - 1;
  htim13.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim13.Init.Period = 1000 - 1;
  htim13.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim13.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim13) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM13_Init 2 */

  /* USER CODE END TIM13_Init 2 */

}

/**
  * @brief TIM14 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM14_Init(void)
{

  /* USER CODE BEGIN TIM14_Init 0 */

  /* USER CODE END TIM14_Init 0 */

  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM14_Init 1 */

  /* USER CODE END TIM14_Init 1 */
  htim14.Instance = TIM14;
  htim14.Init.Prescaler = 210 - 1;
  htim14.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim14.Init.Period = 1000 - 1;
  htim14.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim14.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim14) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim14) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim14, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM14_Init 2 */

  /* USER CODE END TIM14_Init 2 */
  HAL_TIM_MspPostInit(&htim14);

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
  huart1.Init.BaudRate = 921600;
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
  * @brief USB_OTG_FS Initialization Function
  * @param None
  * @retval None
  */
static void MX_USB_OTG_FS_PCD_Init(void)
{

  /* USER CODE BEGIN USB_OTG_FS_Init 0 */

  /* USER CODE END USB_OTG_FS_Init 0 */

  /* USER CODE BEGIN USB_OTG_FS_Init 1 */

  /* USER CODE END USB_OTG_FS_Init 1 */
  hpcd_USB_OTG_FS.Instance = USB_OTG_FS;
  hpcd_USB_OTG_FS.Init.dev_endpoints = 4;
  hpcd_USB_OTG_FS.Init.speed = PCD_SPEED_FULL;
  hpcd_USB_OTG_FS.Init.dma_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.phy_itface = PCD_PHY_EMBEDDED;
  hpcd_USB_OTG_FS.Init.Sof_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.low_power_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.lpm_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.vbus_sensing_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.use_dedicated_ep1 = DISABLE;
  if (HAL_PCD_Init(&hpcd_USB_OTG_FS) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USB_OTG_FS_Init 2 */

  /* USER CODE END USB_OTG_FS_Init 2 */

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
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13|GPIO_PIN_14|EN_IMU_Pin|CS_9_Pin
                          |CS_7_Pin|CS_8_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_2|GPIO_PIN_3
                          |MISO_COM_Pin|CLK_COM_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, CS_3_Pin|CS_2_Pin|CS_1_Pin|CS_5_Pin
                          |CS_6_Pin|CS_4_Pin|GPIO_PIN_6|GPIO_PIN_7
                          |GPIO_PIN_8|GPIO_PIN_9, GPIO_PIN_RESET);

  /*Configure GPIO pins : PC13 PC14 EN_IMU_Pin */
  GPIO_InitStruct.Pin = GPIO_PIN_13|GPIO_PIN_14|EN_IMU_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : PC0 PC1 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : PA0 PA1 PA2 PA3 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_2|GPIO_PIN_3;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : MISO_COM_Pin CLK_COM_Pin */
  GPIO_InitStruct.Pin = MISO_COM_Pin|CLK_COM_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : MOSI_COM_Pin */
  GPIO_InitStruct.Pin = MOSI_COM_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(MOSI_COM_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : CS_3_Pin CS_2_Pin CS_1_Pin CS_5_Pin
                           CS_6_Pin CS_4_Pin */
  GPIO_InitStruct.Pin = CS_3_Pin|CS_2_Pin|CS_1_Pin|CS_5_Pin
                          |CS_6_Pin|CS_4_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : CS_9_Pin CS_7_Pin CS_8_Pin */
  GPIO_InitStruct.Pin = CS_9_Pin|CS_7_Pin|CS_8_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : PB6 PB7 PB8 PB9 */
  GPIO_InitStruct.Pin = GPIO_PIN_6|GPIO_PIN_7|GPIO_PIN_8|GPIO_PIN_9;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI0_IRQn);

  HAL_NVIC_SetPriority(EXTI1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI1_IRQn);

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
  while (1) {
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
