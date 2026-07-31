/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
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
#define MISO_COM_Pin GPIO_PIN_4
#define MISO_COM_GPIO_Port GPIOA
#define MOSI_COM_Pin GPIO_PIN_5
#define MOSI_COM_GPIO_Port GPIOA
#define CLK_COM_Pin GPIO_PIN_6
#define CLK_COM_GPIO_Port GPIOA
#define FSYN_COM_Pin GPIO_PIN_7
#define FSYN_COM_GPIO_Port GPIOA
#define EN_IMU_Pin GPIO_PIN_4
#define EN_IMU_GPIO_Port GPIOC
#define CS_3_Pin GPIO_PIN_10
#define CS_3_GPIO_Port GPIOB
#define CS_2_Pin GPIO_PIN_11
#define CS_2_GPIO_Port GPIOB
#define CS_1_Pin GPIO_PIN_12
#define CS_1_GPIO_Port GPIOB
#define CS_5_Pin GPIO_PIN_13
#define CS_5_GPIO_Port GPIOB
#define CS_6_Pin GPIO_PIN_14
#define CS_6_GPIO_Port GPIOB
#define CS_4_Pin GPIO_PIN_15
#define CS_4_GPIO_Port GPIOB
#define CS_9_Pin GPIO_PIN_7
#define CS_9_GPIO_Port GPIOC
#define CS_7_Pin GPIO_PIN_8
#define CS_7_GPIO_Port GPIOC
#define CS_8_Pin GPIO_PIN_9
#define CS_8_GPIO_Port GPIOC

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
