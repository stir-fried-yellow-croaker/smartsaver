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
#include <stdio.h>
#include <string.h>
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

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define Servo_1_Pin GPIO_PIN_5
#define Servo_1_GPIO_Port GPIOE
#define Servo_2_Pin GPIO_PIN_6
#define Servo_2_GPIO_Port GPIOE
#define DIN_2_Pin GPIO_PIN_2
#define DIN_2_GPIO_Port GPIOF
#define DIN_1_Pin GPIO_PIN_4
#define DIN_1_GPIO_Port GPIOF
#define CIN_2_Pin GPIO_PIN_5
#define CIN_2_GPIO_Port GPIOF
#define CIN_1_Pin GPIO_PIN_6
#define CIN_1_GPIO_Port GPIOF
#define AIN_2_Pin GPIO_PIN_8
#define AIN_2_GPIO_Port GPIOF
#define AIN_1_Pin GPIO_PIN_10
#define AIN_1_GPIO_Port GPIOF
#define BIN_2_Pin GPIO_PIN_2
#define BIN_2_GPIO_Port GPIOC
#define BIN_1_Pin GPIO_PIN_3
#define BIN_1_GPIO_Port GPIOC
#define DI_Pin GPIO_PIN_8
#define DI_GPIO_Port GPIOD
#define DO_Pin GPIO_PIN_9
#define DO_GPIO_Port GPIOD
#define CS_Pin GPIO_PIN_10
#define CS_GPIO_Port GPIOD
#define CLK_Pin GPIO_PIN_11
#define CLK_GPIO_Port GPIOD

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
