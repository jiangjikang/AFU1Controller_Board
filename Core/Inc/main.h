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
#include "stm32h7xx_hal.h"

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

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define DAISY_Pin GPIO_PIN_3
#define DAISY_GPIO_Port GPIOE
#define SPI4_CS_Pin GPIO_PIN_4
#define SPI4_CS_GPIO_Port GPIOE
#define RST__PD__Pin GPIO_PIN_13
#define RST__PD__GPIO_Port GPIOC
#define air_cyl3_Pin GPIO_PIN_0
#define air_cyl3_GPIO_Port GPIOC
#define air_cyl2_Pin GPIO_PIN_2
#define air_cyl2_GPIO_Port GPIOC
#define air_cyl1_Pin GPIO_PIN_3
#define air_cyl1_GPIO_Port GPIOC
#define LED_RED_Pin GPIO_PIN_0
#define LED_RED_GPIO_Port GPIOA
#define air_cyl4_Pin GPIO_PIN_3
#define air_cyl4_GPIO_Port GPIOA
#define air_cyl7_Pin GPIO_PIN_6
#define air_cyl7_GPIO_Port GPIOA
#define air_cyl6_Pin GPIO_PIN_10
#define air_cyl6_GPIO_Port GPIOE
#define air_cyl5_Pin GPIO_PIN_12
#define air_cyl5_GPIO_Port GPIOE

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
