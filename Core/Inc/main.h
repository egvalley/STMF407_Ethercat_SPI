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

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define Ethercat_RST_Pin          GPIO_PIN_8
#define Ethercat_RST_GPIO_Port    GPIOF
#define Ethercat_IRQ_Pin          GPIO_PIN_0
#define Ethercat_IRQ_GPIO_Port    GPIOC
#define Ethercat_IRQ_EXTI_IRQn    EXTI0_IRQn
#define Ethercat_SYNC1_Pin        GPIO_PIN_1
#define Ethercat_SYNC1_GPIO_Port  GPIOC
#define Ethercat_SYNC0_Pin        GPIO_PIN_3
#define Ethercat_SYNC0_GPIO_Port  GPIOC
#define Ethercat_SYNC0_EXTI_IRQn  EXTI3_IRQn
#define LED_5_Pin                 GPIO_PIN_11
#define LED_5_GPIO_Port           GPIOB
#define LED_1_Pin                 GPIO_PIN_12
#define LED_1_GPIO_Port           GPIOB
#define LED_2_Pin                 GPIO_PIN_13
#define LED_2_GPIO_Port           GPIOB
#define LED_3_Pin                 GPIO_PIN_14
#define LED_3_GPIO_Port           GPIOB
#define LED_4_Pin                 GPIO_PIN_15
#define LED_4_GPIO_Port           GPIOB
#define Ethercat_SPI_CS_Pin       GPIO_PIN_8
#define Ethercat_SPI_CS_GPIO_Port GPIOA

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
