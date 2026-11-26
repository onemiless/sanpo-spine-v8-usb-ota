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
#include "stm32g0xx_hal.h"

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
#define SPI1_INTER_CS_Pin GPIO_PIN_4
#define SPI1_INTER_CS_GPIO_Port GPIOA
#define SPI1_INTER_SCK_Pin GPIO_PIN_5
#define SPI1_INTER_SCK_GPIO_Port GPIOA
#define SPI1_INTER_MISO_Pin GPIO_PIN_6
#define SPI1_INTER_MISO_GPIO_Port GPIOA
#define SPI1_INTER_MOSI_Pin GPIO_PIN_7
#define SPI1_INTER_MOSI_GPIO_Port GPIOA
#define LED1_Pin GPIO_PIN_3
#define LED1_GPIO_Port GPIOA
#define LED2_Pin GPIO_PIN_5
#define LED2_GPIO_Port GPIOC
#define ADC1_Pin GPIO_PIN_0
#define ADC1_GPIO_Port GPIOB
#define ADC2_Pin GPIO_PIN_1
#define ADC2_GPIO_Port GPIOB
#define TXD_Pin GPIO_PIN_10
#define TXD_GPIO_Port GPIOB
#define RXD_Pin GPIO_PIN_11
#define RXD_GPIO_Port GPIOB
#define I2C1_SCL_Pin GPIO_PIN_9
#define I2C1_SCL_GPIO_Port GPIOA
#define I2C1_SDA_Pin GPIO_PIN_10
#define I2C1_SDA_GPIO_Port GPIOA
#define RS485B_RE_Pin GPIO_PIN_9
#define RS485B_RE_GPIO_Port GPIOC
#define SPI_CS_Pin GPIO_PIN_0
#define SPI_CS_GPIO_Port GPIOD
#define SPI_SCK_Pin GPIO_PIN_1
#define SPI_SCK_GPIO_Port GPIOD
#define RS485A_RE_Pin GPIO_PIN_2
#define RS485A_RE_GPIO_Port GPIOD
#define SPI_MISO_Pin GPIO_PIN_3
#define SPI_MISO_GPIO_Port GPIOD
#define SPI_MOSI_Pin GPIO_PIN_4
#define SPI_MOSI_GPIO_Port GPIOD
#define RS485B_TX_Pin GPIO_PIN_5
#define RS485B_TX_GPIO_Port GPIOD
#define RS485B_RX_Pin GPIO_PIN_6
#define RS485B_RX_GPIO_Port GPIOD
#define RS485A_TX_Pin GPIO_PIN_4
#define RS485A_TX_GPIO_Port GPIOC
#define RS485A_RX_Pin GPIO_PIN_7
#define RS485A_RX_GPIO_Port GPIOB
#define RSVD_Pin GPIO_PIN_10
#define RSVD_GPIO_Port GPIOC

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
