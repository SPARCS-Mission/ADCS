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
#define MCU_SPI1_nCS_1_Pin GPIO_PIN_4
#define MCU_SPI1_nCS_1_GPIO_Port GPIOA
#define MCU_SPI1_CLK_Pin GPIO_PIN_5
#define MCU_SPI1_CLK_GPIO_Port GPIOA
#define MCU_SPI1_MISO_Pin GPIO_PIN_6
#define MCU_SPI1_MISO_GPIO_Port GPIOA
#define MCU_SPI1_MOSI_Pin GPIO_PIN_7
#define MCU_SPI1_MOSI_GPIO_Port GPIOA
#define MCU_SPI1_nCS_0_Pin GPIO_PIN_4
#define MCU_SPI1_nCS_0_GPIO_Port GPIOC
#define TP5_Pin GPIO_PIN_5
#define TP5_GPIO_Port GPIOC
#define MCU_GPIO1_Pin GPIO_PIN_0
#define MCU_GPIO1_GPIO_Port GPIOB
#define MCU_GPIO2_Pin GPIO_PIN_1
#define MCU_GPIO2_GPIO_Port GPIOB
#define TP6_Pin GPIO_PIN_2
#define TP6_GPIO_Port GPIOB
#define TP4_Pin GPIO_PIN_8
#define TP4_GPIO_Port GPIOE
#define EEPROM_nWC_Pin GPIO_PIN_10
#define EEPROM_nWC_GPIO_Port GPIOE
#define MCU_SPI4_nCS_1_Pin GPIO_PIN_11
#define MCU_SPI4_nCS_1_GPIO_Port GPIOE
#define MCU_SPI4_SCK_Pin GPIO_PIN_12
#define MCU_SPI4_SCK_GPIO_Port GPIOE
#define MCU_SPI4_MISO_Pin GPIO_PIN_13
#define MCU_SPI4_MISO_GPIO_Port GPIOE
#define MCU_SPI4_MOSI_Pin GPIO_PIN_14
#define MCU_SPI4_MOSI_GPIO_Port GPIOE
#define MCU_SPI4_nCS_0_Pin GPIO_PIN_15
#define MCU_SPI4_nCS_0_GPIO_Port GPIOE
#define CAN_RX_2__Pin GPIO_PIN_12
#define CAN_RX_2__GPIO_Port GPIOB
#define CAN_TX_2_Pin GPIO_PIN_13
#define CAN_TX_2_GPIO_Port GPIOB
#define MCU_SPI2_MISO_Pin GPIO_PIN_14
#define MCU_SPI2_MISO_GPIO_Port GPIOB
#define MCU_SPI2_MOSI_Pin GPIO_PIN_15
#define MCU_SPI2_MOSI_GPIO_Port GPIOB
#define CAN_RX_3_Pin GPIO_PIN_12
#define CAN_RX_3_GPIO_Port GPIOD
#define CAN_TX_3_Pin GPIO_PIN_13
#define CAN_TX_3_GPIO_Port GPIOD
#define MCU_SPI2_SCK_Pin GPIO_PIN_9
#define MCU_SPI2_SCK_GPIO_Port GPIOA
#define MCU_SPI2_SCKA10_Pin GPIO_PIN_10
#define MCU_SPI2_SCKA10_GPIO_Port GPIOA
#define CAN_RX_1_Pin GPIO_PIN_11
#define CAN_RX_1_GPIO_Port GPIOA
#define CAN_TX_1_Pin GPIO_PIN_12
#define CAN_TX_1_GPIO_Port GPIOA
#define MCU_SPI3_nCS_Pin GPIO_PIN_15
#define MCU_SPI3_nCS_GPIO_Port GPIOA
#define MCU_SPI3_SCK_Pin GPIO_PIN_10
#define MCU_SPI3_SCK_GPIO_Port GPIOC
#define MCU_SPI3_MISO_Pin GPIO_PIN_11
#define MCU_SPI3_MISO_GPIO_Port GPIOC
#define MCU_SPI3_MOSI_Pin GPIO_PIN_12
#define MCU_SPI3_MOSI_GPIO_Port GPIOC
#define GPIO_4_Pin GPIO_PIN_0
#define GPIO_4_GPIO_Port GPIOD
#define GPIO_3_Pin GPIO_PIN_1
#define GPIO_3_GPIO_Port GPIOD
#define GPIO_2_Pin GPIO_PIN_2
#define GPIO_2_GPIO_Port GPIOD
#define GPIO_1_Pin GPIO_PIN_3
#define GPIO_1_GPIO_Port GPIOD
#define MCU_USART2_TX_Pin GPIO_PIN_5
#define MCU_USART2_TX_GPIO_Port GPIOD
#define MCU_USART2_RX_Pin GPIO_PIN_6
#define MCU_USART2_RX_GPIO_Port GPIOD
#define MCU_UART7_RX_Pin GPIO_PIN_3
#define MCU_UART7_RX_GPIO_Port GPIOB
#define MCU_UART7_TX_Pin GPIO_PIN_4
#define MCU_UART7_TX_GPIO_Port GPIOB
#define MCU_UART5_RX_Pin GPIO_PIN_5
#define MCU_UART5_RX_GPIO_Port GPIOB
#define MCU_UART5_TX_Pin GPIO_PIN_6
#define MCU_UART5_TX_GPIO_Port GPIOB
#define MCU_UART4_RX_Pin GPIO_PIN_8
#define MCU_UART4_RX_GPIO_Port GPIOB
#define MCU_UART4_TX_Pin GPIO_PIN_9
#define MCU_UART4_TX_GPIO_Port GPIOB
#define MCU_UART8_RX_Pin GPIO_PIN_0
#define MCU_UART8_RX_GPIO_Port GPIOE
#define MCU_UART8_TX_Pin GPIO_PIN_1
#define MCU_UART8_TX_GPIO_Port GPIOE

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
