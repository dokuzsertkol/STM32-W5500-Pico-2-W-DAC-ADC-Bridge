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
#define W5500_INT_Pin GPIO_PIN_14
#define W5500_INT_GPIO_Port GPIOE
#define W5500_INT_EXTI_IRQn EXTI15_10_IRQn
#define W5500_CS_Pin GPIO_PIN_14
#define W5500_CS_GPIO_Port GPIOD
#define W5500_RST_Pin GPIO_PIN_14
#define W5500_RST_GPIO_Port GPIOG

/* USER CODE BEGIN Private defines */

#define TCP_RX_QUEUE_SIZE 4096U
#define W5500_DMA_MAX_PAYLOAD SOCKET0_RX_BUFFER_SIZE
#define W5500_DMA_FRAME_SIZE ((3U + W5500_DMA_MAX_PAYLOAD + 31U) & ~31U)

#define PICO_I2C_ADDRESS 0x42U
#define MCP4728_I2C_ADDRESS 0x60U
#define MCP4728_DEFAULT_CODE 0x0800U
#define MCP4728_I2C_MAX_ATTEMPTS 3U
#define TCP_FRAME_CAPACITY (HEADER_SIZE + MAX_PAYLOAD_SIZE)
/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
