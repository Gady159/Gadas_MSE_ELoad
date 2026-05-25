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
#include "stm32g4xx_hal.h"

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
#define TEMP_HSINK1_Pin GPIO_PIN_0
#define TEMP_HSINK1_GPIO_Port GPIOA
#define TEMP_HSINK2_Pin GPIO_PIN_1
#define TEMP_HSINK2_GPIO_Port GPIOA
#define TEMP_HSINK3_Pin GPIO_PIN_2
#define TEMP_HSINK3_GPIO_Port GPIOA
#define LD_B_Pin GPIO_PIN_3
#define LD_B_GPIO_Port GPIOA
#define LD_G_Pin GPIO_PIN_4
#define LD_G_GPIO_Port GPIOA
#define LD_R_Pin GPIO_PIN_5
#define LD_R_GPIO_Port GPIOA
#define INFO_HW_LOCK_Pin GPIO_PIN_7
#define INFO_HW_LOCK_GPIO_Port GPIOA
#define USART1_TX_SLAVE_Pin GPIO_PIN_4
#define USART1_TX_SLAVE_GPIO_Port GPIOC
#define USART1_RX_SLAVE_Pin GPIO_PIN_5
#define USART1_RX_SLAVE_GPIO_Port GPIOC
#define USART1_TX_EN_Pin GPIO_PIN_0
#define USART1_TX_EN_GPIO_Port GPIOB
#define INFO_unc_Pin GPIO_PIN_1
#define INFO_unc_GPIO_Port GPIOB
#define INFO_low_U_Pin GPIO_PIN_2
#define INFO_low_U_GPIO_Port GPIOB
#define SPI2_DRDY_Pin GPIO_PIN_10
#define SPI2_DRDY_GPIO_Port GPIOB
#define SPI2_DRDY_EXTI_IRQn EXTI15_10_IRQn
#define SPI2_RST_Pin GPIO_PIN_11
#define SPI2_RST_GPIO_Port GPIOB
#define SPI2_CS_Pin GPIO_PIN_12
#define SPI2_CS_GPIO_Port GPIOB
#define SPI2_DONE_Pin GPIO_PIN_6
#define SPI2_DONE_GPIO_Port GPIOC
#define RACK_POS2_Pin GPIO_PIN_7
#define RACK_POS2_GPIO_Port GPIOC
#define RACK_POS1_Pin GPIO_PIN_8
#define RACK_POS1_GPIO_Port GPIOC
#define RACK_POS0_Pin GPIO_PIN_9
#define RACK_POS0_GPIO_Port GPIOC
#define SLAVE_EN_Pin GPIO_PIN_8
#define SLAVE_EN_GPIO_Port GPIOA
#define AN_ON_OFF_Pin GPIO_PIN_9
#define AN_ON_OFF_GPIO_Port GPIOA
#define AN_HW_UNLOCK_Pin GPIO_PIN_10
#define AN_HW_UNLOCK_GPIO_Port GPIOA
#define AN_FINE_OFF_Pin GPIO_PIN_11
#define AN_FINE_OFF_GPIO_Port GPIOA
#define AN_COARSE_OFF_Pin GPIO_PIN_12
#define AN_COARSE_OFF_GPIO_Port GPIOA
#define GPIO_RSV2_Pin GPIO_PIN_11
#define GPIO_RSV2_GPIO_Port GPIOC
#define GPIO_RSV1_Pin GPIO_PIN_12
#define GPIO_RSV1_GPIO_Port GPIOC
#define SPI1_CS_Pin GPIO_PIN_4
#define SPI1_CS_GPIO_Port GPIOB
#define BT1_Pin GPIO_PIN_6
#define BT1_GPIO_Port GPIOB
#define BT2_Pin GPIO_PIN_7
#define BT2_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */
#define ADC_SW_AVG_N	  				10								// Temperature sensor 10 averages
#define ADC_BUFFER_LENGTH 				3								// Internal ADC 3 channels
/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
