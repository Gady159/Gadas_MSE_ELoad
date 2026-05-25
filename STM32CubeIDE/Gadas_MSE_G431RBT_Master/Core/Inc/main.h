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

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define TEMP_WATER_in_Pin GPIO_PIN_0
#define TEMP_WATER_in_GPIO_Port GPIOA
#define TEMP_WATER_out_Pin GPIO_PIN_1
#define TEMP_WATER_out_GPIO_Port GPIOA
#define Counter_Flowrate_Pin GPIO_PIN_5
#define Counter_Flowrate_GPIO_Port GPIOA
#define Pump_Control_Pin GPIO_PIN_6
#define Pump_Control_GPIO_Port GPIOA
#define USART1_TX_NEXTION_Pin GPIO_PIN_4
#define USART1_TX_NEXTION_GPIO_Port GPIOC
#define USART1_RX_NEXTION_Pin GPIO_PIN_5
#define USART1_RX_NEXTION_GPIO_Port GPIOC
#define LD_R_Pin GPIO_PIN_0
#define LD_R_GPIO_Port GPIOB
#define LD_G_Pin GPIO_PIN_1
#define LD_G_GPIO_Port GPIOB
#define LD_B_Pin GPIO_PIN_2
#define LD_B_GPIO_Port GPIOB
#define RST5_Pin GPIO_PIN_11
#define RST5_GPIO_Port GPIOB
#define RST4_Pin GPIO_PIN_12
#define RST4_GPIO_Port GPIOB
#define RST3_Pin GPIO_PIN_13
#define RST3_GPIO_Port GPIOB
#define RST2_Pin GPIO_PIN_14
#define RST2_GPIO_Port GPIOB
#define RST1_Pin GPIO_PIN_15
#define RST1_GPIO_Port GPIOB
#define EN5_Pin GPIO_PIN_6
#define EN5_GPIO_Port GPIOC
#define EN4_Pin GPIO_PIN_7
#define EN4_GPIO_Port GPIOC
#define EN3_Pin GPIO_PIN_8
#define EN3_GPIO_Port GPIOC
#define EN2_Pin GPIO_PIN_9
#define EN2_GPIO_Port GPIOC
#define EN1_Pin GPIO_PIN_8
#define EN1_GPIO_Port GPIOA
#define LOCK1_Pin GPIO_PIN_9
#define LOCK1_GPIO_Port GPIOA
#define LOCK2_Pin GPIO_PIN_10
#define LOCK2_GPIO_Port GPIOA
#define LOCK3_Pin GPIO_PIN_11
#define LOCK3_GPIO_Port GPIOA
#define LOCK4_Pin GPIO_PIN_12
#define LOCK4_GPIO_Port GPIOA
#define LOCK5_Pin GPIO_PIN_15
#define LOCK5_GPIO_Port GPIOA
#define INS1_Pin GPIO_PIN_10
#define INS1_GPIO_Port GPIOC
#define INS2_Pin GPIO_PIN_11
#define INS2_GPIO_Port GPIOC
#define INS3_Pin GPIO_PIN_12
#define INS3_GPIO_Port GPIOC
#define USART2_TX_MASTER_Pin GPIO_PIN_3
#define USART2_TX_MASTER_GPIO_Port GPIOB
#define USART2_RX_MASTER_Pin GPIO_PIN_4
#define USART2_RX_MASTER_GPIO_Port GPIOB
#define INS4_Pin GPIO_PIN_5
#define INS4_GPIO_Port GPIOB
#define INS5_Pin GPIO_PIN_6
#define INS5_GPIO_Port GPIOB
#define BT1_Pin GPIO_PIN_7
#define BT1_GPIO_Port GPIOB
#define BT2_Pin GPIO_PIN_9
#define BT2_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */
#define ADC_SW_AVG_N	  				10								// Temperature sensor 10 averages
#define ADC_BUFFER_LENGTH 				2								// Internal ADC 3 channels
/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
