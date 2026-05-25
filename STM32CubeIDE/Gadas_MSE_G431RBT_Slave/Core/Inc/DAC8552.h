/*
 * DAC8552.h
 *
 *  Created on: Feb 25, 2026
 *      Author: Gady-Legion
 */



#ifndef INC_DAC8552_H_
#define INC_DAC8552_H_



#include "stm32g4xx_hal.h"
#include "main.h"
#include "Slave_ELoad.h"
#include "Calibration.h"



#define DAC8552_CHANNEL_A              0
#define DAC8552_CHANNEL_B              1

#define DAC8552_POWERDOWN_NORMAL       0
#define DAC8552_POWERDOWN_1K           1
#define DAC8552_POWERDOWN_100K         2
#define DAC8552_POWERDOWN_HIGH_IMP     3

#define MSB_DAC8552 65535.0f



typedef struct
{
	SPI_HandleTypeDef *hspi;
	GPIO_TypeDef *SYNC_Port;
	uint16_t      SYNC_Pin;
	uint16_t value[2];
	uint8_t  reg[2];

	uint8_t txBuf[6];
	volatile uint8_t busy;

	uint8_t state;
	uint8_t txBuf1[3];
	uint8_t txBuf2[3];
} DAC8552_HandleTypeDef;



void DAC8552_Init(DAC8552_HandleTypeDef *hdac, SPI_HandleTypeDef *hspi, GPIO_TypeDef *SYNC_Port, uint16_t SYNC_Pin);
void DAC8552_Update_DMA(DAC8552_HandleTypeDef *hdac, uint16_t chA, uint16_t chB);



#endif /* INC_DAC8552_H_ */


