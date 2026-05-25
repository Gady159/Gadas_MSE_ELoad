/*
 * DAC8552.c
 *
 *  Created on: Feb 25, 2026
 *      Author: Gady-Legion
 */



#include "DAC8552.h"
#include "main.h"
#include "Slave_Eload.h"



// ------------------------------------- DAC Init -----------------------------------------
void DAC8552_Init(DAC8552_HandleTypeDef *hdac, SPI_HandleTypeDef *hspi, GPIO_TypeDef *SYNC_Port, uint16_t SYNC_Pin)
{

	hdac->hspi      = hspi;
	hdac->SYNC_Port = SYNC_Port;
	hdac->SYNC_Pin  = SYNC_Pin;

	hdac->value[0] = 0;
	hdac->value[1] = 0;

	hdac->reg[0] = 0x00;
	hdac->reg[1] = 0x04;

	HAL_GPIO_WritePin(SYNC_Port, SYNC_Pin, GPIO_PIN_SET);

	hdac->busy = 0;
}
// ------------------------------------- DAC Init -----------------------------------------


// -------------------------- DAC DMA Transmit state machine ------------------------------
void DAC8552_Update_DMA(DAC8552_HandleTypeDef *hdac, uint16_t chA, uint16_t chB)
{
	if (hdac->busy) return;												// Prevent new transfer while previous DMA is active

	hdac->busy = 1;														// Mark DAC driver as busy
	hdac->state = 1;													// Set DAC state machine to first frame

	// =========================
	// 1) BUFFER B (fine)
	// =========================
	hdac->txBuf1[0] = 0x10;
	hdac->txBuf1[1] = chB >> 8;
	hdac->txBuf1[2] = chB & 0xFF;

	// =========================
	// 2) BUFFER A + LOAD A+B
	// =========================
	hdac->txBuf2[0] = 0x3C;
	hdac->txBuf2[1] = chA >> 8;
	hdac->txBuf2[2] = chA & 0xFF;

	// start první přenos
	HAL_GPIO_WritePin(hdac->SYNC_Port, hdac->SYNC_Pin, GPIO_PIN_RESET);	// Pull DAC SYNC low to start SPI transfer
	HAL_SPI_Transmit_DMA(hdac->hspi, hdac->txBuf1, 3);					// Start DMA transfer of first DAC frame
}
// -------------------------- DAC DMA Transmit state machine ------------------------------


