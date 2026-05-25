


/*
 * ADS131A0x.c
 *
 *  Created on: Apr 25, 2014
 *      Author: a0406726
 */

#include "ADS131A0x.h"

extern SPI_HandleTypeDef hspi2;
uint8_t emptyTxBuffer[ADS131A0x_WORD_SIZE*5] = {0};
uint8_t ADS131A0x_DataBuf[ADS131A0x_WORD_SIZE*5];
volatile uint8_t ADS131A0x_Ready_flag = 0;
uint8_t ADS131A0x_Init_Done = 0;
uint8_t ADS131A0x_Status_Done = 0;
t_ADS131A0xData ExternalADCData[ADS131A0x_NUM_CHANNELS];
volatile uint8_t ads_new_data_ready = 0;



// --------------------------------- ADS131A0x RESET --------------------------------------
void ADS131A0xReset(void)
{
	HAL_GPIO_WritePin(ADS131A0x_RST_GPIO_Port, ADS131A0x_RST_Pin, GPIO_PIN_RESET);
	HAL_Delay(20);
	HAL_GPIO_WritePin(ADS131A0x_RST_GPIO_Port, ADS131A0x_RST_Pin, GPIO_PIN_SET);
	HAL_Delay(20);
}
// --------------------------------- ADS131A0x RESET --------------------------------------



// ------------------------------------ CS Handle -----------------------------------------
void ADS131A0xSetCS(uint8_t state)
{
	if(0 == state)
	{
		HAL_GPIO_WritePin(ADS131A0x_CS_GPIO_Port, ADS131A0x_CS_Pin, GPIO_PIN_RESET);
	}
	else if(1 == state)
	{
		HAL_GPIO_WritePin(ADS131A0x_CS_GPIO_Port, ADS131A0x_CS_Pin, GPIO_PIN_SET);
	}
	else
		assert(0);		//Aborts program
}
// ------------------------------------ CS Handle -----------------------------------------



// ----------------------------- HAL FD SPI Communication ---------------------------------
void ADS131A0xXferWord(uint8_t* txData, uint8_t* rxData)
{
	ADS131A0xSetCS(0);													// Activate CS
	while(hspi2.State == HAL_SPI_STATE_BUSY);							// Wait until SPI peripheral is ready
	HAL_SPI_TransmitReceive(&hspi2, txData, rxData, ADS131A0x_WORD_SIZE, 100);	// HAL SPI full duplex transmit receive (used for writing conf registers)
	ADS131A0xSetCS(1);													// Deactivate CS
}
// ----------------------------- HAL FD SPI Communication ---------------------------------



// ------------------------------- ADC Command function -----------------------------------
uint16_t ADS131A0xSendCmd(uint16_t cmd)
{
	uint8_t txData[ADS131A0x_WORD_SIZE] = {0};
	uint8_t zeros[ADS131A0x_WORD_SIZE] = {0};
	static uint8_t rxData[ADS131A0x_WORD_SIZE];
	uint16_t res = 0;

	// Split 16-bit command into two 8-bit values (MSB first)
	txData[1] = (cmd & 0xff);
	txData[0] = (cmd >> 8);

	ADS131A0xXferWord(txData, rxData);									// Transmit command

	// The response of the previous cmd is in the next response
	// So send another empty cmd to get the response
	ADS131A0xXferWord(zeros, rxData);

	res = (((uint16_t)rxData[0] << 8) | rxData[1]);						// Collapse response

	return res;
}
// ------------------------------- ADC Command function -----------------------------------



// -------------------------------- ADC Read Register -------------------------------------
uint16_t ADS131A0xReadRegister(uint8_t RegAddress)
{
	static uint16_t value = 0;

	uint16_t word = ADS131A0x_CMD_RREG | (RegAddress << 8);				// Build RREG command word with target register address

	value = ADS131A0xSendCmd(word);										// Send read command and receive register content

	return value;
}
// -------------------------------- ADC Read Register -------------------------------------



// -------------------------------- ADC Write Register ------------------------------------
uint16_t ADS131A0xWriteRegister(uint8_t addr, uint8_t data)
{
	uint16_t word = ADS131A0x_CMD_WREG | (addr<<8) | data;				// Build WREG command word with target register address and data byte

	uint16_t value = ADS131A0xSendCmd(word);							// Send write command and receive status/response word

	return value;
}
// -------------------------------- ADC Write Register ------------------------------------



// --------------------------- ADC All Status Register Read -------------------------------
ADS131A0xStatus_t ADS131A0x_status_read(void)
{
	ADS131A0xStatus_t adc_status;										// Structure holding ADC status register values
	uint8_t base = 0x02;												// Base address of ADS131A0x status registers
	uint8_t *p = (uint8_t*)&adc_status;

	// Read consecutive status registers into status structure
	for(int i = 0; i < 6; i++)
	{
		p[i] = ADS131A0xReadRegister(base + i);
	}

	ADS131A0x_Status_Done = 1;											// Status read complete flag

	return adc_status;
}
// --------------------------- ADC All Status Register Read -------------------------------



// ----------------------------------- ADS131A0x Init -------------------------------------
void ADS131A0xInit(void)
{
	uint16_t res_unlocked;
	ADS131A0xReset();
	uint16_t status = ADS131A0xSendCmd(0x0000);

	if(status == 0xff04)												// Device ready
	{
		res_unlocked = ADS131A0xSendCmd(ADS131A0x_CMD_UNLOCK);			// Unlock device

		if(res_unlocked == ADS131A0x_CMD_UNLOCK)						// if Unlock sequence match, write registers
		{

			// 0xE8 - 1110 1000
			// [1][1][1][0][1][000]
			// [Charge pump enabled (1)][High resolution mode (1)][RSV(1)][VREF 2,442 V (0)][Internal reference enable (1)][RESERVED (000)]
			ADS131A0xWriteRegister(ADS131A0x_REG_A_SYS_CFG, 0xE8);

			// 0x02 - 0000 0010
			// [0][000][001][0]
			// [Clock source - XTAL (0)][RSV (000)][CLKIN divider ratio - /2 (16384 kHz/2 = 8192 kHz (001)][RSV (0)]
			ADS131A0xWriteRegister(ADS131A0x_REG_CLK1, 0x02);

			// 0x02 - 0010 1011
			// [001][0][1011]
			// [ICLK divider ratio - /2 (8192 kHz/2 = 4096 kHz) (001)][RSV (0)][OSR - oversampling ratio - 128 (4096 kHz/128 = 32 kHz) (1011)]
			ADS131A0xWriteRegister(ADS131A0x_REG_CLK2, 0x2B); 			// 0x2B - 32kSps // 0x28 - 16kSps // 0x20  1kSps

			// 0x0F - 0000 1111
			// [0][0][0][0][1111]
			// [RSV (0)][RSV (0)][RSV (0)][RSV (0)][Enable ADC Channels - 4 channels active (1111)]
			ADS131A0xWriteRegister(ADS131A0x_REG_ADC_ENA, 0x0F);

			ADS131A0xSendCmd(ADS131A0x_CMD_WAKEUP);

			ADS131A0xSendCmd(ADS131A0x_CMD_LOCK);
		}
	}
}
// ----------------------------------- ADS131A0x Init -------------------------------------



// ---------------------------------- ADS131A0x DataGet -----------------------------------
t_ADS131A0xData ADS131A0xGetChannels(void)
{
	t_ADS131A0xData ch;													 // Local structure holding raw ADC data

	// Decode status word (first 16 bits of the data frame)
	ch.Status = ADS131A0x_DataBuf[0]<<8 | ADS131A0x_DataBuf[1];

	// Decode 24-bit channel 1
	ch.Ch1 = (ADS131A0x_DataBuf[4] << 16) | (ADS131A0x_DataBuf[5] << 8) | (ADS131A0x_DataBuf[6]);

	// Decode 24-bit channel 2
	ch.Ch2 = (ADS131A0x_DataBuf[8] << 16) | (ADS131A0x_DataBuf[9] << 8) | (ADS131A0x_DataBuf[10]);

	// Decode 24-bit channel 3
	ch.Ch3 = (ADS131A0x_DataBuf[12] << 16) | (ADS131A0x_DataBuf[13] << 8) | (ADS131A0x_DataBuf[14]);

	// Decode 24-bit channel 4
	ch.Ch4 = (ADS131A0x_DataBuf[16] << 16) | (ADS131A0x_DataBuf[17] << 8) | (ADS131A0x_DataBuf[18]);

	return ch;
}
// ---------------------------------- ADS131A0x DataGet -----------------------------------




// ----------------------------------- ADS131A0x Start ------------------------------------
void StartADS131A04(void)
{
	ADS131A0xInit();													// External ADC init
	ADS131A0x_Init_Done = 1;											// Init done flag
}
// ----------------------------------- ADS131A0x Start ------------------------------------



// ------------------------------ HAL SPI data/CS Callback --------------------------------
void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
	if (hspi->Instance == SPI2)
	{
		ADS131A0xSetCS(1);												// Deactivate CS after transmit is done
		ads_new_data_ready = 1;											// New data ready flag
	}
}
// ------------------------------ HAL SPI data/CS Callback --------------------------------



// -------------------------------- HAL SPI DRDY Callback ---------------------------------
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
	if(GPIO_Pin == ADS131A0x_DRDY_Pin && ADS131A0x_Init_Done == 1)
	{
		ADS131A0x_Ready_flag = 1;										// ADS131A04 data ready flag
	}
}
// -------------------------------- HAL SPI DRDY Callback ---------------------------------



// ---------------------------------- ADC SPI CS Handle -----------------------------------
void ADS131A0x_Process(void)
{
	if (ADS131A0x_Ready_flag && hspi2.State == HAL_SPI_STATE_READY)
	{
		ADS131A0x_Ready_flag = 0;

		ADS131A0xSetCS(0);
		HAL_SPI_TransmitReceive_DMA(&hspi2, emptyTxBuffer, ADS131A0x_DataBuf, ADS131A0x_WORD_SIZE * 5);
	}
}
// ---------------------------------- ADC SPI CS Handle -----------------------------------


