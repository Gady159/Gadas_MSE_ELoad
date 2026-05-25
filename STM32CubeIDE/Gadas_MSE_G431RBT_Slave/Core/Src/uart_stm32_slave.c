


#include "main.h"
#include <string.h>
#include "uart_stm32_slave.h"
#include "Slave_ELoad.h"



static UART_HandleTypeDef *slave_huart;										// DMA uart handler
extern ELoad_DataOutput_t eload_out;

static uint8_t rxBuf[56];													// receive buffer 56B
static uint8_t txBuf[24];													// transmit buffer 24B

static MasterFrame_t masterData = {0};										// local copy of received data from MASTER

extern TIM_HandleTypeDef htim2;



static uint8_t RACK_POS;
static uint8_t startByte;
static uint8_t stopByte;
static uint8_t slotDelay;
static uint32_t txScheduledTime = 0;
static uint8_t txPending = 0;
static uint32_t rxTimestamp = 0;

extern volatile uint32_t last_packet_time;
extern volatile uint8_t communication_started;



static inline uint32_t micros(void)
{
	return __HAL_TIM_GET_COUNTER(&htim2);
}



// ---------------------------------- CRC Calculation -------------------------------------
static uint8_t calc_crc(const uint8_t *data, uint16_t len)
{
	uint8_t crc = 0;
	for (uint16_t i = 0; i < len; i++) crc += data[i];
	return crc;
}
// ---------------------------------- CRC Calculation -------------------------------------



// --------------------------------------- UART Init ---------------------------------------
void UART_STM32_Slave_Init(UART_HandleTypeDef *huart)						// UART initialization function
{

	// Rack position determination (Slot 1-5)
	// RACK_POS GPIO bit	2	1	0
	// 						0	0	0	->	 RACK_POS = 1
	// 						0	0	1	->	 RACK_POS = 2
	// 						0	1	0	->	 RACK_POS = 2
	// 						0	1	1	->	 RACK_POS = 4
	// 						1	0	0	->	 RACK_POS = 5
	// 							else	->	 RACK_POS = 0
	uint8_t index = 0;

	index |= (HAL_GPIO_ReadPin(RACK_POS0_GPIO_Port, RACK_POS0_Pin) == GPIO_PIN_SET) ? 1 : 0;
	index |= (HAL_GPIO_ReadPin(RACK_POS1_GPIO_Port, RACK_POS1_Pin) == GPIO_PIN_SET) ? 2 : 0;
	index |= (HAL_GPIO_ReadPin(RACK_POS2_GPIO_Port, RACK_POS2_Pin) == GPIO_PIN_SET) ? 4 : 0;

	if (index <= 4)
	{
		RACK_POS = index + 1;												// Slave Rack position determination
	}
	else
	{
		RACK_POS = 0;														// Slave is not inserted in Rack
	}

	// Start/Stop Byte and Transmit delay determination
	// RACK_POS				start byte	+	stop byte	& 	Delay
	// 1			->		A1 			+	A2 				1 ms
	// 2			->		B1 			+	B2 				2 ms
	// 3			->		C1 			+	C2 				3 ms
	// 4			->		D1 			+	D2 				4 ms
	// 5			->		E1 			+	E2 				5 ms
	if (RACK_POS >= 1 && RACK_POS <= 5)
	{
		startByte = 0xA1 + ((RACK_POS - 1) << 4);							// Slave Start Byte calculation according to rack position
		stopByte  = 0xA2 + ((RACK_POS - 1) << 4);							// Slave Stop Byte calculation according to rack position
		slotDelay = RACK_POS;
	}
	else
	{
		startByte = 0x00;
		stopByte  = 0x00;
		slotDelay = 0;
	}


	slave_huart = huart;

	memset((void*)rxBuf, 0, sizeof(rxBuf));									// force set 0 to receive buffer
	if (slave_huart->gState != HAL_UART_STATE_READY)						// if uart is NOT in READY state
	{
		HAL_UART_AbortReceive(slave_huart);									// received is aborted
	}
	memset((void*)rxBuf, 0, sizeof(rxBuf));									// force set 0 to receive buffer


	HAL_UARTEx_ReceiveToIdle_DMA(slave_huart, rxBuf, sizeof(rxBuf));		// Starts UART DMA reception, callback is triggered on IDLE
	__HAL_DMA_DISABLE_IT(slave_huart->hdmarx, DMA_IT_HT);					// Disables half-transfer interrupt
}
// --------------------------------------- UART Init ---------------------------------------



// ----------------- MASTER -> SLAVE UART Data frame receive and store ---------------------
void Slave_Receive(uint8_t *buf)
{
	// 540 µs is compensation for UART MASTER frame duration (24B @460800 ≈ 520 µs) + latency (~20 µs)
	rxTimestamp = micros() - 540;

	HAL_GPIO_TogglePin(LD_B_GPIO_Port, LD_B_Pin);

	// Store all received data from MASTER
	memcpy((void*)&masterData.on_off,   &buf[1],  sizeof(masterData.on_off));
	memcpy((void*)&masterData.mode,     &buf[2],  sizeof(masterData.mode));
	memcpy((void*)&masterData.mode_set, &buf[3],  sizeof(masterData.mode_set));
	memcpy((void*)&masterData.stop,     &buf[7],  sizeof(masterData.stop));
	memcpy((void*)&masterData.stop_set, &buf[8],  sizeof(masterData.stop_set));
	memcpy((void*)&masterData.P_limit,  &buf[12], sizeof(masterData.P_limit));
	memcpy((void*)&masterData.I_limit,  &buf[14], sizeof(masterData.I_limit));
	memcpy((void*)&masterData.U_limit,  &buf[16], sizeof(masterData.U_limit));


	ELoad_MASTER_DataGet();													// Received data transfered to ELoad.c file
	Slave_ELoad_DataOutput(&eload_out);										// Get function from proccesed data in ELoad.c functions

	Slave_Transmit_Prepare(															// Slave UART Transmit data back to MASTER
			eload_out.u_meas,
			eload_out.i_meas,
			eload_out.message,
			eload_out.error,
			eload_out.action,
			eload_out.temp_hsink1,
			eload_out.temp_hsink2,
			eload_out.temp_hsink3
	);
}
// ----------------- MASTER -> SLAVE UART Data frame receive and store ---------------------



// ----------------- SLAVE -> MASTER UART Data frame build and transmit --------------------
void Slave_Transmit_Prepare(float U_meas, float I_meas, uint8_t message, uint8_t error, uint8_t action, uint16_t temp_hsink1, uint16_t temp_hsink2, uint16_t temp_hsink3)
{
	txBuf[0]  = startByte;													// START byte of SLAVE (0xB1)
	memcpy(&txBuf[1],  &U_meas, sizeof(U_meas));							// measured voltage
	memcpy(&txBuf[5],  &I_meas, sizeof(I_meas));							// measured current
	txBuf[9]  = message;													// generated message
	txBuf[10] = error;														// generated error
	txBuf[11] = action;														// generated action
	memcpy(&txBuf[12],  &temp_hsink1, sizeof(temp_hsink1));					// measured temperatures
	memcpy(&txBuf[14],  &temp_hsink2, sizeof(temp_hsink2));
	memcpy(&txBuf[16],  &temp_hsink3, sizeof(temp_hsink3));
	memset(&txBuf[20], RESERVED, 4);										// RESERVED 4 Bytes
	uint8_t crc_tx = calc_crc(&txBuf[1], 21);								// local SLAVE CRC is calculated
	txBuf[22] = crc_tx;
	txBuf[23] = stopByte;													// STOP byte of SLAVE (0xB2)


	txScheduledTime = rxTimestamp + (slotDelay * 1000);
	txPending = 1;
}
// ----------------- SLAVE -> MASTER UART Data frame build and transmit --------------------



// --------------------- DMA UART Rx IDDLE Event + Byte & CRC Check ------------------------
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)	// UART DMA IDLE callback – called when Data from MASTER is received
{
	if (huart->Instance == slave_huart->Instance)
	{
		for (uint16_t i = 0; i + 24 <= Size; )								// Minimum of 24B of data is needed
		{
			uint8_t start = rxBuf[i];										// Read first Byte

			if (start == START_MASTER)										// Check if first Byte is correct MASTER Start Byte (0xF1)
			{
				if (rxBuf[i + 23] == STOP_MASTER)							// Check if last byte is correct MASTER Stop Byte (0xF2)
				{
					uint8_t crc = calc_crc(&rxBuf[i + 1], 21);				// local CRC calculation

					if (crc == rxBuf[i + 22])								// if local CRC and pre-calculated CRC match
					{
						communication_started = 1;							// flag of Received Data is set for Communication error function

						last_packet_time = HAL_GetTick();					// get time

						Slave_Receive(&rxBuf[i]);							// Store received Data

						i += 24;
						continue;
					}
				}
			}

			i++;
		}

		HAL_UARTEx_ReceiveToIdle_DMA(slave_huart, rxBuf, sizeof(rxBuf));	// Restart DMA receive from beginning of buffer
		__HAL_DMA_DISABLE_IT(slave_huart->hdmarx, DMA_IT_HT);
	}
}
// --------------------- DMA UART Rx IDDLE Event + Byte & CRC Check ------------------------



// -------------------------- Slave UART Transmit Delay Process ----------------------------
void UART_Slave_Transmit(void)
{
	if (txPending)
	{
		if ((int32_t)(micros() - txScheduledTime) >= 0)						// Data Transmit after delay time according to rack position
		{
			txPending = 0;

			HAL_UART_Transmit_DMA(slave_huart, txBuf, sizeof(txBuf));		// UART DMA Transmit
		}
	}
}
// -------------------------- Slave UART Transmit Delay Process ----------------------------



// ---------------------------- Received data GET function ---------------------------------
MasterFrame_t UART_Get_Master_Data(void)
{
	return masterData;														// return all data from MASTER
}
// ---------------------------- Received data GET function ---------------------------------



