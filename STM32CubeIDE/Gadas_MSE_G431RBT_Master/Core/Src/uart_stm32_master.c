


#include "main.h"
#include <string.h>
#include "uart_stm32_master.h"
#include "Master_ELoad.h"



static UART_HandleTypeDef *master_huart;

static uint8_t txBuf[24];
static uint8_t rxBuf[56];

volatile SlaveFrame_t slaveData[NUM_SLAVES];

volatile uint8_t master_tx_busy = 0;

extern uint32_t slave_last_rx[NUM_SLAVES];
extern uint8_t slave_communication_started[NUM_SLAVES];



// ---------------------------------- CRC Calculation -------------------------------------
static uint8_t calc_crc(const uint8_t *data, uint16_t len)
{
	uint8_t crc = 0;
	for (uint16_t i = 0; i < len; i++)
		crc += data[i];
	return crc;
}
// ---------------------------------- CRC Calculation -------------------------------------



// ------------------------- Slave Rack position determination ----------------------------
static int8_t GetSlotFromStart(uint8_t start)
{
	uint8_t slave_id = (start >> 4) & 0x0F;

	if (slave_id >= 0x0A && slave_id <= 0x0E)
	{
		return slave_id - 0x0A;
	}

	return -1;
}
// ------------------------- Slave Rack position determination ----------------------------



// --------------------------------------- UART Init ---------------------------------------
void UART_STM32_Master_Init(UART_HandleTypeDef *huart)
{
	master_huart = huart;													// store UART handle for MASTER–SLAVE communication
	memset((uint8_t *)rxBuf, 0, sizeof(rxBuf));            					// clear RX buffer before starting DMA reception

	HAL_UART_DMAStop(master_huart);

	HAL_UARTEx_ReceiveToIdle_DMA(master_huart, rxBuf, sizeof(rxBuf));		// Starts UART DMA reception, callback is triggered on IDLE
	__HAL_DMA_DISABLE_IT(master_huart->hdmarx, DMA_IT_HT);					// Disables half-transfer interrupt
}
// --------------------------------------- UART Init ---------------------------------------



// ----------------- MASTER -> SLAVE UART Data frame build and transmit --------------------
void Master_Transmit(uint8_t on_off, uint8_t mode, float mode_val,
		uint8_t stop, float stop_val,
		uint16_t P_limit, uint16_t I_limit, uint16_t U_limit)
{
	txBuf[0] = START_MASTER;												// START byte of MASTER (0xA1)
	txBuf[1] = on_off;														// ON/OFF
	txBuf[2] = mode;														// mode select (CV/CC/CP/CR)
	memcpy(&txBuf[3], &mode_val, sizeof(mode_val));							// mode value
	txBuf[7] = stop;														// stop ON/OFF
	memcpy(&txBuf[8], &stop_val, sizeof(stop_val));							// stop val
	memcpy(&txBuf[12], &P_limit, sizeof(P_limit));							// set of P limit
	memcpy(&txBuf[14], &I_limit, sizeof(I_limit));							// set of I limit
	memcpy(&txBuf[16], &U_limit, sizeof(U_limit));							// set of U limit
	memset(&txBuf[18], RESERVED, 4);										// RESERVED 4 Bytes
	txBuf[22] = calc_crc(&txBuf[1], 21);									// Calculation of CRC of all data from on_off up to U_limit
	txBuf[23] = STOP_MASTER;												// STOP byte of MASTER (0xA2)

	if (master_tx_busy) return;												// If Master Transmit Data, Leave function

	master_tx_busy = 1;														// Set transmit busy flag before Transmit start
	HAL_UART_Transmit_DMA(master_huart, txBuf, sizeof(txBuf));				// UART DMA Transmit
}
// ----------------- MASTER -> SLAVE UART Data frame build and transmit --------------------



// ----------------- SLAVE -> MASTER UART Data frame receive and store ---------------------
void Master_Receive(uint8_t *buf)
{
	if (buf[0] < 0xA1 || buf[0] > 0xE1)										// Check if received START byte belongs to valid Slave Module range
		return;																// Reject invalid frame

	int8_t slot = GetSlotFromStart(buf[0]);									// Convert START byte to physical slave slot index

	if (slot < 0 || slot >= NUM_SLAVES)										// Check if decoded slot index is valid
		return;																// Reject invalid slot index

	if (buf[23] != (buf[0] + 1))											// Verify STOP byte against expected value
		return;																// Reject corrupted frame

	uint8_t crc = calc_crc(&buf[1], 21);									// Calculate Local CRC Data from data part of Frame
	if (crc != buf[22])														// If received CRC does not match local calculated CRC
		return;																// Reject frame

	HAL_GPIO_TogglePin(LD_B_GPIO_Port, LD_B_Pin);							// Toggle debug LED LD_B if data is received correctly

	// Store received data in struct SlaveFrame_t for each Slave Module
	memcpy((void*)&slaveData[slot].U_meas, &buf[1], sizeof(float));
	memcpy((void*)&slaveData[slot].I_meas, &buf[5], sizeof(float));

	slaveData[slot].message = buf[9];
	slaveData[slot].error   = buf[10];
	slaveData[slot].action  = buf[11];

	memcpy((void*)&slaveData[slot].temp_hsink1, &buf[12], 2);
	memcpy((void*)&slaveData[slot].temp_hsink2, &buf[14], 2);
	memcpy((void*)&slaveData[slot].temp_hsink3, &buf[16], 2);

	slave_communication_started[slot] = 1;									// Mark communication with this slave as active
	slave_last_rx[slot] = HAL_GetTick();									// Store timestamp of last valid received frame
}
// ----------------- SLAVE -> MASTER UART Data frame receive and store ---------------------



// --------------------------------- UART RX Data DMA --------------------------------------
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
	if (huart->Instance == USART2)											// Check if callback belongs to MASTER UART interface
	{
		for (uint16_t i = 0; i + 24 <= Size; )								// Process all possible 24-byte frames inside RX buffer
		{
			uint8_t start = rxBuf[i];										// Read potential START byte of frame

			if (start >= 0xA1 && start <= 0xE1)								// Check if START byte belongs to valid slave range
			{
				if (rxBuf[i + 23] == (start + 1))							// Verify STOP byte of received frame
				{
					uint8_t crc = calc_crc(&rxBuf[i + 1], 21);				// Calculate Local CRC Data from data part of Frame

					if (crc == rxBuf[i + 22])								// Check if calculated CRC matches received CRC
					{
						Master_Receive(&rxBuf[i]);							// Process valid slave frame
						i += 24;											// Jump directly to next frame position
						continue;
					}
				}
			}

			i++;															// Shift parser by one byte and search for next valid frame
		}

		HAL_UARTEx_ReceiveToIdle_DMA(master_huart, rxBuf, sizeof(rxBuf));	// Restart UART DMA reception
		__HAL_DMA_DISABLE_IT(master_huart->hdmarx, DMA_IT_HT);				// Disable DMA half-transfer interrupt
	}
}
// --------------------------------- UART RX Data DMA --------------------------------------



// ---------------------------- Received data GET function ---------------------------------
volatile SlaveFrame_t* UART_Get_All_Slave_Data(void)
{
	return slaveData;
}
// ---------------------------- Received data GET function ---------------------------------


