


#ifndef INC_UART_STM32_SLAVE_H_
#define INC_UART_STM32_SLAVE_H_

#include "main.h"



// UART Rack communication
#define START_MASTER  0xF1	// MASTER Start Byte
#define STOP_MASTER   0xF2	// MASTER Stop 	Byte

#define RESERVED	  0x00



typedef struct {
	uint8_t  on_off;
	uint8_t  mode;
	float mode_set;
	uint8_t  stop;
	float stop_set;
	uint16_t P_limit;
	uint16_t I_limit;
	uint16_t U_limit;
} MasterFrame_t;			// data from MASTER to SLAVE



typedef struct {
	float U_meas;
	float I_meas;
	uint8_t  message;
	uint8_t  error;
	uint8_t  action;
	uint16_t temp_hsink1;
	uint16_t temp_hsink2;
	uint16_t temp_hsink3;
} SlaveFrame_t;				// data from SLAVE to MASTER



void UART_STM32_Slave_Init(UART_HandleTypeDef *huart);
void Slave_Receive(uint8_t *buf);
void Slave_Transmit_Prepare(float U_meas, float I_meas, uint8_t message, uint8_t error, uint8_t action, uint16_t temp_hsink1, uint16_t temp_hsink2, uint16_t temp_hsink3);
void UART_Slave_Transmit(void);
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size);

MasterFrame_t UART_Get_Master_Data(void);



#endif


