


#ifndef INC_UART_STM32_MASTER_H_
#define INC_UART_STM32_MASTER_H_



#include "main.h"



#define START_MASTER  	0xF1		// MASTER (Control) START BYTE
#define STOP_MASTER   	0xF2		// MASTER (Control) STOP  BYTE

#define RESERVED	  	0x00		// ZERO RESERVED BYTE

#define NUM_SLAVES		5			// Maximum number of Slave Modules in Rack



typedef struct {
	float 	 U_meas;
	float 	 I_meas;
	uint8_t  message;
	uint8_t  error;
	uint8_t  action;
	uint16_t temp_hsink1;
	uint16_t temp_hsink2;
	uint16_t temp_hsink3;
} SlaveFrame_t;



extern volatile SlaveFrame_t slaveData[NUM_SLAVES];



void UART_STM32_Master_Init(UART_HandleTypeDef *huart);
void Master_Transmit(uint8_t on_off, uint8_t mode, float mode_val, uint8_t stop, float stop_val, uint16_t P_limit, uint16_t I_limit, uint16_t U_limit);
void Master_Receive(uint8_t *buf);
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart);



volatile SlaveFrame_t* UART_Get_All_Slave_Data(void);


#endif /* INC_UART_STM32_MASTER_H_ */


