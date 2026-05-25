


#ifndef INC_NX8048P050_011C_H_
#define INC_NX8048P050_011C_H_



#include "main.h"
#include "Master_ELoad.h"



void NEXTION_ProcessQueue(void);
void UART_Nextion_Init(UART_HandleTypeDef *huart);
void NEXTION_SendNum_DMA(char *obj, int32_t num);
void NEXTION_SendCmd_DMA(const char *component, const char *property, int32_t value);
void NEXTION_SendString_DMA(const char *component, const char *property, const char *data);
void NEXTION_SendMSG(const char *message, uint32_t time_ms);
void NEXTION_SendERR(const char *error, uint32_t time_ms);
void NEXTION_ProcessMessages(void);
void NEXTION_Action_stopOFF(void);
void NEXTION_Action_stopOVERHEAT(void);
void NEXTION_Transmit(const MasterToNextion_t *m2n);
void NEXTION_Receive_DMA(void);
void UART_Nextion_RxCpltCallback(UART_HandleTypeDef *huart);



uint8_t get_rxNextionBuf(void);



typedef struct
{
	uint8_t on_off;           			// 0 = off, 1 = on; power state of the device¨
	uint8_t analog_enable;				// 0 = enable signal off, 1 = enable signal on
	uint8_t pump_enable;				// 0 = Pump off, 1 = Pump on
	uint8_t active;           			// 1 = currently editing a value (typing active)
	uint8_t mode;             			// 1 = CV, 2 = CC, 3 = CP, 4 = CR; current mode
	uint8_t stop;             			// 0 = off, 1 = on; STOP button state
	char input_buf[12];       			// buffer for user input (typing)
	uint8_t pos;              			// current position in input_buf
	uint8_t dot_present;      			// 1 = decimal point entered, 0 = no decimal point
	float value;              			// temporary value being typed
	float saved_value[4];     			// stored values for each mode: [0] CV, [1] CC, [2] CP, [3] CR
	float saved_stop;         			// stored STOP value
	uint8_t CE_reset_pending; 			// pending reset for cumulative energy or capacity
	uint8_t stop_active;      			// 1 = STOP editing active, 0 = inactive
	char stop_buf[12];        			// buffer for STOP input
	uint8_t stop_pos;         			// current position in stop_buf
	uint8_t stop_dot;         			// 1 = decimal point entered in stop_buf, 0 = no decimal point
	float stop_value;         			// temporary STOP value being edited
} TypingState_t;



#define NEXTION_DMA_QUEUE_SIZE 100		// UART DMA QUEUE buffer length



typedef struct
{
	uint8_t buf[50];
	uint16_t len;
} NextionDMAItem_t;



TypingState_t UART_Get_Nextion_Data(void);



extern volatile uint8_t rxNextionBuf[4];
extern volatile uint8_t nextion_dma_busy;


#endif /* INC_NX8048P050_011C_H_ */


