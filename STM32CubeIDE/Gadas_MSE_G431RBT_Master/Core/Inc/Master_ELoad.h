/*
 * Master_ELoad.h
 *
 *  Created on: May 2, 2026
 *      Author: Gady-Legion
 */



#ifndef INC_MASTER_ELOAD_H_
#define INC_MASTER_ELOAD_H_



#include "main.h"
#include "uart_stm32_master.h"



#define DT_SECONDS 			0.01f
#define DT_HOURS   			(DT_SECONDS / 3600.0f)

#define I_MIN_R_CALC     	0.01f
#define U_MIN_R_CALC     	0.01f
#define R_OPEN_CIRCUIT    	(-1.0f)


#define INT_ADC_FS			4095
#define INT_ADC_VDDA 		2.9f



typedef struct
{
	float u;
	float i;
	float p;
	float r;

	float c;
	float e;

	float max_temp_hsink[5];

	uint16_t u_global_limit;
	uint16_t i_global_limit;
	uint16_t p_global_limit;
	float    r_global_limit;


	uint8_t slave_state[5];

	float slave_power[5];

	float slave_temp[5];

	float flowrate;
	float temp_water_in;
	float temp_water_out;
	uint8_t pumpPWM;

	uint8_t u_usage;
	uint8_t i_usage;
	uint8_t p_usage;
	uint8_t r_usage;

} MasterToNextion_t;



extern MasterToNextion_t m2n;
extern uint32_t slave_last_rx[NUM_SLAVES];



// while loop
void Slave_Blocking_Reset(void);
void Slave_Insert(void);
void Slave_Reset_Hotplug(void);
void Slave_Lock_Info(void);
void Update_Global_Limits(void);
void ELoad_Enable(void);
void Master_ELoad_STOP(void);
void Water_Flowrate(void);
void Water_Temperature(void);
void Pump_Enable(void);
void Cooling_Power_Limit(void);
void Nextion_Data_Update(void);

// time loops
void Slave_Data_Update(void);
void Transmit_Master2Slave(void);
void Transmit_Master2Nextion(void);

// external functions
void Reset_Capacity(void);
void Reset_Energy(void);



#endif /* INC_MASTER_ELOAD_H_ */


