/*
 * Slave_ELoad.h
 *
 *  Created on: Apr 21, 2026
 *      Author: Gady-Legion
 */

#ifndef INC_SLAVE_ELOAD_H_
#define INC_SLAVE_ELOAD_H_



#include <stdint.h>
#include "DAC8552.h"



typedef struct
{
	float u_meas;
	float i_meas;

	uint8_t message;
	uint8_t error;
	uint8_t action;

	uint16_t temp_hsink1;
	uint16_t temp_hsink2;
	uint16_t temp_hsink3;

} ELoad_DataOutput_t;		// data output from Slave to Master



void ELoad_MASTER_DataGet(void);
void Slave_ELoad_UImeas(void);
void Slave_ELoad_MODE(void);
void Slave_ELoad_STOP(void);
void Slave_ELoad_Limits(void);
void Slave_ELoad_ZeroF(void);
void Slave_ELoad_LowU(void);
void Slave_ELoad_ONOFF(void);
void Slave_ELoad_iSplit(void);
void Slave_ELoad_DACout(void);
void Slave_ELoad_DataOutput(ELoad_DataOutput_t *st);
void Slave_Error_Check(void);



// ------------------------------------ ADC ------------------------------------

#define FULLSCALE_ADS131A04 			8388607.0f   					// 2^23 - 1

#define ADS131A04_VREFdivFULLSCALE		(VREF_ADS131A04 / FULLSCALE_ADS131A04)	// Sesitivity of voltage per 1LSB

// ------------------------------------ ADC ------------------------------------



// -------------------------------- ELoad Analog -------------------------------

// Voltage range selection hysteresis
#define TH_H  							(25.0f)							// Voltage switch hysteresis high tresshold
#define TH_L 							(24.8f)							// Voltage switch hysteresis low tresshold

//Coarse + Fine Current adjustment
#define TH_COARSE 						(0.009f)						// Coarse current low tresshold
#define TH_FINE   						(0.0002f)						// Fine current low tresshold

// Voltage Dividers
#define u_500V_R1 						(1000000.0f)					// 1	MΩ
#define u_500V_R2 						(4700.0f)						// 4,7	kΩ
#define u_500V_divider_ratio 			(u_500V_R2/(u_500V_R2+u_500V_R1))

#define u_25V_R1 						(1000000.0f)					// 1	MΩ
#define u_25V_R2 						(100000.0f)						// 100	kΩ
#define u_25V_divider_ratio				(u_25V_R2/(u_25V_R2+u_25V_R1))

// Current shunts
#define i_total_coarse_shunt			(0.001f)						// 1  mΩ shunt resistor
#define i_coarse_shunt					(0.025f)						// 25 mΩ shunt resistor
#define i_fine_shunt					(10.0f)							// 10 Ω  shunt resistor

// -------------------------------- ELoad Analog -------------------------------



// ------------------------------------ DAC ------------------------------------

#define DAC_coarse_R1 					(18000.0f)						// 18	kΩ
#define DAC_coarse_R2					(1000.00f)						// 1	kΩ
#define DAC_coarse_conversion			((MSB_DAC8552/VREF_DAC8552)*(i_coarse_shunt*((DAC_coarse_R1+DAC_coarse_R2)/DAC_coarse_R2))*DAC_coarse_cal)

#define DAC_fine_R1						(39000.0f)						// 39	kΩ
#define DAC_fine_R2						(10000.0f)						// 10	kΩ
#define DAC_fine_conversion				((MSB_DAC8552/VREF_DAC8552)*(i_fine_shunt*((DAC_fine_R1+DAC_fine_R2)/DAC_fine_R2))*DAC_fine_cal)

// ------------------------------------ DAC ------------------------------------




// ----------------------------- LMT86 - Temperatures --------------------------
//#define TEMP_70C_ADC   1897
//#define TEMP_65C_ADC   1976
//#define TEMP_70C_ADC   1
//#define TEMP_65C_ADC   2
#define TEMP_70C_ADC   2209		// 50c test
#define TEMP_65C_ADC   2240		// 48c test

// ----------------------------- LMT86 - Temperatures --------------------------



#endif /* INC_SLAVE_ELOAD_H_ */


