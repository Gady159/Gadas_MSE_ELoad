/*
 * Master_ELoad.c
 *
 *  Created on: May 2, 2026
 *      Author: Gady-Legion
 */



#include "main.h"
#include "Master_ELoad.h"
#include "uart_stm32_master.h"
#include "NX8048P050_011C.h"
#include <math.h>



extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim3;
extern uint16_t int_adc_buffer[ADC_BUFFER_LENGTH];



static uint8_t ins[5];
static uint8_t lock[5];
static uint8_t prevINS[5] = {0};
static uint32_t lastChange[5] = {0};

static uint8_t slave_n = 0;
static uint8_t control_slave_count = 0;
static uint8_t measurement_slave_count = 0;
static uint8_t regulation_slave_count = 0;

typedef enum {
	RESET_IDLE = 0,
	RESET_ACTIVE
} ResetState_t;

static ResetState_t resetState = RESET_IDLE;
static uint32_t resetStartTime = 0;
static int8_t resetSlot = -1;



static float u_meas[NUM_SLAVES];
static float i_meas[NUM_SLAVES];
static float p_meas[NUM_SLAVES];
//static float r_meas[NUM_SLAVES];

static uint8_t message[NUM_SLAVES];
static uint8_t action[NUM_SLAVES];
static uint8_t error[NUM_SLAVES];
static uint8_t slave_blocked[NUM_SLAVES] = {0};

static uint16_t temp_hsink[NUM_SLAVES];

static float total_u_meas = 0.0f;
static float total_i_meas = 0.0f;
static float total_p_meas = 0.0f;
static float total_r_meas = 0.0f;
static float total_e_meas = 0.0f;
static float total_c_meas = 0.0f;

static uint8_t u_usage = 0;
static uint8_t i_usage = 0;
static uint8_t p_usage = 0;
static uint8_t r_usage = 0;


// Total DATA prepared for every 10 ms MASTER -> SLAVE transmit
static uint8_t ELoad_on_off = 0;
static uint8_t ELoad_analog_enable = 0;
static uint8_t ELoad_pump_enable = 0;
static uint8_t ELoad_mode = 2;
static float ELoad_mode_val = 0.0;
static uint8_t ELoad_stop = 0;
static float ELoad_stop_val = 0;
static uint16_t ELoad_P_limit = 1000;
static uint16_t ELoad_I_limit = 100;
static uint16_t ELoad_U_limit = 500;
static uint16_t Reduced_ELoad_P_limit = 100;
static uint16_t ELoad_P_limit_final = 0;

uint32_t slave_last_rx[NUM_SLAVES] = {0};
uint8_t slave_communication_started[NUM_SLAVES] = {0};

static uint32_t flow_last_count = 0;
static uint32_t flow_last_tick = 0;

static float flow_l_min = 0.0f;
static uint8_t Pump_PWM_val = 0;

static float temp_water_in  = 0.0f;
static float temp_water_out = 0.0f;



MasterToNextion_t m2n;



// ------------------------------- uint16_t code to float temp value -----------------------------
static inline float LMT86_ADC_to_Temp(uint16_t adc_temp_value)
{
	// Convert digital 12bit value to mV
	float Vtemp_mV = ((float)adc_temp_value / INT_ADC_FS) * INT_ADC_VDDA * 1000.0f;

	// Coeficients from datasheet of LMT86
	float a = -0.00347f;
	float b = 10.888f;
	float c = 1777.3f - Vtemp_mV;

	// Temperature calculation from measured voltage
	float sqrt_term = sqrtf(b*b - 4*a*c);
	float temp = ((b - sqrt_term) / (2*a)) + 30.0f;

	// Return temp in °C float
	return temp;
}
// ------------------------------- uint16_t code to float temp value -----------------------------



// --------------------------------- Slave Module State Detection --------------------------------
//State			State location			Meaning						Color			Message			Corresponding Slave error value
//0				MASTER					not inserted
//1				MASTER					lock						red				HW LOCK
//2				MASTER					communication timeout		red				NO COM
//3				SLAVE					Current Mismatch			red				I MISMATCH		2
//4				SLAVE					ADC Freeze					red				ADC FREEZE		3
//5				SLAVE					Overtemperature reached		orange			OVER TEMP		4
//6				MASTER					Ready						blue			READY
//7				MASTER					Enabled						green			ENABLED
static uint8_t Slave_State(uint8_t i)
{
	// ---------------- NOT INSERTED ----------------
	if(ins[i])													// Module not inserted
	{
		return 0;
	}

	// ---------------- HW LOCK ----------------
	if(lock[i])													// Hardware lock/fault
	{
		return 1;
	}

	// ---------------- NO COMMUNICATION ----------------
	if(slave_communication_started[i])
	{
		uint32_t now = HAL_GetTick();

		if((now - slave_last_rx[i]) > 50)
		{
			return 2;											// Communication error
		}
	}

	// ---------------- SLAVE ERRORS ----------------
	switch(error[i])
	{
	case 2:														// Current mismatch
		return 3;

	case 3:														// ADC freeze
		return 4;

	case 4:														// Overtemperature
		return 5;

	default:
		break;
	}

	// ---------------- ENABLE STATE ----------------
	uint8_t enable =
			(i == 0) ? HAL_GPIO_ReadPin(EN1_GPIO_Port, EN1_Pin) :
					(i == 1) ? HAL_GPIO_ReadPin(EN2_GPIO_Port, EN2_Pin) :
							(i == 2) ? HAL_GPIO_ReadPin(EN3_GPIO_Port, EN3_Pin) :
									(i == 3) ? HAL_GPIO_ReadPin(EN4_GPIO_Port, EN4_Pin) :
											HAL_GPIO_ReadPin(EN5_GPIO_Port, EN5_Pin);

	// enabled + communicating
	if(enable)
	{
		return 7;												// Enabled
	}

	// ready but disabled
	return 6;													// Ready
}
// --------------------------------- Slave Module State Detection --------------------------------



// -------------------------- Slave Modules usability according to States ------------------------
static uint8_t Slave_Is_Control_Valid(uint8_t state)
{
	return (state != 0 && state != 1);							// Slave is valid for communication/control if it is inserted and not HW locked
}

static uint8_t Slave_Is_Regulation_Valid(uint8_t state)
{
	return (state != 0 &&										// Slave must be physically inserted
			state != 1 &&										// Slave must not have HW LOCK active
			state != 2);										// Slave must have active communication to be usable for regulation
}

// Measurements are not usable if Current Mismatch or ADC Freeze or HW Fault happen
static uint8_t Slave_Is_Measurement_Valid(uint8_t state)
{
	return (state == 5 ||										// Allow measurements even during overtemperature state
			state == 6 ||										// Allow measurements when slave is ready but disabled
			state == 7);										// Allow measurements when slave is fully enabled
}
// -------------------------- Slave Modules usability according to States ------------------------



// ------------------------------------ Set Pump PWM Duty Cycle ----------------------------------
static void Pump_PWM(uint8_t DutyCycle)
{
	if(DutyCycle > 100)											// Prevent PWM duty cycle above 100 %
		DutyCycle = 100;										// Limit duty cycle to maximum value 100 %

	uint32_t arr = htim3.Init.Period;							// Read TIM3 auto-reload register value

	uint32_t ccr =
			(DutyCycle * arr) / 100;							// Convert percentage duty cycle to timer compare value

	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, ccr);			// Update PWM compare register for pump output
}
// ------------------------------------ Set Pump PWM Duty Cycle ----------------------------------



// --------------------------------- Slave Modules Blocking Reset --------------------------------
void Slave_Blocking_Reset(void)
{
	HAL_GPIO_WritePin(RST1_GPIO_Port, RST1_Pin, GPIO_PIN_SET);
	HAL_GPIO_WritePin(RST2_GPIO_Port, RST2_Pin, GPIO_PIN_SET);
	HAL_GPIO_WritePin(RST3_GPIO_Port, RST3_Pin, GPIO_PIN_SET);
	HAL_GPIO_WritePin(RST4_GPIO_Port, RST4_Pin, GPIO_PIN_SET);
	HAL_GPIO_WritePin(RST5_GPIO_Port, RST5_Pin, GPIO_PIN_SET);

	HAL_Delay(50);

	HAL_GPIO_WritePin(RST1_GPIO_Port, RST1_Pin, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(RST2_GPIO_Port, RST2_Pin, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(RST3_GPIO_Port, RST3_Pin, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(RST4_GPIO_Port, RST4_Pin, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(RST5_GPIO_Port, RST5_Pin, GPIO_PIN_RESET);
}
// --------------------------------- Slave Modules Blocking Reset --------------------------------



// -------------------------------- Slave Modules Insert Detection --------------------------------
void Slave_Insert(void)
{
	// Detect each inserted Slave Module in Rack
	ins[0] = HAL_GPIO_ReadPin(INS1_GPIO_Port, INS1_Pin);
	ins[1] = HAL_GPIO_ReadPin(INS2_GPIO_Port, INS2_Pin);
	ins[2] = HAL_GPIO_ReadPin(INS3_GPIO_Port, INS3_Pin);
	ins[3] = HAL_GPIO_ReadPin(INS4_GPIO_Port, INS4_Pin);
	ins[4] = HAL_GPIO_ReadPin(INS5_GPIO_Port, INS5_Pin);

	uint8_t inserted_count = 0;									// Initialize inserted slave counter

	control_slave_count = 0;
	regulation_slave_count = 0;
	measurement_slave_count = 0;

	for(uint8_t i = 0; i < NUM_SLAVES; i++)						// Process maximum slave slots (5 is defined)
	{
		if(!ins[i])												// Check if slave module is physically inserted
		{
			inserted_count++;									// Increase inserted slave counter

			uint8_t state = Slave_State(i);

			if(Slave_Is_Control_Valid(state))
			{
				control_slave_count++;							// Count slave usable for communication/control
			}
			if(state == 6 || state == 7)
			{
				regulation_slave_count++;						// Count slave usable for active regulation
			}

			if(Slave_Is_Measurement_Valid(state))
			{
				measurement_slave_count++;						// Count slave usable for measurement processing
			}
		}
	}

	slave_n = inserted_count;									// Store total number of inserted slave modules
}
// -------------------------------- Slave Modules Insert Detection --------------------------------



// --------------------------------- Slave Modules Hotplug Reset ----------------------------------
void Slave_Reset_Hotplug(void)
{
	// -------------------- HOTPLUG DETECTION --------------------
	if (resetState == RESET_IDLE)								// Run hotplug detection only if no reset is currently active
	{
		for (uint8_t i = 0; i < 5; i++)
		{
			if (ins[i] != prevINS[i])							// Detect change of insert state
			{
				if ((HAL_GetTick() - lastChange[i]) > 20)		// Apply 20 ms debounce filter
				{
					lastChange[i] = HAL_GetTick();				// get time

					if (ins[i] == 1 && resetState == RESET_IDLE)// Detect rising edge of insert signal
					{
						resetSlot = i;							// Store index of hotplugged slave slot
						resetState = RESET_ACTIVE;				// Switch reset state machine to active state
						resetStartTime = HAL_GetTick();			// get time

						// Reset the given slave module according to the detected status
						switch(i)
						{
						case 0: HAL_GPIO_WritePin(RST1_GPIO_Port, RST1_Pin, GPIO_PIN_SET); break;
						case 1: HAL_GPIO_WritePin(RST2_GPIO_Port, RST2_Pin, GPIO_PIN_SET); break;
						case 2: HAL_GPIO_WritePin(RST3_GPIO_Port, RST3_Pin, GPIO_PIN_SET); break;
						case 3: HAL_GPIO_WritePin(RST4_GPIO_Port, RST4_Pin, GPIO_PIN_SET); break;
						case 4: HAL_GPIO_WritePin(RST5_GPIO_Port, RST5_Pin, GPIO_PIN_SET); break;

						break;
						}
					}
				}
			}
		}
	}

	// -------------------- LOCAL STATE SAVE --------------------
	for (uint8_t i = 0; i < 5; i++)
	{
		prevINS[i] = ins[i];									// Store current insert state for next cycle
	}

	// -------------------- RESET --------------------
	if (resetState == RESET_ACTIVE)								// Check if reset pulse is currently active
	{
		if ((HAL_GetTick() - resetStartTime) >= 50)				// Check if reset pulse duration reached 50 ms
		{

			// Release reset for the given card
			switch(resetSlot)
			{
			case 0: HAL_GPIO_WritePin(RST1_GPIO_Port, RST1_Pin, GPIO_PIN_RESET); break;
			case 1: HAL_GPIO_WritePin(RST2_GPIO_Port, RST2_Pin, GPIO_PIN_RESET); break;
			case 2: HAL_GPIO_WritePin(RST3_GPIO_Port, RST3_Pin, GPIO_PIN_RESET); break;
			case 3: HAL_GPIO_WritePin(RST4_GPIO_Port, RST4_Pin, GPIO_PIN_RESET); break;
			case 4: HAL_GPIO_WritePin(RST5_GPIO_Port, RST5_Pin, GPIO_PIN_RESET); break;
			}

			resetState = RESET_IDLE;							// Return reset state machine to idle state
		}
	}
}
// --------------------------------- Slave Modules Hotplug Reset ----------------------------------



// -------------------------------- Slave Module HW Lock Detection ---------------------------------
void Slave_Lock_Info(void)
{
	lock[0] = HAL_GPIO_ReadPin(LOCK1_GPIO_Port, LOCK1_Pin);
	lock[1] = HAL_GPIO_ReadPin(LOCK2_GPIO_Port, LOCK2_Pin);
	lock[2] = HAL_GPIO_ReadPin(LOCK3_GPIO_Port, LOCK3_Pin);
	lock[3] = HAL_GPIO_ReadPin(LOCK4_GPIO_Port, LOCK4_Pin);
	lock[4] = HAL_GPIO_ReadPin(LOCK5_GPIO_Port, LOCK5_Pin);
}
// -------------------------------- Slave Module HW Lock Detection ---------------------------------



// ------------------------------ Global User SET Limits Calculation --------------------------------
void Update_Global_Limits(void)
{
	if(regulation_slave_count == 0)								// Check if no slave module is available for regulation
	{
		// If no Slave Module is inserted, the limits go to the minimum.
		m2n.p_global_limit = 0;
		m2n.i_global_limit = 0;
		m2n.u_global_limit = 0;
		m2n.r_global_limit = -1.0f;
		return;
	}

	// If at least one Slave Module is inserted, than global limits are calculated from usable Slave Modules
	m2n.u_global_limit = ELoad_U_limit;
	m2n.i_global_limit = ELoad_I_limit * regulation_slave_count;
	m2n.p_global_limit = ELoad_P_limit_final * regulation_slave_count;
	m2n.r_global_limit = 0.5f / (10.0f * regulation_slave_count);
}
// ------------------------------ Global User SET Limits Calculation --------------------------------



// ------------------------------ Slave Module Enable Signal Control --------------------------------
void ELoad_Enable(void)
{
	for(uint8_t i = 0; i < NUM_SLAVES; i++)						// Process all slave modules
	{
		uint8_t state = Slave_State(i);							// Read current slave state


		GPIO_PinState en =
				(ELoad_analog_enable &&							// Check if global analog enable is active
						Slave_Is_Regulation_Valid(state) &&		// Check if slave is valid for regulation
						!slave_blocked[i])						// Check if slave is not locally blocked
						? GPIO_PIN_SET							// Enable slave analog stage
								: GPIO_PIN_RESET;				// Otherwise disable slave analog stage

		// According to function Enable or disable given Slave Module
		switch(i)
		{
		case 0:
			HAL_GPIO_WritePin(EN1_GPIO_Port, EN1_Pin, en);
			break;

		case 1:
			HAL_GPIO_WritePin(EN2_GPIO_Port, EN2_Pin, en);
			break;

		case 2:
			HAL_GPIO_WritePin(EN3_GPIO_Port, EN3_Pin, en);
			break;

		case 3:
			HAL_GPIO_WritePin(EN4_GPIO_Port, EN4_Pin, en);
			break;

		case 4:
			HAL_GPIO_WritePin(EN5_GPIO_Port, EN5_Pin, en);
			break;
		}
	}
}
// ------------------------------ Slave Module Enable Signal Control --------------------------------



// ----------------------------------- ELoad Stopping function --------------------------------------
void Master_ELoad_STOP(void)
{
	for(uint8_t i = 0; i < NUM_SLAVES; i++)						// Process all slave modules
	{
		// ---------------- LOW U ----------------
		if(message[i] == 1)										// Check if slave reported low voltage shutdown event
		{
			ELoad_on_off = 0;									// Force global load OFF state
			ELoad_analog_enable = 0;							// Disable all analog slave stages

			// Force all EN signals to be turned off for all Slave Modules
			HAL_GPIO_WritePin(EN1_GPIO_Port, EN1_Pin, GPIO_PIN_RESET);
			HAL_GPIO_WritePin(EN2_GPIO_Port, EN2_Pin, GPIO_PIN_RESET);
			HAL_GPIO_WritePin(EN3_GPIO_Port, EN3_Pin, GPIO_PIN_RESET);
			HAL_GPIO_WritePin(EN4_GPIO_Port, EN4_Pin, GPIO_PIN_RESET);
			HAL_GPIO_WritePin(EN5_GPIO_Port, EN5_Pin, GPIO_PIN_RESET);

			NEXTION_Action_stopOFF();							// GUI - Visual Simulation by changing buttons state to OFF

			NEXTION_SendMSG("LOW U TRGD", 4000);				// Sending MSG with information about a low voltage event

			return;
		}

		// ---------------- STOP MODE ----------------
		if(action[i] == 1)										// Check if slave requested STOP action
		{
			ELoad_on_off = 0;									// Force global load OFF state
			ELoad_analog_enable = 0;							// Disable all analog slave stages

			// Force all EN signals to be turned off for all Slave Modules
			HAL_GPIO_WritePin(EN1_GPIO_Port, EN1_Pin, GPIO_PIN_RESET);
			HAL_GPIO_WritePin(EN2_GPIO_Port, EN2_Pin, GPIO_PIN_RESET);
			HAL_GPIO_WritePin(EN3_GPIO_Port, EN3_Pin, GPIO_PIN_RESET);
			HAL_GPIO_WritePin(EN4_GPIO_Port, EN4_Pin, GPIO_PIN_RESET);
			HAL_GPIO_WritePin(EN5_GPIO_Port, EN5_Pin, GPIO_PIN_RESET);

			NEXTION_Action_stopOFF();							// GUI - Visual Simulation by changing buttons state to OFF

			NEXTION_SendMSG("STOP TRGD", 4000);					// Sending MSG with information about a STOP triggered event

			return;
		}

		// ---------------- OVERTEMP ----------------
		if(error[i] == 4)										// Check if slave is in overtemperature state
		{
			slave_blocked[i] = 1;								// Block this slave from regulation usage
		}
		else
		{
			slave_blocked[i] = 0;								// Allow slave for normal regulation usage
		}
	}
}
// ----------------------------------- ELoad Stopping function --------------------------------------



// ---------------------------------- Water Flowrate Measurement -------------------------------------
void Water_Flowrate(void)
{
	uint32_t now = HAL_GetTick();								// get time

	if((now - flow_last_tick) >= 1000)							// Run flowrate update once per second
	{
		flow_last_tick = now;

		uint32_t count = __HAL_TIM_GET_COUNTER(&htim2);			// Read pulse counter value from flow sensor timer

		uint32_t pulses = count - flow_last_count;				// Calculate number of pulses since previous update

		flow_last_count = count;								// Store current pulse counter value

		// YF-B1:
		// f = 11 * Q(l/min)
		flow_l_min = (float)pulses / 11.0f;						// Convert pulse frequency to coolant flowrate in l/min
	}
}
// ---------------------------------- Water Flowrate Measurement -------------------------------------



// --------------------------------- Water Temperature Measurement ------------------------------------
void Water_Temperature(void)
{
	temp_water_in =
			LMT86_ADC_to_Temp(int_adc_buffer[0]);				// Convert ADC value of water input sensor to temperature in °C

	temp_water_out =
			LMT86_ADC_to_Temp(int_adc_buffer[1]);				// Convert ADC value of water output sensor to temperature in °C
}
// --------------------------------- Water Temperature Measurement ------------------------------------



// ----------------------------------- Pump Enable/PWM Regulation -------------------------------------
void Pump_Enable(void)
{
	if(ELoad_pump_enable)										// Check if pump enable request is active
	{
		Pump_PWM_val = 100;										// Set pump PWM duty cycle to 100 %
		Pump_PWM(Pump_PWM_val);									// Apply PWM output to pump
	}
	else
	{
		Pump_PWM_val = 0;										// Set pump PWM duty cycle to 0 %
		Pump_PWM(Pump_PWM_val);									// Apply PWM output to pump
	}
}
// ----------------------------------- Pump Enable/PWM Regulation -------------------------------------



// ----------------------------- Power Limitation by Cooling Capability -------------------------------
void Cooling_Power_Limit(void)
{
	if(flow_l_min >= 10.0f)										// If coolant flowrate is higher than 10 l/m
	{
		ELoad_P_limit_final = ELoad_P_limit;					// Enable full power per Slave Module (1000 W)
	}
	else
	{
		ELoad_P_limit_final = Reduced_ELoad_P_limit;			// Enable Reduced power per Slave Module (100 W)
	}
}
// ----------------------------- Power Limitation by Cooling Capability -------------------------------



// ------------------------------ Get Control Typing Data from Nextion --------------------------------
void Nextion_Data_Update(void)
{
	TypingState_t ts = UART_Get_Nextion_Data();					// Read latest control data received from Nextion GUI

	ELoad_on_off = ts.on_off;									// Update global electronic load ON/OFF state
	ELoad_analog_enable = ts.analog_enable;						// Update analog enable state for slave modules
	ELoad_mode   = ts.mode;										// Update selected operating mode

	if(ts.mode >= 1 && ts.mode <= 4)							// Check if selected mode is valid
	{
		ELoad_mode_val = ts.saved_value[ts.mode - 1];			// Load stored setpoint value for selected mode
	}
	else
	{
		ELoad_mode_val = 0.0f;									// Force setpoint to zero for invalid mode
	}

	ELoad_stop      	= ts.stop;								// Update STOP mode enable state
	ELoad_stop_val  	= ts.saved_stop;						// Update STOP mode threshold value
	ELoad_pump_enable 	= ts.pump_enable;						// Update pump enable state
}
// ------------------------------ Get Control Typing Data from Nextion --------------------------------



// -------------------------------- Update Data from Local Functions ----------------------------------
void Slave_Data_Update(void)
{
	// Reset total parameters
	total_u_meas = 0.0f;
	total_i_meas = 0.0f;
	total_p_meas = 0.0f;
	total_r_meas = 0.0f;

	float u_sum = 0.0f;											// temporary voltage sum for later averaging
	uint8_t active_count = 0;									// Count for valid measuring Slave Modules

	for(uint8_t i = 0; i < NUM_SLAVES; i++)						// Process all Slave Modules
	{
		if(ins[i])												// Check if Slave Module is NOT inserted in Rack
		{
			slave_communication_started[i] = 0;					// Clear communication started flag
			slave_last_rx[i] = 0;								// Reset last RX timestamp

			// Clear all measured parameters for Slave Module that is NOT inserted
			u_meas[i] = 0.0f;
			i_meas[i] = 0.0f;
			p_meas[i] = 0.0f;

			message[i] = 0;
			action[i]  = 0;
			error[i]   = 0;

			temp_hsink[i] = 0xFFFF;

			continue;
		}

		SlaveFrame_t data;										// Local buffer for received slave data

		__disable_irq();										// Temporarily disable interrupts for atomic copy
		data = slaveData[i];									// Copy shared slave UART data buffer
		__enable_irq();											// Re-enable interrupts

		// Store and calculate measured parameters for given Slave Module
		u_meas[i] = data.U_meas;
		i_meas[i] = data.I_meas;

		message[i] = data.message;
		action[i]  = data.action;
		error[i]   = data.error;

		p_meas[i] = u_meas[i] * i_meas[i];

		uint16_t t1 = data.temp_hsink1;
		uint16_t t2 = data.temp_hsink2;
		uint16_t t3 = data.temp_hsink3;

		uint16_t min = t1;										// lowest uint16_t (lowest voltage = highest LMT86 temperature)

		if(t2 < min) min = t2;
		if(t3 < min) min = t3;

		temp_hsink[i] = min;									// Sensor with lowest uint16t value is selected as highest temperature


		uint8_t state = Slave_State(i);							// Get evaluated slave state


		if(Slave_Is_Measurement_Valid(state))					// Use slave only if measurements are valid
		{
			u_sum += u_meas[i];									// Add slave voltage to averaging sum
			total_i_meas += i_meas[i];							// Add slave current to total current
			total_p_meas += p_meas[i];							// Add slave power to total power

			active_count++;										// Increase valid slave counter
		}
	}

	if(active_count > 0)										// Check if at least one valid slave is active
	{
		total_u_meas = u_sum / active_count;					// Calculate average DUT voltage
	}
	else
	{
		total_u_meas = 0.0f;									// Force voltage to zero if no valid slave exists
	}

	if((total_i_meas > I_MIN_R_CALC) &&							// Check if current is high enough for valid resistance calculation
			(total_u_meas > U_MIN_R_CALC))						// Check if voltage is high enough for valid resistance calculation
	{
		total_r_meas = total_u_meas / total_i_meas;				// Calculate equivalent DUT resistance
	}
	else
	{
		total_r_meas = R_OPEN_CIRCUIT;							// Set resistance to open-circuit value
	}


	total_c_meas += total_i_meas * DT_HOURS;					// Integrate current over time to calculate capacity
	total_e_meas += total_p_meas * DT_HOURS;					// Integrate power over time to calculate energy



	float usage =
			(total_u_meas / 500.0f) * 100.0f;					// Calculate voltage usage percentage

	if(usage > 100.0f)
		usage = 100.0f;											// Limit voltage usage to 100 %

	u_usage = (uint8_t)usage;

	if(m2n.i_global_limit > 0)									// Check if valid current limit exists
	{
		float usage =											// Calculate current usage percentage
				(total_i_meas / (float)m2n.i_global_limit) * 100.0f;

		if(usage > 100.0f)
			usage = 100.0f;										// Limit current usage to 100 %

		i_usage = (uint8_t)usage;
	}
	else
	{
		i_usage = 0;											// Force usage to zero if limit is invalid
	}

	if(m2n.p_global_limit > 0)									// Check if valid power limit exists
	{
		float usage =											// Calculate power usage percentage
				(total_p_meas / (float)m2n.p_global_limit) * 100.0f;

		if(usage > 100.0f)
			usage = 100.0f;										// Limit power usage to 100 %

		p_usage = (uint8_t)usage;
	}
	else
	{
		p_usage = 0;											// Force usage to zero if limit is invalid
	}

	if((m2n.r_global_limit > 0.0f) &&							// Check if valid resistance limit exists
			(total_r_meas != R_OPEN_CIRCUIT))					// Check if measured resistance is valid
	{

		float usage =											// Calculate resistance usage percentage (R usage is inverted from absolute measured value)
				(m2n.r_global_limit / total_r_meas) * 100.0f;

		if(usage > 100.0f)
			usage = 100.0f;										// Limit resistance usage to 100 %

		r_usage = (uint8_t)usage;
	}
	else
	{
		r_usage = 0;											// Force usage to zero if resistance is invalid
	}
}
// -------------------------------- Update Data from Local Functions ----------------------------------



// ---------------------------------- Transmit from Master to Slave -----------------------------------
void Transmit_Master2Slave(void)
{
	if(control_slave_count == 0)								// Check if no slave module is available for communication
	{
		return;													// Skip transmission if no valid slave exists
	}

	float slave_mode_val = 0.0f;								// Local mode value prepared for individual slave modules

	switch(ELoad_mode)
	{
	case 1:														// CV Mode

		slave_mode_val = ELoad_mode_val;						// Send identical voltage setpoint to all slave modules

		break;

	case 2:														// CC Mode

		if(regulation_slave_count > 0)							// Check if at least one regulating slave exists
		{
			slave_mode_val =
					ELoad_mode_val / regulation_slave_count;	// Split total current equally between active slave modules
		}
		else
		{
			slave_mode_val = 0.0f;								// Force current setpoint to zero if no slave is available
		}

		break;

	case 3:														// CP Mode

		if(regulation_slave_count > 0)							// Check if at least one regulating slave exists
		{
			slave_mode_val =
					ELoad_mode_val / regulation_slave_count;	// Split total power equally between active slave modules
		}
		else
		{
			slave_mode_val = 0.0f;								// Force power setpoint to zero if no slave is available
		}

		break;

	case 4:														// CR Mode

		if(regulation_slave_count > 0)							// Check if at least one regulating slave exists
		{
			slave_mode_val =
					ELoad_mode_val * regulation_slave_count;	// Recalculate equivalent parallel resistance for each slave
		}
		else
		{
			slave_mode_val = 999999.0f;							// Simulate open circuit resistance if no slave is available
		}

		break;

	default:

		slave_mode_val = 0.0f;									// Force invalid mode setpoint to zero

		break;
	}

	// Transmit identical control data to all available Slave Modules
	Master_Transmit(
			ELoad_on_off,
			ELoad_mode,
			slave_mode_val,
			ELoad_stop,
			ELoad_stop_val,
			ELoad_P_limit_final,
			ELoad_I_limit,
			ELoad_U_limit
	);
}
// ---------------------------------- Transmit from Master to Slave -----------------------------------



// --------------------------------- Transmit from Master to Nextion ----------------------------------
void Transmit_Master2Nextion(void)
{
	// Copy all basic measured and calculated parameters to Nextion data struct
	m2n.u = total_u_meas;
	m2n.i = total_i_meas;
	m2n.p = total_p_meas;
	m2n.r = total_r_meas;

	m2n.c = total_c_meas;
	m2n.e = total_e_meas;

	for(uint8_t i = 0; i < NUM_SLAVES; i++)						// Process all slave modules
	{
		if(temp_hsink[i] == 0xFFFF)								// Check if heatsink temperature value is invalid
		{
			m2n.max_temp_hsink[i] = 0.0f;						// Force invalid temperature to zero
		}
		else
		{
			// Convert hottest heatsink ADC value to temperature
			m2n.max_temp_hsink[i] = LMT86_ADC_to_Temp(temp_hsink[i]);
		}

		m2n.slave_power[i] = p_meas[i];							// Copy measured slave power of each Slave Module
		m2n.slave_state[i] = Slave_State(i);					// Copy detected state of each Slave Module
	}

	m2n.pumpPWM = Pump_PWM_val;									// Copy pump PWM
	m2n.temp_water_in  = temp_water_in;							// Copy input  water temperature
	m2n.temp_water_out = temp_water_out;						// Copy output water temperature
	m2n.flowrate = flow_l_min;									// Copy coolant flowrate

	// Copy calculated usage of basic parameters
	m2n.u_usage = u_usage;
	m2n.i_usage = i_usage;
	m2n.p_usage = p_usage;
	m2n.r_usage = r_usage;

	NEXTION_Transmit(&m2n);										// Send all prepared measurements to Nextion display
}
// --------------------------------- Transmit from Master to Nextion ----------------------------------



// -------------------------------- Capacity and Energy Counter Reset ---------------------------------
void Reset_Capacity(void)
{
	total_c_meas = 0.0f;
}

void Reset_Energy(void)
{
	total_e_meas = 0.0f;
}
// -------------------------------- Capacity and Energy Counter Reset ---------------------------------


