/*
 * Slave_ELoad.c
 *
 *  Created on: Apr 21, 2026
 *      Author: Gady-Legion
 */



#include "Slave_ELoad.h"
#include "ADS131A0x.h"
#include "DAC8552.h"
#include "uart_stm32_slave.h"
#include "Calibration.h"

#include "main.h"
#include <math.h>
#include <stdlib.h>



extern volatile uint8_t ads_new_data_ready;
extern uint16_t int_adc_buffer[ADC_BUFFER_LENGTH];
static t_ADS131A0xData adcData;
extern MasterFrame_t masterDataGet;
extern DAC8552_HandleTypeDef hdac8552;



static float u_500V;
static float u_25V;
float u_meas;

static float i_100A;
static float i_100mA;
float i_meas;

static float i_set;
static float i_set_coarse;
static float i_set_fine;

uint8_t message = 0;
uint8_t error   = 0;
uint8_t action  = 0;

static uint8_t local_on_off = 0;
static uint8_t master_on_off_prev = 0;
static uint8_t ELoad_ready = 0;

volatile uint32_t last_adc_update = 0;
volatile uint32_t last_packet_time = 0;
volatile uint8_t communication_started = 0;
volatile uint8_t adc_started = 0;
volatile uint32_t split_change_time = 0;
static int coarse_steps = 0;
static uint8_t low_u_reached = 0;



typedef struct
{
	float Kp;
	float Ki;
	float integrator;
	float out_min;
	float out_max;
} PI_t;

static PI_t cv_PI =
{
		.Kp = 0.2f,
		.Ki = 5.0f,
		.integrator = 0.0f,
		.out_min = 0.0f,
		.out_max = 10.0f
};



// --------------------------- Get data received from MASTER ------------------------------
void ELoad_MASTER_DataGet(void)
{
	masterDataGet = UART_Get_Master_Data();				// Copy latest received UART frame from Master to local Slave structure
}
// --------------------------- Get data received from MASTER ------------------------------



// ------------------------ Hysteresis voltage range selection ----------------------------
static uint8_t use500 = 1;
static inline float u_meas_select(float u_25V, float u_500V)
{
	// - if the 500 V range is active, it remains active until u_500V falls below TH_L (24,8 V)
	// - if the 25 V range is active, switching to the 500 V range occurs only after u_500V exceeds TH_H (25 V)
	use500 = (use500 && (u_500V >= TH_L)) || (!use500 && (u_500V > TH_H));

	// Range-dependent voltage selection without conditional branches:
	// - use500 == 1 → return value from the 500 V measurement path
	// - use500 == 0 → return value from the 25 V measurement path
	return use500 * u_500V + (!use500) * u_25V;
}
// ------------------------ Hysteresis voltage range selection ----------------------------



// --------------------------- ADC raw value to raw voltage -------------------------------
static inline float adc_to_volts(uint32_t raw)
{
	int32_t v = ((int32_t)(raw << 8)) >> 8;				// Sign-extend 24-bit ADC value to signed 32-bit

	if(v < 0)
	{
		v = 0;											// Only positive measurement, noise can cause slightly negative measurement, that is forced to zero.
	}

	return (float)v * ADS131A04_VREFdivFULLSCALE;		// Convert to real float voltage off voltage present on ADC differential input
}
// --------------------------- ADC raw value to raw voltage -------------------------------



// ---------------- User set current splitted to fine and coarse part ---------------------
static void split_current(float i_set)
{
	int total_mA = (int)(i_set * 1000.0f + 0.5f);		// Convert requested current from A to mA with rounding

	if(abs(total_mA - coarse_steps * 100) > 500)		// Check if current jumped too far from current coarse step
	{
		coarse_steps = total_mA / 100;					// Re-synchronize coarse steps to requested current
	}

	int center_mA = coarse_steps * 100;					// Calculate current center point of coarse step

	// ----------------- HYSTERESIS -----------------
	int upper = center_mA + 110;						// Upper hysteresis threshold
	int lower = center_mA - 10;							// Lower hysteresis threshold

	if(total_mA >= upper)
	{
		coarse_steps++;									// Increase coarse current step
	}
	else if(total_mA <= lower)
	{
		coarse_steps--;									// Decrease coarse current step
	}

	// ----------------- PROTECTION -----------------
	if(coarse_steps < 0)								// If coarse step is negative
	{
		coarse_steps = 0;								// Prevent negative coarse step value
	}

	center_mA = coarse_steps * 100;						// Recalculate current center after hysteresis update

	int fine_mA = total_mA - center_mA;					// Calculate remaining fine current part

	if(fine_mA < 0)										// If coarse step is negative
	{
		fine_mA = 0;									// Prevent negative fine current
	}

	if(fine_mA > 100)
	{
		fine_mA = 100;									// Limit fine current to 100 mA range
	}

	// ------------------ OUTPUTS -------------------

	i_set_coarse = coarse_steps * 0.01f;				// Convert coarse current back to amps
	i_set_fine   = fine_mA * 0.001f;					// Convert fine current back to amps

	// ---------------- GPIO CONTROL ----------------

	if(coarse_steps == 0)								// If Coarse Channel is NOT used
	{
		HAL_GPIO_WritePin(AN_COARSE_OFF_GPIO_Port,
				AN_COARSE_OFF_Pin,
				GPIO_PIN_SET);							// Disable Coarse Channel by HW
	}
	else
	{
		HAL_GPIO_WritePin(AN_COARSE_OFF_GPIO_Port,
				AN_COARSE_OFF_Pin,
				GPIO_PIN_RESET);
	}

	if(fine_mA == 0)									// If Fine Channel is NOT used
	{
		HAL_GPIO_WritePin(AN_FINE_OFF_GPIO_Port,
				AN_FINE_OFF_Pin,
				GPIO_PIN_SET);							// Disable Fine Channel by HW
	}
	else
	{
		HAL_GPIO_WritePin(AN_FINE_OFF_GPIO_Port,
				AN_FINE_OFF_Pin,
				GPIO_PIN_RESET);
	}
}
// ---------------- User set current splitted to fine and coarse part ---------------------



// ------------------- PI Regulator for Constant Voltage (CV) Mode ------------------------
static float PI_CV(PI_t *pi, float setpoint, float measured, float dt)
{
	float error = measured - setpoint;					// calculate difference between measured and set constant voltage

	float P = pi->Kp * error;							// proportional part of regulator

	float I_new = pi->integrator + pi->Ki * error * dt;	// new integral part of regulator

	float out = P + I_new;								// PI controller output

	if(out > pi->out_max)
	{
		out = pi->out_max;								// Apply upper output saturation
		if(error < 0)									// Allow integrator update only if error drives output back from saturation
		{
			pi->integrator = I_new;
		}
	}
	else if(out < pi->out_min)
	{
		out = pi->out_min;								// Apply lower output saturation
		if(error > 0)
		{
			pi->integrator = I_new;
		}
	}
	else
	{
		pi->integrator = I_new;							// No saturation: update integrator normally
	}

	return out;
}
// ------------------- PI Regulator for Constant Voltage (CV) Mode ------------------------



// --------------------------------- Hard set limits --------------------------------------
static void apply_limits(float* i_set_ptr, float u_meas, float I_limit, float P_limit)
{
	float i_set = *i_set_ptr;                 			// Copy requested current setpoint to local variable

	if(i_set > I_limit)									// If set current is higher than Slave Module limit
	{
		i_set = I_limit;								// Limit current to maximum allowed current
	}

	float max_i_from_power = i_set;						// Initialize maximum current allowed by power limit

	if(P_limit > 0.0f)
	{
		if(u_meas > 0.05f)								// I ELoad Voltage is is higher than 50 mV
		{
			max_i_from_power = P_limit / u_meas;		// Calculate maximum current allowed by power limit
		}
		else
		{
			max_i_from_power = 0.0f;					// if voltage is lower than 50 mV, set i_set to zero
		}

		if(max_i_from_power < i_set)					// If recalculated power-based current limit is higher than maximum HW Slave current limit
		{
			i_set = max_i_from_power;					// Apply calculated power-based current limit
		}
	}

	const float R_min = 0.05f;							// Minimum allowed equivalent resistance definition
	// IXTH30N60L2 in each Coarse Channel have Rds(on) = 0,24 Ω at 25°c, but due to heating this value can be up to Rds(on) = 0,5 Ω.
	// To prevent transconductance stability oscillations, resistance limit of minimum 0,5 Ω is hard coded
	// 10 Coarse Channels are in parallel - that gives 0,05 Ω constant.

	if(u_meas > 0.05f)
	{
		float max_i_from_resistance = u_meas / R_min;	// Calculate maximum current allowed by resistance limit

		if(max_i_from_resistance < i_set)				// If recalculated resistance-based current limit is higher than maximum HW Slave current limit
		{
			i_set = max_i_from_resistance;				// Apply resistance-based current limit
		}
	}
	else
	{
		i_set = 0.0f;									// Force current to zero at very low voltage
	}

	*i_set_ptr = i_set;									// Store final limited current value
}
// --------------------------------- Hard set limits --------------------------------------



// --------------------- Measured voltage and current processing --------------------------
void Slave_ELoad_UImeas(void)
{
	if(ads_new_data_ready)								// if new data from ADS131A04 is ready
	{

		ads_new_data_ready = 0;							// ready flag is reseted

		last_adc_update = HAL_GetTick();				// get time
		adc_started = 1;								// ADC start flag for Slave error determination

		adcData = ADS131A0xGetChannels();				// ADC data get command



		//  4 Channel voltage and current measurement

		// 500 V range voltage measurement		-		1. FDA
		u_500V = ((1.0f/u_500V_divider_ratio)*(float)adc_to_volts(adcData.Ch1))*u_500V_linear-u_500V_offset;

		// 25 V range voltage measurement		-		2. FDA
		u_25V = ((1.0f/u_25V_divider_ratio)*(float)adc_to_volts(adcData.Ch2))*u_25V_linear-u_25V_offset;

		// Fine current measurement				-		3. FDA
		i_100mA = adc_to_volts(adcData.Ch3)/(i_fine_shunt*i_fine_gain)-i_fine_offset;

		// Coarse current measurement			-		4. FDA
		i_100A  = adc_to_volts(adcData.Ch4)/(i_total_coarse_shunt*i_coarse_gain)-i_coarse_offset;



		u_meas = u_meas_select(u_25V, u_500V);			// Voltage range selection
		if(u_meas < 0) u_meas = 0;						// removes small negative DC offset around zero
		if(HAL_GPIO_ReadPin(INFO_unc_GPIO_Port, INFO_unc_Pin) == 1)	// if U- and I- is not connected
		{
			u_meas = 0;									// measured voltage will be forced to zero
		}



		// logical current measurement suppression
		float i_total = 0.0f;

		uint8_t load_on = HAL_GPIO_ReadPin(AN_ON_OFF_GPIO_Port, AN_ON_OFF_Pin);

		if ((i_set_coarse >= TH_COARSE) && load_on)		// if Coarse current channel is under load
		{
			i_total += i_100A;							// include Coarse (100 A range) current measurement to total current
		}

		if ((i_set_fine >= TH_FINE) && load_on)			// if Fine current channel is under load
		{
			i_total += i_100mA;							// include Fine (100 mA range) current measurement to total current
		}

		i_meas = i_total;

		if (!load_on)									// if ELoad is OFF
		{
			i_meas = 0.0f;								// force measured current to 0
		}

		if (i_meas < 0.0f)								// if measured current is negative
		{
			i_meas = 0.0f;								// force measured current to 0
		}

		if (u_meas < 0.01f)								// if measured voltage is less than 10 mV (can be noise)
		{
			i_meas = 0.0f;								// force measured current to 0
		}
	}
}
// --------------------- Measured voltage and current processing --------------------------



// ------------------------- Mode set function (CV/CC/CP/CR) ------------------------------
void Slave_ELoad_MODE(void)
{
	if(error != 0)										// If any local Slave error is present
	{
		i_set = 0;										// Force current setpoint to zero

		HAL_GPIO_WritePin(AN_ON_OFF_GPIO_Port,
				AN_ON_OFF_Pin,
				GPIO_PIN_RESET);						// Also turn OFF analog ON/OFF signal

		return;
	}

	HAL_GPIO_WritePin(AN_ON_OFF_GPIO_Port,
			AN_ON_OFF_Pin,
			local_on_off);								// Apply local ON/OFF state to hardware output

	if(local_on_off == 0)								// is load is locally OFF
	{
		i_set = 0;										// Force current setpoint to zero
		return;											// And leave function
	}

	switch(masterDataGet.mode)
	{
	case 1:												// CV mode
	{
		float dt = 0.001f;								// PI regulator update period
		float u_set = masterDataGet.mode_set;			// Requested voltage setpoint from MASTER

		i_set = PI_CV(&cv_PI, u_set, u_meas, dt);		// Calculate current setpoint using PI regulator
	}
	break;

	case 2:												// CC mode
		i_set = masterDataGet.mode_set;					// Directly use requested current setpoint
		break;

	case 3:												// CP mode
		if(u_meas > 0.1f)								// if Voltage is higher than 100 mV
		{
			i_set = masterDataGet.mode_set / u_meas;	// Calculate current setpoint from requested power and measured voltage
		}
		else
		{
			i_set = 0;									// Otherwise set current setpoint to zero
		}
		break;

	case 4:												// CR mode
		i_set = u_meas / masterDataGet.mode_set;		// Calculate current setpoint from measured voltage and requested resistance
		break;

	default:
		i_set = 0;										// Force current setpoint to zero for invalid mode

		HAL_GPIO_WritePin(AN_ON_OFF_GPIO_Port,
				AN_ON_OFF_Pin,
				GPIO_PIN_RESET);						// And also turn Analog ON/OFF signal OFF
		break;
	}
}
// ------------------------- Mode set function (CV/CC/CP/CR) ------------------------------




// ------------------------------- STOP mode function -------------------------------------
void Slave_ELoad_STOP(void)
{
	static uint8_t  stop_active = 0;
	static uint32_t stop_timestamp = 0;
	uint8_t stop_condition_reached = 0;

	if(masterDataGet.stop == 1)												// if STOP mode is turned on by user
	{
		if(masterDataGet.mode == 1)											// if mode selected is CV
		{
			if(i_meas <= masterDataGet.stop_set)
			{
				stop_condition_reached = 1;									// STOP condition reached flag
			}
		}

		// if mode selected is CC, CP and CR
		else if(masterDataGet.mode == 2 || masterDataGet.mode == 3 || masterDataGet.mode == 4)
		{
			if(u_meas <= masterDataGet.stop_set)
			{
				stop_condition_reached = 1;									// STOP condition reached flag
			}
		}

		if(stop_active == 0 && stop_condition_reached == 1)					// STOP sequence can be started only once in row
		{
			stop_active = 1;												// STOP in working mode flag
			stop_timestamp = HAL_GetTick();									// Get real time

			action = 1;														// Action request flag representing that STOP mode has been reached and turn OFF is reqested from MASTER side
		}

		if(stop_active == 1)												// if STOP mode is active
		{
			i_set = 0;														// force i_set to zero immidiatelly after STOP was triggered

			if((HAL_GetTick() - stop_timestamp) >= 20)						// force off load for 20 ms to ensure that if next data frame from MASTER still have ON flag, this will override it
			{
				stop_active = 0;											// STOP is no longer active
				action = 0;													// action reset
			}
		}
	}
	else
	{
		stop_active = 0;
		action = 0;
	}
}
// ------------------------------- STOP mode function -------------------------------------



// ------------------------------ Hard limit function -------------------------------------
void Slave_ELoad_Limits(void)
{
	// apply hard limits for electronic load
	apply_limits(&i_set, u_meas, masterDataGet.I_limit, masterDataGet.P_limit);
}
// ------------------------------ Hard limit function -------------------------------------



// ----------------------------- Force to zero function -----------------------------------
void Slave_ELoad_ZeroF(void)
{
	if(HAL_GPIO_ReadPin(INFO_low_U_GPIO_Port, INFO_low_U_Pin) == 1)			// if input voltage is under 500 mV or if U- and I- is not connected together
	{
		i_set = 0;															// i_set is forced to 0
	}
}
// ----------------------------- Force to zero function -----------------------------------



// -------------------------- Low U reached while operation -------------------------------
void Slave_ELoad_LowU(void)
{
	// automatic shutdown by low voltage
	if(masterDataGet.on_off == 1 &&
			local_on_off == 1 &&
			HAL_GPIO_ReadPin(INFO_low_U_GPIO_Port,
					INFO_low_U_Pin) == 1)				// If voltage drops below 500 mV and Master control on_off signal is still 1
	{
		low_u_reached = 1;								// Means that DUT unexpectedly drops voltage most probably because overcurrent protection
	}

	if(masterDataGet.on_off == 0)						// If Master send 0 on_off control signal
	{
		low_u_reached = 0;								// Clear low voltage event after MASTER turns load OFF
	}

	if(low_u_reached)									// If unexpected voltage drop happen
	{
		message = 1;									// Send low voltage warning message to MASTER
	}
	else
	{
		message = 0;
	}
}
// -------------------------- Low U reached while operation -------------------------------



// ----------------------------- Local ON/OFF logic ---------------------------------------
// This function simulates a real analog circuit creating the same AND protection and rising edge logic for the on/off signal
void Slave_ELoad_ONOFF(void)
{
	uint8_t conditions = 1;								// Assume all safety conditions are valid



	if(HAL_GPIO_ReadPin(INFO_low_U_GPIO_Port,
			INFO_low_U_Pin) == 1)						// If low voltage is detected
	{
		conditions = 0;									// Block ELoad operation
	}

	if(HAL_GPIO_ReadPin(INFO_unc_GPIO_Port,
			INFO_unc_Pin) == 1)							// If U- & I- wires of ELoad are detected unconnected
	{
		conditions = 0;									// Block ELoad operation
	}

	if(HAL_GPIO_ReadPin(SLAVE_EN_GPIO_Port,
			SLAVE_EN_Pin) == 0)							// If analog EN signal is missing
	{
		conditions = 0;									// Block ELoad operation
	}

	if(error != 0)										//  If any local error is active
	{
		conditions = 0;									// Block ELoad operation
	}



	// If it were just an AND gate, it would mean that for ELoad to run, it would only be enough to meet all the conditions
	// However, for safety reasons and to prevent oscillations, it is necessary to turn on the local on_off signal in the last step for the load to run.
	// This will prevent the ELoad from constantly turning on automatically if the voltage keeps falling and rising
	uint8_t rising_edge =
			(masterDataGet.on_off == 1 &&
					master_on_off_prev == 0);			// Detect rising edge from previous OFF state

	master_on_off_prev = masterDataGet.on_off;			// Store current ON/OFF state for next cycle

	if(conditions && rising_edge)
	{
		ELoad_ready = 1;								// Allow local load activation only on valid rising edge
	}

	if(!conditions)
	{
		ELoad_ready = 0;								// Immediately disable load if safety condition fails

		cv_PI.integrator = 0.0f;						// Reset PI regulator integrator state (otherwise I mismatch occur on next turn ON)

		coarse_steps = 0;
	}

	if(masterDataGet.on_off == 0)						// Disable local on_off if MASTER requests OFF state
	{
		ELoad_ready = 0;

		cv_PI.integrator = 0.0f;						// Reset PI regulator integrator state (otherwise I mismatch occur on next turn ON)

		coarse_steps = 0;
	}

	local_on_off = ELoad_ready;
}
// ----------------------------- Local ON/OFF logic ---------------------------------------



// ----------------------------- Current split function -----------------------------------
void Slave_ELoad_iSplit(void)
{
	split_current(i_set);								// Call local current split static function
}
// ----------------------------- Current split function -----------------------------------



// ------------------------------ DAC value processing ------------------------------------
void Slave_ELoad_DACout(void)
{
	static uint16_t sent_coarse = 0xFFFF;				// Store last transmitted Coarse DAC value
	static uint16_t sent_fine   = 0xFFFF;				// Store last transmitted Fine 	 DAC value

	uint16_t dac_coarse =
			(uint16_t)((i_set_coarse - DAC_coarse_offset)
					* DAC_coarse_conversion);			// Convert Coarse current value to DAC units

	uint16_t dac_fine =
			(uint16_t)((i_set_fine - DAC_fine_offset)
					* DAC_fine_conversion);				// Convert Fine	  current value to DAC units

	// ---------------- DAC LIMIT ----------------

	if(dac_coarse > MSB_DAC8552)
	{
		dac_coarse = 0;									// Force invalid Coarse DAC value to zero
	}

	if(dac_fine > MSB_DAC8552)
	{
		dac_fine = 0;									// Force invalid Fine   DAC value to zero
	}

	// ---------------- NO CHANGE ----------------

	if(dac_coarse == sent_coarse &&
			dac_fine == sent_fine)						// Check if Coarse or Fine value has changed
	{
		return;											// Skip SPI transfer if DAC values are unchanged
	}

	// ---------------- SPI BUSY ----------------

	if(hdac8552.busy)									// If DAC8552 SPI Transmit is running
	{
		return;											// Skip update if DAC SPI transfer is already running
	}

	// ---------------- SEND NEW VALUES ----------------

	DAC8552_Update_DMA(&hdac8552,
			dac_fine,
			dac_coarse);								// Start DAC DMA update sequence

	sent_coarse = dac_coarse;							// Store last transmitted Coarse DAC value
	sent_fine   = dac_fine;								// Store last transmitted Fine   DAC value

	split_change_time = HAL_GetTick();					// Store timestamp of last DAC split change
}
// ------------------------------ DAC value processing ------------------------------------



// ------------------ Gat data from these functions to other file -------------------------
// Export all local measured, calculated, determined properties for Master
void Slave_ELoad_DataOutput(ELoad_DataOutput_t *st)
{
	st->u_meas = u_meas;
	st->i_meas = i_meas;

	st->message = message;
	st->error   = error;
	st->action  = action;

	st->temp_hsink1 = int_adc_buffer[0];
	st->temp_hsink2 = int_adc_buffer[1];
	st->temp_hsink3 = int_adc_buffer[2];
}
// ------------------ Gat data from these functions to other file -------------------------



// -------------------------- Error 1 - No Communication ---------------------------------
// If Slave does not receive data packet from Master in 50 ms - communication error
static void Error_NoCommunication(void)
{
	if(error == 0)
	{
		if(communication_started)
		{
			if((HAL_GetTick() - last_packet_time) >= 50)		// Check if Master data was not updated for 50 ms
			{
				error = 1;										// Trigger communication protection error
			}
		}
	}
}
// --------------------------- Error 1 - No Communication ---------------------------------



// -------------------- Error 2 - Set & Measured Current Mismatch -------------------------
// If Slave current setpoint and measured current does not match with 5% tolerance - Current Mismatch error
static void Error_CurrentMismatch(void)
{
	static uint32_t mismatch_timestamp = 0;						// Store timestamp of first detected mismatch

	uint32_t tick = HAL_GetTick();								// get time


	// ---------------- LOW INPUT VOLTAGE ----------------
	// if input voltage is below analog threshold (~0.5 V),
	// mismatch detection must be completely ignored
	if(HAL_GPIO_ReadPin(INFO_low_U_GPIO_Port,
			INFO_low_U_Pin) == 1 || u_meas < 0.65f)				// If ELoad voltage is digitally lower than 0,65 V or Analog indicator low_U is 1
	{
		mismatch_timestamp = 0;									// Reset mismatch timer and skip mismatch detection
		return;
	}

	// ---------------- SPLIT TRANSIENT MASK ----------------
	// ignore mismatch for short time after coarse/fine switching
	if((tick - split_change_time) < 50)							// Check if DAC split was recently changed
	{
		mismatch_timestamp = 0;									// Reset mismatch timer and skip mismatch detection
		return;
	}


	if(error == 0)												// Run mismatch check only if no other error is active
	{
		if(local_on_off == 1)									// Run mismatch check only if load is enabled LOCALLY
		{
			uint8_t mismatch = 0;								// Local mismatch detection flag


			// ---------------- COARSE CHECK ----------------
			if(i_set_coarse > 0.01f)							// Check only if coarse channel should be active
			{
				float coarse_expected = i_set_coarse * 10.0f;	// Calculate expected measured coarse current

				float coarse_limit = coarse_expected * 0.05f;	// Calculate allowed coarse current tolerance

				float coarse_diff = i_100A - coarse_expected;	// Calculate coarse current difference

				if(coarse_diff < 0.0f)
				{
					coarse_diff = -coarse_diff;					// Convert difference to absolute value
				}

				if(coarse_diff > coarse_limit)
				{
					mismatch = 1;								// Set mismatch flag if coarse current error is too large
				}
			}


			// ---------------- FINE CHECK ----------------
			if(i_set_fine > 0.001f)								// Check only if fine channel should be active
			{
				float fine_limit = i_set_fine * 0.05f;			// Calculate allowed fine current tolerance

				float fine_diff = i_100mA - i_set_fine;			// Calculate fine current difference

				if(fine_diff < 0.0f)
				{
					fine_diff = -fine_diff;						// Convert difference to absolute value
				}

				if(fine_diff > fine_limit)
				{
					mismatch = 1;								// Set mismatch flag if fine current error is too large
				}
			}


			// ---------------- DEBOUNCE ----------------
			if(mismatch)
			{
				if(mismatch_timestamp == 0)
				{
					mismatch_timestamp = tick;					// Store timestamp of first mismatch detection
				}

				// This delay is important for DUT with large output capacitances
				if((tick - mismatch_timestamp) >= 250)			// Check if mismatch persists for 250 ms
				{
					error = 2;									// Trigger current mismatch protection error
				}
			}
			else
			{
				mismatch_timestamp = 0;							// Reset mismatch timer if currents are valid again
			}
		}
		else
		{
			mismatch_timestamp = 0;								// Reset mismatch timer if load is disabled
		}
	}
}
// -------------------- Error 2 - Set & Measured Current Mismatch -------------------------



// ---------------------------- Error 3 - ADC Data Freeze ---------------------------------
// If Slave does not receive ADC data in 20 ms - ADC error
static void Error_ADCFreeze(void)
{
	if(error == 0)
	{
		if(adc_started)
		{
			if((HAL_GetTick() - last_adc_update) >= 20)			// Check if ADC data was not updated for 20 ms
			{
				error = 3;										// Trigger ADC freeze error
			}
		}
	}
}
// ---------------------------- Error 3 - ADC Data Freeze ---------------------------------



// ---------------------------- Error 4 - OverTemperature ---------------------------------
// If any of the Slave temperature sensors exceeds 70 °C - Temperature error
static void Error_OverTemperature(void)
{
	static uint8_t overtemp_active = 0;							// Store overtemperature protection state

	uint16_t temp1 = int_adc_buffer[0];							// Read heatsink temperature sensor 1 ADC value
	uint16_t temp2 = int_adc_buffer[1];							// Read heatsink temperature sensor 2 ADC value
	uint16_t temp3 = int_adc_buffer[2];							// Read heatsink temperature sensor 3 ADC value

	// -------------------- OVERHEAT DETECTED --------------------

	if(overtemp_active == 0)									// Check if overtemperature protection is currently inactive
	{
		if(temp1 <= TEMP_70C_ADC ||
				temp2 <= TEMP_70C_ADC ||
				temp3 <= TEMP_70C_ADC)							// Check if any sensor exceeded 70 °C threshold
		{
			overtemp_active = 1;								// Activate overtemperature protection state

			if(error == 0)
			{
				error = 4;										// Trigger overtemperature error
			}
		}
	}

	// -------------------- HYSTERESIS --------------------

	if(overtemp_active == 1)									// Check if overtemperature protection is active
	{
		if(temp1 >= TEMP_65C_ADC &&
				temp2 >= TEMP_65C_ADC &&
				temp3 >= TEMP_65C_ADC)							// Check if all 3 sensors are cooled below 65 °C threshold
		{
			overtemp_active = 0;								// Clear overtemperature protection state

			if(error == 4)
			{
				error = 0;										// Clear overtemperature error
			}
		}
	}
}
// ---------------------------- Error 4 - OverTemperature ---------------------------------



// ---------------------------- Present Error -> Slave OFF ---------------------------------
static void Error_Apply(void)
{
	if(error != 0)												// Check if any protection error is active
	{
		i_set = 0;												// Force total  current setpoint to zero
		i_set_fine = 0;											// Force Fine   current setpoint to zero
		i_set_coarse = 0;										// Force Coarse current setpoint to zero

		HAL_GPIO_WritePin(AN_ON_OFF_GPIO_Port,
				AN_ON_OFF_Pin,
				GPIO_PIN_RESET);								// Physically disable electronic load output
	}
}
// ---------------------------- Present Error -> Slave OFF ---------------------------------



// ------------------------------- Error Check Function ------------------------------------
void Slave_Error_Check(void)
{
	static uint32_t last_error_check = 0;						// Store timestamp of previous protection chec

	if((HAL_GetTick() - last_error_check) >= 1)					// Protection logic runs every 1 ms
	{
		last_error_check = HAL_GetTick();						// get time

		Error_NoCommunication();

		Error_CurrentMismatch();

		Error_ADCFreeze();

		Error_OverTemperature();

		Error_Apply();
	}
}
// ------------------------------- Error Check Function ------------------------------------


