


#include "NX8048P050_011C.h"
#include "Master_ELoad.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>



static UART_HandleTypeDef *nextion_huart;

volatile uint8_t rxNextionBuf[4];										// receive buffer for display of 4B with only [0] usable (NEXTION -> MASTER)
volatile uint8_t nextion_dma_busy = 0;									// indicator of DMA transmitting (MASTER -> NEXTON) at the time

static TypingState_t tState;

// UART DMA queue variables
static NextionDMAItem_t dmaQueue[NEXTION_DMA_QUEUE_SIZE];				// send command array with current capacity of 12 DMA sends
static uint8_t dmaQueueHead = 0;										// first not-sended command
static uint8_t dmaQueueTail = 0;										// last not-sended command



typedef struct
{
	const char *obj;
	uint8_t before;
	uint8_t after;
} ModeParams_t;



// Configuration of decimal point for constant modes
static const ModeParams_t mode_params[] =
{
		{"x6", 3, 2},	// CV:  000,00   V
		{"x7", 3, 2},	// CC:  000,00   A
		{"x8", 4, 2},	// CP: 0000,00   W
		{"x9", 4, 4} 	// CR: 9999,9999 Ω
};



// ---------------------------------- UART DMA Queue process ----------------------------------
static uint8_t NEXTION_QueuePush(uint8_t *buf, uint16_t len)
{
	uint8_t next = (dmaQueueTail + 1) % NEXTION_DMA_QUEUE_SIZE;		// next available position of new data is calculated (future new tail)
	if(next == dmaQueueHead) return 0;								// if queue is full, return 0 and no other DMA transmit requests will be stored in queue until new free space

	memcpy(dmaQueue[dmaQueueTail].buf, buf, len);					// data is copied to dmaQueueTail
	dmaQueue[dmaQueueTail].len = len;								// length of data is copied to dmaQueueTail
	dmaQueueTail = next;											// pointer is moved to next place
	return 1;														// return 1 in case data is successfully added
}

void NEXTION_ProcessQueue(void)
{
	if(nextion_dma_busy) return;									// if DMA is transmitting, return
	if(dmaQueueHead == dmaQueueTail) return;						// if queue head pointer is same as tail -> queue is empty, return

	nextion_dma_busy = 1;											// ready for transmit - DMA uart TX is busy
	HAL_UART_Transmit_DMA(nextion_huart, dmaQueue[dmaQueueHead].buf, dmaQueue[dmaQueueHead].len);	// transmit by dma uart head data of queue
	dmaQueueHead = (dmaQueueHead + 1) % NEXTION_DMA_QUEUE_SIZE;		// next queue command is flagged as head
}
// ---------------------------------- UART DMA Queue process ----------------------------------



// ------------------------------ Float to int32_t NEXTION format ------------------------------
static inline int32_t float_to_int_scaled(float val, uint8_t after)	// function that converts float to int32_t
{
	return (int32_t)roundf(val * powf(10.0f, after));				// return result is in ideal format for NEXTION display using function NEXTION_SendNum_DMA
}
// ------------------------------ Float to int32_t NEXTION format ------------------------------



// --------------------------------------- NEXTION Init ---------------------------------------
void UART_Nextion_Init(UART_HandleTypeDef *huart)
{
	nextion_huart = huart;											// Store UART handle used for NEXTION communication

	uint8_t cmd[] = "rest\xFF\xFF\xFF";								// Build NEXTION reset command with required termination bytes
	HAL_UART_Transmit(nextion_huart, cmd, sizeof(cmd)-1, 100);		// Send hardware reset command to display

	HAL_Delay(1000);												// Wait until NEXTION fully boots after reset

	memset(&tState, 0, sizeof(tState));								// Clear all GUI control and typing states
	tState.analog_enable = 0;										// Force analog enable to default OFF state

	memset(dmaQueue, 0, sizeof(dmaQueue));							// Clear DMA transmit queue buffer
	dmaQueueHead = 0;												// Reset DMA queue head index
	dmaQueueTail = 0;												// Reset DMA queue tail index
	nextion_dma_busy = 0;											// Clear DMA busy flag

	memset((void*)rxNextionBuf, 0, sizeof(rxNextionBuf));			// Clear UART RX buffer before starting DMA reception

	// Set default ELoad Constant Parameters
	tState.saved_value[0] = 500.0f;
	tState.saved_value[1] = 0.0f;
	tState.saved_value[2] = 0.0f;
	tState.saved_value[3] = 9999.9999;

	HAL_UART_AbortReceive(nextion_huart);							// Stop any previous UART RX operation
	HAL_Delay(50);													// Short stabilization delay before DMA restart

	HAL_UART_Receive_DMA(nextion_huart, (uint8_t*)rxNextionBuf, 4);	// Start continuous UART DMA reception from NEXTION display
}
// --------------------------------------- NEXTION Init ---------------------------------------



// ------------------------------------- NEXTION commands -------------------------------------
// Virtual click button on the Nextion display
static void NEXTION_Click(const char *input)
{
	uint8_t txNextionBuf[32];                                		// local transmit buffer
	int len = sprintf((char*)txNextionBuf, "click %s", input);		// build "click %s" command

	// Add 3 stop bytes required by Nextion protocol
	txNextionBuf[len++] = 0xFF;
	txNextionBuf[len++] = 0xFF;
	txNextionBuf[len++] = 0xFF;

	if(!NEXTION_QueuePush(txNextionBuf, len)) return;				// Push command into DMA queue; if queue full, skip
	NEXTION_ProcessQueue();											// Process DMA queue (send if DMA not busy)
}

// Send integer value to a numeric component on Nextion display
void NEXTION_SendNum_DMA(char *obj, int32_t num)
{
	uint8_t txNextionBuf[32];
	int len = sprintf((char *)txNextionBuf, "%s.val=%ld", obj, num); // build numeric command

	txNextionBuf[len++] = 0xFF;
	txNextionBuf[len++] = 0xFF;
	txNextionBuf[len++] = 0xFF;

	if(!NEXTION_QueuePush(txNextionBuf, len)) return;
	NEXTION_ProcessQueue();
}

// Send integer value to any property of a component on Nextion display
void NEXTION_SendCmd_DMA(const char *component, const char *property, int32_t value)
{
	uint8_t txNextionBuf[32];
	int len = sprintf((char *)txNextionBuf, "%s.%s=%ld", component, property, value); // build command

	txNextionBuf[len++] = 0xFF;
	txNextionBuf[len++] = 0xFF;
	txNextionBuf[len++] = 0xFF;

	if(!NEXTION_QueuePush(txNextionBuf, len)) return;
	NEXTION_ProcessQueue();
}

// Send string to any property of a component on Nextion via DMA
void NEXTION_SendString_DMA(const char *component, const char *property, const char *data)
{
	uint8_t txNextionBuf[32];
	int len = sprintf((char *)txNextionBuf, "%s.%s=\"%s\"", component, property, data); // build string command

	txNextionBuf[len++] = 0xFF;
	txNextionBuf[len++] = 0xFF;
	txNextionBuf[len++] = 0xFF;

	if(!NEXTION_QueuePush(txNextionBuf, len)) return;
	NEXTION_ProcessQueue();
}
// ------------------------------------- NEXTION commands -------------------------------------



// ------------------------------------- NEXTION MSG/ERR --------------------------------------
// Flags and timers for temporary messages
static uint8_t msg_active = 0;           							// 1 = a message is currently displayed, 0 = inactive
static uint32_t msg_timeout_ms = 0;      							// duration to display message in milliseconds
static uint32_t msg_timeout_timestamp = 0; 							// timestamp when message was sent

// Flags and timers for temporary errors
static uint8_t err_active = 0;           							// 1 = an error is currently displayed, 0 = inactive
static uint32_t err_timeout_ms = 0;      							// duration to display error in milliseconds
static uint32_t err_timeout_timestamp = 0; 							// timestamp when error was sent

// Send a temporary message to Nextion display
void NEXTION_SendMSG(const char *message, uint32_t time_ms)
{
	char buf[11] = {0};                    							// buffer for message (max 10 chars + null terminator)
	strncpy(buf, message, 10);             							// copy at most 10 chars to buffer (Nextion t.txt limit)

	NEXTION_SendString_DMA("t24", "txt", buf); 						// send message to text component "t24.txt"

	msg_active = 1;                        							// set message as active
	msg_timeout_ms = time_ms;               						// store display duration
	msg_timeout_timestamp = HAL_GetTick();  						// store current timestamp
}

// Send a temporary error to Nextion display
void NEXTION_SendERR(const char *error, uint32_t time_ms)
{
	char buf[11] = {0};                     						// buffer for error (max 10 chars + null terminator)
	strncpy(buf, error, 10);                						// copy at most 10 chars to buffer

	NEXTION_SendString_DMA("t25", "txt", buf); 						// send message to text component "t25.txt"

	err_active = 1;                          						// set error as active
	err_timeout_ms = time_ms;                						// store display duration
	err_timeout_timestamp = HAL_GetTick();  		 				// store current timestamp
}

// Process message and error timeouts, clearing them from display if set time elapsed
void NEXTION_ProcessMessages(void)
{
	uint32_t now = HAL_GetTick();            						// current timestamp

	// Clear message if timeout expired
	if(msg_active && (now - msg_timeout_timestamp >= msg_timeout_ms))
	{
		NEXTION_SendString_DMA("t24", "txt", " "); 					// clear text component (just 1 spcae character)
		msg_active = 0;                             				// reset active flag
	}

	// Clear error if timeout expired
	if(err_active && (now - err_timeout_timestamp >= err_timeout_ms))
	{
		NEXTION_SendString_DMA("t25", "txt", " ");
		err_active = 0;
	}
}
// ------------------------------------- NEXTION MSG/ERR --------------------------------------



// ------------------------------------- NEXTION ACTIONS --------------------------------------
// Perform the "STOP" action on Nextion display, update states and change button colors on NEXTION display back to defaults
void NEXTION_Action_stopOFF(void)
{

	tState.on_off = 0;												// turn off "on/off" state
	tState.stop   = 0;												// turn off "stop" state
	tState.analog_enable = 0;										// turn off "enable" state

	NEXTION_SendCmd_DMA("bt0", "val", 0);							// turn dual-state button OFF
	NEXTION_SendCmd_DMA("bt1", "val", 0);							// turn dual-state button OFF
	NEXTION_SendCmd_DMA("bt2", "val", 0);							// turn dual-state button OFF

	NEXTION_SendCmd_DMA("p6","pic",7);								// set color of SET backgroud back to default color
}

// Perform the emergency turn OFF if device overheats
void NEXTION_Action_stopOVERHEAT(void)
{
	if(tState.on_off == 1)
	{
		tState.on_off = 0;
		NEXTION_Click("bt0,1");
	}
	if(tState.stop == 1)
	{
		tState.stop = 0;
		NEXTION_Click("bt2,1");
	}
	NEXTION_SendCmd_DMA("p6","pic",7);
}
// ------------------------------------- NEXTION ACTIONS --------------------------------------



// --------------------------------- NEXTION MEASUREMENT SEND ----------------------------------
void NEXTION_Transmit(const MasterToNextion_t *m2n)
{
	// ------------------------------------------------------------------------
	// CACHE - Used to prevent constant data transmission without changing the value
	// ------------------------------------------------------------------------

	static int32_t last_u  = INT32_MIN;
	static int32_t last_i  = INT32_MIN;
	static int32_t last_p  = INT32_MIN;
	static int32_t last_r  = INT32_MIN;

	static int32_t last_temp[5] =
	{
			INT32_MIN, INT32_MIN, INT32_MIN, INT32_MIN, INT32_MIN
	};

	static int32_t last_slave_power[5] =
	{
			INT32_MIN, INT32_MIN, INT32_MIN, INT32_MIN, INT32_MIN
	};

	static int32_t last_c = INT32_MIN;
	static int32_t last_e = INT32_MIN;

	static uint8_t last_c_vvs0 = 255;
	static uint8_t last_c_vvs1 = 255;

	static uint8_t last_e_vvs0 = 255;
	static uint8_t last_e_vvs1 = 255;

	static uint8_t last_r_open = 255;

	static int32_t last_flowrate = INT32_MIN;
	static int32_t last_temp_water_in  = INT32_MIN;
	static int32_t last_temp_water_out = INT32_MIN;
	static int32_t last_pump_pwm = INT32_MIN;

	static uint8_t last_u_usage = 255;
	static uint8_t last_i_usage = 255;
	static uint8_t last_p_usage = 255;
	static uint8_t last_r_usage = 255;

	static uint16_t last_u_limit = UINT16_MAX;
	static uint16_t last_i_limit = UINT16_MAX;
	static uint16_t last_p_limit = UINT16_MAX;

	static int32_t last_r_limit = INT32_MIN;
	static uint8_t last_r_limit_open = 255;

	static uint8_t last_slave_state[5] =
	{
			255,255,255,255,255
	};

	// ------------------------------------------------------------------------
	// VOLTAGE
	// ------------------------------------------------------------------------

	int32_t u = float_to_int_scaled(m2n->u, 2);

	if(u != last_u)
	{
		last_u = u;
		NEXTION_SendNum_DMA("x0", u);
	}

	// ------------------------------------------------------------------------
	// CURRENT
	// ------------------------------------------------------------------------

	int32_t i = float_to_int_scaled(m2n->i, 2);

	if(i != last_i)
	{
		last_i = i;
		NEXTION_SendNum_DMA("x1", i);
	}

	// ------------------------------------------------------------------------
	// POWER
	// ------------------------------------------------------------------------

	int32_t p = float_to_int_scaled(m2n->p, 2);

	if(p != last_p)
	{
		last_p = p;
		NEXTION_SendNum_DMA("x2", p);
	}

	// ------------------------------------------------------------------------
	// RESISTANCE
	// ------------------------------------------------------------------------

	uint8_t r_open = (m2n->r == R_OPEN_CIRCUIT);

	if(r_open != last_r_open)
	{
		last_r_open = r_open;

		if(r_open)
		{
			NEXTION_SendCmd_DMA("t36", "aph", 127);

			NEXTION_SendCmd_DMA("x3",  "aph", 0);
			NEXTION_SendCmd_DMA("t15", "aph", 0);
		}
		else
		{
			NEXTION_SendCmd_DMA("t36", "aph", 0);

			NEXTION_SendCmd_DMA("x3",  "aph", 127);
			NEXTION_SendCmd_DMA("t15", "aph", 127);
		}
	}

	if(!r_open)
	{
		int32_t r = float_to_int_scaled(m2n->r, 4);

		if(r != last_r)
		{
			last_r = r;
			NEXTION_SendNum_DMA("x3", r);
		}
	}

	// ------------------------------------------------------------------------
	// TEMPERATURES
	// ------------------------------------------------------------------------

	for(uint8_t j = 0; j < 5; j++)
	{
		int32_t t = float_to_int_scaled(m2n->max_temp_hsink[j], 1);

		if(t != last_temp[j])
		{
			last_temp[j] = t;

			char obj[4];
			sprintf(obj, "x%d", 11 + j);

			NEXTION_SendNum_DMA(obj, t);
		}
	}

	// ------------------------------------------------------------------------
	// CAPACITY
	// ------------------------------------------------------------------------

	uint8_t c_vvs0;
	uint8_t c_vvs1;
	int32_t c_scaled;

	if(m2n->c < 10.0f)
	{
		c_vvs0 = 1;
		c_vvs1 = 4;
		c_scaled = float_to_int_scaled(m2n->c, 4);
	}
	else if(m2n->c < 100.0f)
	{
		c_vvs0 = 2;
		c_vvs1 = 3;
		c_scaled = float_to_int_scaled(m2n->c, 3);
	}
	else if(m2n->c < 1000.0f)
	{
		c_vvs0 = 3;
		c_vvs1 = 2;
		c_scaled = float_to_int_scaled(m2n->c, 2);
	}
	else
	{
		c_vvs0 = 4;
		c_vvs1 = 1;
		c_scaled = float_to_int_scaled(m2n->c, 1);
	}

	if(c_vvs0 != last_c_vvs0)
	{
		last_c_vvs0 = c_vvs0;
		NEXTION_SendCmd_DMA("x4", "vvs0", c_vvs0);
	}

	if(c_vvs1 != last_c_vvs1)
	{
		last_c_vvs1 = c_vvs1;
		NEXTION_SendCmd_DMA("x4", "vvs1", c_vvs1);
	}

	if(c_scaled != last_c)
	{
		last_c = c_scaled;
		NEXTION_SendNum_DMA("x4", c_scaled);
	}

	// ------------------------------------------------------------------------
	// ENERGY
	// ------------------------------------------------------------------------

	uint8_t e_vvs0;
	uint8_t e_vvs1;
	int32_t e_scaled;

	if(m2n->e < 10.0f)
	{
		e_vvs0 = 1;
		e_vvs1 = 4;
		e_scaled = float_to_int_scaled(m2n->e, 4);
	}
	else if(m2n->e < 100.0f)
	{
		e_vvs0 = 2;
		e_vvs1 = 3;
		e_scaled = float_to_int_scaled(m2n->e, 3);
	}
	else if(m2n->e < 1000.0f)
	{
		e_vvs0 = 3;
		e_vvs1 = 2;
		e_scaled = float_to_int_scaled(m2n->e, 2);
	}
	else
	{
		e_vvs0 = 4;
		e_vvs1 = 1;
		e_scaled = float_to_int_scaled(m2n->e, 1);
	}

	if(e_vvs0 != last_e_vvs0)
	{
		last_e_vvs0 = e_vvs0;
		NEXTION_SendCmd_DMA("x5", "vvs0", e_vvs0);
	}

	if(e_vvs1 != last_e_vvs1)
	{
		last_e_vvs1 = e_vvs1;
		NEXTION_SendCmd_DMA("x5", "vvs1", e_vvs1);
	}

	if(e_scaled != last_e)
	{
		last_e = e_scaled;
		NEXTION_SendNum_DMA("x5", e_scaled);
	}

	// ------------------------------------------------------------------------
	// GLOBAL LIMITS
	// ------------------------------------------------------------------------

	if(m2n->u_global_limit != last_u_limit)
	{
		last_u_limit = m2n->u_global_limit;

		NEXTION_SendNum_DMA("n0", last_u_limit);
	}

	if(m2n->i_global_limit != last_i_limit)
	{
		last_i_limit = m2n->i_global_limit;

		NEXTION_SendNum_DMA("n1", last_i_limit);
	}

	if(m2n->p_global_limit != last_p_limit)
	{
		last_p_limit = m2n->p_global_limit;

		NEXTION_SendNum_DMA("n2", last_p_limit);
	}

	// ------------------------------------------------------------------------
	// R LIMIT
	// ------------------------------------------------------------------------

	uint8_t r_limit_open = (m2n->r_global_limit == R_OPEN_CIRCUIT);

	if(r_limit_open != last_r_limit_open)
	{
		last_r_limit_open = r_limit_open;

		if(r_limit_open)
		{
			NEXTION_SendCmd_DMA("t37", "aph", 127);
			NEXTION_SendCmd_DMA("x24", "aph", 0);
		}
		else
		{
			NEXTION_SendCmd_DMA("t37", "aph", 0);
			NEXTION_SendCmd_DMA("x24", "aph", 127);
		}
	}

	if(!r_limit_open)
	{
		int32_t r_limit = float_to_int_scaled(m2n->r_global_limit, 4);

		if(r_limit != last_r_limit)
		{
			last_r_limit = r_limit;

			NEXTION_SendNum_DMA("x24", r_limit);
		}
	}

	// ------------------------------------------------------------------------
	// SLAVE POWERS
	// ------------------------------------------------------------------------

	for(uint8_t j = 0; j < 5; j++)
	{
		int32_t pw = float_to_int_scaled(m2n->slave_power[j], 2);

		if(pw != last_slave_power[j])
		{
			last_slave_power[j] = pw;

			char obj[4];
			sprintf(obj, "x%d", 16 + j);

			NEXTION_SendNum_DMA(obj, pw);
		}
	}

	// ------------------------------------------------------------------------
	// SLAVE STATES
	// ------------------------------------------------------------------------

	for(uint8_t j = 0; j < 5; j++)
	{
		if(m2n->slave_state[j] != last_slave_state[j])
		{
			last_slave_state[j] = m2n->slave_state[j];

			uint8_t aph = 127;
			uint8_t pic = 57;
			const char *txt = "";

			// ------------------------------------------------
			// TRANSPARENCY
			// ------------------------------------------------

			// state 0 = module not inserted -> invisible
			if(m2n->slave_state[j] == 0)
				aph = 0;

			// ------------------------------------------------
			// COLOR / PIC + TEXT
			// ------------------------------------------------

			switch(m2n->slave_state[j])
			{
			case 0:													// Not inserted
				txt = "";
				break;

			case 1:													// HW Lock
				pic = 57;											// red
				txt = "HW LOCK";
				break;

			case 2:													// No COM
				pic = 57;											// red
				txt = "NO COM";
				break;

			case 3:													// Current mismatch
				pic = 57;											// red
				txt = "I MISMATCH";
				break;

			case 4:													// ADC freeze
				pic = 57;											// red
				txt = "ADC FREEZE";
				break;

			case 5:													// Overtemperature
				pic = 56;											// orange
				txt = "OVER TEMP";
				break;

			case 6:													// Ready
				pic = 54;											// blue
				txt = "READY";
				break;

			case 7:													// Enabled
				pic = 55;											// green
				txt = "ENABLED";
				break;

			default:
				pic = 57;
				txt = "UNKNOWN";
				break;
			}

			// ================================================================
			// APH UPDATE
			// ================================================================

			char obj[8];

			// p13 - p17
			sprintf(obj, "p%d", 13 + j);
			NEXTION_SendCmd_DMA(obj, "aph", aph);

			// p8 - p12
			sprintf(obj, "p%d", 8 + j);
			NEXTION_SendCmd_DMA(obj, "aph", aph);

			// x16 - x20
			sprintf(obj, "x%d", 16 + j);
			NEXTION_SendCmd_DMA(obj, "aph", aph);

			// x11 - x15
			sprintf(obj, "x%d", 11 + j);
			NEXTION_SendCmd_DMA(obj, "aph", aph);

			// t26 - t30
			sprintf(obj, "t%d", 26 + j);
			NEXTION_SendCmd_DMA(obj, "aph", aph);

			// t31 - t35
			sprintf(obj, "t%d", 31 + j);
			NEXTION_SendCmd_DMA(obj, "aph", aph);

			// ================================================================
			// COLOR PIC UPDATE (p8 - p12)
			// ================================================================

			sprintf(obj, "p%d", 8 + j);
			NEXTION_SendCmd_DMA(obj, "pic", pic);

			// ================================================================
			// STATUS TEXT (t39 - t43)
			// ================================================================

			sprintf(obj, "t%d", 39 + j);
			NEXTION_SendString_DMA(obj, "txt", txt);
		}
	}

	// ------------------------------------------------------------------------
	// FLOWRATE
	// ------------------------------------------------------------------------

	int32_t flow = float_to_int_scaled(m2n->flowrate, 2);

	if(flow != last_flowrate)
	{
		last_flowrate = flow;

		NEXTION_SendNum_DMA("x25", flow);
	}

	// ------------------------------------------------------------------------
	// WATER TEMPERATURES
	// ------------------------------------------------------------------------

	int32_t temp_in =
			float_to_int_scaled(m2n->temp_water_in, 1);

	if(temp_in != last_temp_water_in)
	{
		last_temp_water_in = temp_in;

		NEXTION_SendNum_DMA("x21", temp_in);
	}

	int32_t temp_out =
			float_to_int_scaled(m2n->temp_water_out, 1);

	if(temp_out != last_temp_water_out)
	{
		last_temp_water_out = temp_out;

		NEXTION_SendNum_DMA("x22", temp_out);
	}

	// ------------------------------------------------------------------------
	// PUMP PWM
	// ------------------------------------------------------------------------

	int32_t pump_pwm = (int32_t)m2n->pumpPWM;

	if(pump_pwm != last_pump_pwm)
	{
		last_pump_pwm = pump_pwm;

		NEXTION_SendNum_DMA("n3", pump_pwm);
	}

	// ------------------------------------------------------------------------
	// USAGE BARS
	// ------------------------------------------------------------------------

	if(m2n->u_usage != last_u_usage)
	{
		last_u_usage = m2n->u_usage;

		NEXTION_SendCmd_DMA("j0", "val", m2n->u_usage);
	}

	if(m2n->i_usage != last_i_usage)
	{
		last_i_usage = m2n->i_usage;
		NEXTION_SendCmd_DMA("j1", "val", m2n->i_usage);
	}

	if(m2n->p_usage != last_p_usage)
	{
		last_p_usage = m2n->p_usage;
		NEXTION_SendCmd_DMA("j2", "val", m2n->p_usage);
	}

	if(m2n->r_usage != last_r_usage)
	{
		last_r_usage = m2n->r_usage;
		NEXTION_SendCmd_DMA("j3", "val", m2n->r_usage);
	}
}
// --------------------------------- NEXTION MEASUREMENT SEND ----------------------------------




// --------------------------------- NEXTION typing functions ----------------------------------
// Handle Cumulative Energy/Capacity reset based on Nextion key input
static void CE_reset(uint8_t key)
{
	// If key 25 or 26 is pressed, toggle the pending reset choice
	if(key == 25 || key == 26)
	{
		uint8_t CE_reset_choise = (key == 25) ? 1 : 2;  			// 1 = capacity, 2 = energy
		tState.CE_reset_pending = (tState.CE_reset_pending == CE_reset_choise) ? 0 : CE_reset_choise;
		return;
	}

	// If Enter is pressed and a reset is pending, confirm the reset
	if(key == 11 && tState.CE_reset_pending)
	{
		if(tState.CE_reset_pending == 1)
			Reset_Capacity();										// reset cumulative capacity
		else
			Reset_Energy();											// reset cumulative energy

		tState.CE_reset_pending = 0;								// clear pending flag
		return;
	}

	// If Backspace is pressed and a reset is pending, cancel the pending reset
	if(key == 16 && tState.CE_reset_pending)
	{
		tState.CE_reset_pending = 0;								// clear pending flag
		return;
	}
}

// Function to toggle or activate STOP editing mode
static void STOP_Reset(uint8_t activate)
{
	// If STOP mode is already active → toggle off
	if(tState.stop_active)
	{
		tState.stop_active = 0;      								// deactivate STOP
		tState.stop_pos = 0;         								// reset input position
		tState.stop_dot = 0;         								// reset decimal flag
		tState.stop_buf[0] = '\0';   								// clear input buffer

		NEXTION_SendNum_DMA("x10", 0);								// reset displayed value to 0
		return;
	}

	if(activate)
	{
		// If a constant mode (CV/CC/CP/CR) editing is active, ignore STOP pressed
		if(tState.active) return;

		// if not, start STOP editing
		tState.stop_active = 1;
		tState.stop_pos = 0;
		tState.stop_dot = 0;
		tState.stop_buf[0] = '\0';

		tState.stop_value = tState.saved_stop;						// Initial value for editing = saved STOP value

		// Send current value to display immediately
		int32_t scaled = float_to_int_scaled(tState.stop_value, 2);
		NEXTION_SendNum_DMA("x10", scaled);							// send actual value to Nextion display x10 xfloat
	}
}

// Function to process key input while in STOP mode
// Process a single key press while STOP editing mode is active
static void STOP_Process(uint8_t key)
{
	if(!tState.stop_active) return;									// If STOP mode is not active, key presses are ignored

	// Allowed numeric format for STOP mode is XXX.XX  (3 digits before dot, 2 digits after dot)
	const uint8_t before = 3;     									// 3 digits before dot
	const uint8_t after  = 2;     									// 2 digits after dot

	uint8_t digits_before = 0, digits_after = 0, dot_pos = 255;

	// Detect dot position
	for(uint8_t i = 0; i < tState.stop_pos; i++)
	{
		// If dot found, store its index and stop scanning
		if(tState.stop_buf[i] == '.')
		{
			dot_pos = i;
			break;
		}
	}

	if(dot_pos == 255)
	{
		digits_before = tState.stop_pos;							// No dot = whole buffer are integer digits
	}
	else
	{
		digits_before = dot_pos;									// Dot exists → split buffer into: before dot / after dot
		digits_after  = tState.stop_pos - dot_pos - 1;
	}

	// switch for keys (button pressed on Nextion display)
	switch(key)														// Number buttons are pressed on Nextion display
	{
	// -------------------------
	// NUMERIC KEYS 0–9
	// -------------------------
	case 0 ... 9:

	// Adding digit BEFORE decimal point
	if(!tState.stop_dot && digits_before < before)
	{
		tState.stop_buf[tState.stop_pos++] = '0' + key;
		tState.stop_buf[tState.stop_pos] = '\0';
	}
	// Adding digit AFTER decimal point
	else if(tState.stop_dot && digits_after < after)
	{
		tState.stop_buf[tState.stop_pos++] = '0' + key;
		tState.stop_buf[tState.stop_pos] = '\0';
	}
	break;

	// -------------------------
	// DECIMAL POINT "."
	// -------------------------
	case 10:   														// Dot button is pressed on Nextion display

		// Dot can be inserted only if:
		// - not already present
		// - there is space in the buffer (leave room for at least 1 digit)
		if(!tState.stop_dot && tState.stop_pos < sizeof(tState.stop_buf) - 2)
		{
			tState.stop_buf[tState.stop_pos++] = '.';
			tState.stop_buf[tState.stop_pos] = '\0';
			tState.stop_dot = 1;
		}
		break;

		// -------------------------
		// BACKSPACE
		// -------------------------
	case 16:														// Backspace button is pressed on Nextion display
		if(tState.stop_pos > 0)
		{
			tState.stop_pos--;										// Move write cursor backward

			// Check if removed char was dot
			char removed = tState.stop_buf[tState.stop_pos];
			tState.stop_buf[tState.stop_pos] = '\0';

			// If dot was removed → we're back to integer-only mode
			if(removed == '.') tState.stop_dot = 0;
		}
		break;

		// -------------------------
		// ENTER KEY — finalize input
		// -------------------------
	case 11:

		tState.stop_value = (tState.stop_pos > 0)					// Convert text → float (empty = zero)
		? strtof(tState.stop_buf, NULL)
				: 0.0f;

		tState.saved_stop = tState.stop_value;						// Save as persistent value for next activation

		tState.stop_active = 0;										// Leave STOP editing mode
		return;

		// -------------------------
		// IGNORE ANY OTHER KEYS
		// -------------------------
	default:
		return;
	}

	// Convert text buffer → float (live update)
	tState.stop_value = (tState.stop_pos > 0) ? strtof(tState.stop_buf, NULL) : 0.0f;

	int32_t scaled = float_to_int_scaled(tState.stop_value, 2);		// Scale for Nextion display (float → int)

	NEXTION_SendNum_DMA("x10", scaled);								// Show updated number while user is typing
}


// Reset or toggle the typing/editing state for a selected mode (CV/CC/CP/CR)
static void MODE_Reset(uint8_t mode)
{

	tState.CE_reset_pending = 0;									// Cancel any pending C/E reset action when switching modes or starting typing

	// If editing was active and we're switching to another mode,
	// restore previously saved value for the old mode back to display
	// so all constant modes (CV/CC/CP/CR) could have 1 stored set value
	if(tState.active && tState.mode >= 1 && tState.mode <= 4 && tState.mode != mode)
	{
		const ModeParams_t *old = &mode_params[tState.mode - 1];

		// Convert saved float into scaled integer for Nextion
		int32_t scaled = float_to_int_scaled(tState.saved_value[tState.mode-1], old->after);

		NEXTION_SendNum_DMA((char *)old->obj, scaled);				// Send that value back to the correct display component
	}

	if(tState.mode == mode)											// If same button is pressed again → toggle editing ON/OFF
	{
		tState.active ^= 1;            								// toggle active flag (0→1, 1→0). Pressing same button will result in cycling between ON constant mode and ON edit mode

		if(tState.active)
		{
			// Starting a new editing session:
			tState.pos = 0;            								// clear text buffer position
			tState.dot_present = 0;									// no decimal point yet
			tState.input_buf[0] = '\0';

			tState.value = tState.saved_value[mode-1];				// Start editing with previously saved value for this mode
		}
		return;
	}

	// Switching to another mode; editing is not active yet
	tState.mode = mode;
	tState.active = 0;            									// editing disabled
	tState.pos = 0;
	tState.dot_present = 0;
	tState.input_buf[0] = '\0';

	tState.value = tState.saved_value[mode-1];						// Load saved value for this mode
}

// Process a key pressed while typing a numeric value for CV/CC/CP/CR
static void MODE_Process(uint8_t key)
{
	// If editing is not active or mode is invalid → ignore all input
	if(!tState.active || tState.mode < 1 || tState.mode > 4)
		return;

	const ModeParams_t *p = &mode_params[tState.mode - 1];			// Get parameter limits (digits before/after decimal) for current mode

	uint8_t digits_before = 0, digits_after = 0, dot_pos = 255;		// Count digits before/after decimal point

	for(uint8_t i=0;i<tState.pos;i++)
	{
		if(tState.input_buf[i]=='.')
		{
			dot_pos=i;
			break;
		}
	}

	if(dot_pos==255)
	{
		digits_before = tState.pos;            						// no dot yet → all characters are before decimal
	}
	else
	{
		digits_before = dot_pos;               						// chars before dot
		digits_after  = tState.pos - dot_pos - 1;					// chars after dot
	}

	switch(key)
	{

	// ----------------------
	//  NUMERIC KEYS 0–9
	// ----------------------
	case 0 ... 9:													// Number buttons are pressed on Nextion display
	// If no decimal point typed yet → append digit before decimal
	if(!tState.dot_present && digits_before < p->before)
	{
		tState.input_buf[tState.pos++] = '0'+key;
		tState.input_buf[tState.pos]='\0';
	}
	// If decimal is present → append digit after decimal
	else if(tState.dot_present && digits_after < p->after)
	{
		tState.input_buf[tState.pos++] = '0'+key;
		tState.input_buf[tState.pos]='\0';
	}
	break;

	// ----------------------
	//  DECIMAL POINT '.'
	// ----------------------
	case 10:														// Dot button is pressed on Nextion display
		// Add decimal point only if none exists and there is space in buffer
		if(!tState.dot_present && tState.pos < sizeof(tState.input_buf)-2)
		{
			tState.input_buf[tState.pos++]='.';
			tState.input_buf[tState.pos]='\0';
			tState.dot_present=1;
		}
		break;

		// ----------------------
		//  BACKSPACE
		// ----------------------
	case 16:														// Backspace button is pressed on Nextion display
		if(tState.pos > 0)
		{
			tState.pos--;                             				// remove last character
			char removed_char = tState.input_buf[tState.pos];
			tState.input_buf[tState.pos] = '\0';

			// If decimal point removed → mark it missing
			if(removed_char == '.')
			{
				tState.dot_present = 0;
			}

			// If character before removed one is '.' → delete it also
			else if(tState.pos > 0 && tState.input_buf[tState.pos-1] == '.')
			{
				tState.pos--;
				tState.input_buf[tState.pos] = '\0';
				tState.dot_present = 0;
			}
		}

		// Recalculate value and update display
		if(tState.pos > 0)
		{
			tState.value = strtof(tState.input_buf, NULL);
		}
		else
		{
			tState.value = 0.0f;
		}

		int32_t scaled = float_to_int_scaled(tState.value, p->after);
		NEXTION_SendNum_DMA((char *)p->obj, scaled);
		break;

	case 11:    // Enter key pressed on Nextion
	{
		float new_val = tState.value;
		uint8_t reject = 0;

		switch(tState.mode)
		{
		case 1:
			if(new_val > m2n.u_global_limit) reject = 1;
			break;

		case 2:
			if(new_val > m2n.i_global_limit) reject = 1;
			break;

		case 3:
			if(new_val > m2n.p_global_limit) reject = 1;
			break;

		case 4:
			if(new_val < m2n.r_global_limit) reject = 1;							// if user input on CR mode is lower than 0,25 Ω
			break;
		}

		// if user input is invalid -> restore input to previous value
		if(reject)
		{
			const ModeParams_t *p = &mode_params[tState.mode - 1];

			tState.value = tState.saved_value[tState.mode - 1];

			NEXTION_SendNum_DMA(
					(char*)p->obj,
					float_to_int_scaled(tState.value, p->after)
			);

			char err_buf[11];

			switch(tState.mode)
			{
			case 1:
				sprintf(err_buf, "MAX %uV", m2n.u_global_limit);
				break;

			case 2:
				sprintf(err_buf, "MAX %uA", m2n.i_global_limit);
				break;

			case 3:
				sprintf(err_buf, "MAX %uW", m2n.p_global_limit);
				break;

			case 4:
			{
				uint32_t r_mohm =
						(uint32_t)(m2n.r_global_limit * 1000.0f);

				sprintf(err_buf, "MIN %lumR", r_mohm);
				break;
			}

			default:
				strcpy(err_buf, "INPUT ERR");
				break;
			}

			NEXTION_SendERR(err_buf, 4000);

			tState.active = 0;
			return;
		}

		tState.active = 0;
		tState.saved_value[tState.mode-1] = new_val;
		return;
	}

	default:
		return; 													// ignore other keys pressed on Nextion display
	}

	// Update displayed numeric value while typing
	if(tState.pos>0)
	{
		tState.value = strtof(tState.input_buf,NULL);
		int32_t scaled = float_to_int_scaled(tState.value,p->after);
		NEXTION_SendNum_DMA((char *)p->obj, scaled);
	}
}

// --------------------------------- NEXTION typing functions ----------------------------------



// ------------------------------- NEXTION button-click receive --------------------------------
void NEXTION_Receive_DMA(void)
{
	uint8_t key = rxNextionBuf[0];                     				// read first byte from 4B Nextion message

	if(key == 69)
	{
		tState.pump_enable = 1;										// Pump Enable
		return;
	}

	if(key == 70)
	{
		tState.pump_enable = 0;										// Pump Disable
		return;
	}

	if(key == 67)
	{
		tState.analog_enable = 1;									// Analog EN ON
		return;
	}

	if(key == 68)
	{
		tState.analog_enable = 0;									// Analog EN OFF
		return;
	}

	// ------------------------------------------------------------
	// 1) STOP mode
	// ------------------------------------------------------------
	if (tState.stop_active)
	{
		// If key is a valid STOP-editing key (0–16 except 12–15)
		// → process it inside STOP editor
		if (key <= 16 && key != 12 && key != 13 && key != 14 && key != 15)
		{
			STOP_Process(key);
			return;
		}

		// If user presses a mode button (12-15) while in STOP mode:
		// → cancel STOP editing and reset displayed STOP field
		if (key >= 12 && key <= 15)
		{
			STOP_Reset(0);                              			// Cancel STP edit
			MODE_Reset(key - 11);                       			// Change mode to CV / CC / CP / CR
			return;
		}

		// If STOP button is pressed again during STOP mode → toggle it OFF
		if (key == 27)
		{
			STOP_Reset(0);
			return;
		}

		return;														// CE_reset cant be called in STOP edit mode
	}

	// ------------------------------------------------------------
	// 2) STOP button pressed (key = 27) but STOP is NOT active
	// ------------------------------------------------------------
	if (key == 27)
	{
		// If typing/editing is active → STOP is ignored
		if (tState.active)
			return;

		STOP_Reset(1);                                 				// activate STOP editor
		return;
	}

	// ------------------------------------------------------------
	// HIGH PRIORITY: OFF must always work
	// ------------------------------------------------------------
	if (key == 31)   // OFF
	{
		tState.on_off = 0;

		if (tState.active)											// if on/off is pressed to turn load OFF while typing is active,
		{
			const ModeParams_t *p = &mode_params[tState.mode - 1];
			float old = tState.saved_value[tState.mode - 1];

			int32_t scaled = float_to_int_scaled(old, p->after);
			NEXTION_SendNum_DMA((char *)p->obj, scaled);

			tState.value = old;
			tState.active = 0;
		}

		return;
	}

	// ------------------------------------------------------------
	// 3) If typing/editing is active → keys are interpreted as input
	// ------------------------------------------------------------
	if (tState.active)
	{
		// Allowed typing keys are 0–16 except mode keys 12–15
		if ((key <= 16 && key != 12 && key != 13 && key != 14 && key != 15)) {
			MODE_Process(key);                       				// feed key into number editor
			return;
		}

		// Mode switch during active typing:
		// → keeps typed value, but does NOT start new typing
		if (key >= 12 && key <= 15) {
			MODE_Reset(key - 11);
			return;
		}

		return;                                        				// ignore other keys
	}

	// ------------------------------------------------------------
	// 4) No STOP and no Typing active → handle normal mode/buttons
	// ------------------------------------------------------------
	switch (key)
	{
	// Constant mode keys (CV / CC / CP / CR)
	case 12: MODE_Reset(1); break;              					// CV mode selected
	case 13: MODE_Reset(2); break;              					// CC mode selected
	case 14: MODE_Reset(3); break;               					// CP mode selected
	case 15: MODE_Reset(4); break;               					// CR mode selected

	// ON / OFF keys
	case 30: tState.on_off = 1; break;            					// turn electronic load ON
	case 31: tState.on_off = 0; break;             					// turn electronic load OFF

	// STOP enable/disable keys
	case 40: tState.stop = 1; break;               					// STOP enabled
	case 41: tState.stop = 0; break;               					// STOP disabled

	// CE reset related keys (25,26 = choose to reset C or E; 11 = enter; 16 = backspace)
	case 25:
	case 26:
	case 11:
	case 16:
		CE_reset(key);                             					// process C/E reset logic
		break;

	default:
		break;                                     					// other (error) key is pressed
	}
}

// ------------------------------- NEXTION button-click receive --------------------------------




// -------------------------------- NEXTION Receive Callback ---------------------------------
void UART_Nextion_RxCpltCallback(UART_HandleTypeDef *huart)
{
	// Check if the interrupt comes from the UART connected to the NEXTION display
	if(huart->Instance == nextion_huart->Instance)
	{
		// Rrestart DMA reception for the next 4-byte message
		HAL_UART_Receive_DMA(nextion_huart, (uint8_t *)rxNextionBuf, 4);

		// Process the received NEXTION message stored in rxNextionBuf[4]
		// (This handles keys, mode switching, STOP typing, MODE typing, etc.)
		NEXTION_Receive_DMA();
	}
}

// --------------------------------- NEXTION Receive Callback ----------------------------------



// ---------------------------------- Return tState structure ----------------------------------
TypingState_t UART_Get_Nextion_Data(void)
{
	return tState;													// report all values from tState structure
}
// ---------------------------------- Return tState structure ----------------------------------


