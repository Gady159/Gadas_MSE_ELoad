/*
 * Calibration.c
 *
 *  Created on: May 4, 2026
 *      Author: Gady-Legion
 */



#include "Calibration.h"



// Each Slave card has different reference voltages for both ADC and DAC and different amplification due to the precision of resistors, dividers and shunt resistors
const calib_t calib[5] = {

		// -------- Slave 1 --------
		{
				2.4418f,						// VREF  - ADC
				0.00320f, 1.00090f,				// 25V   - offset + gain
				0.0990f,  1.00170f,				// 500V  - offset + gain
				0.011000f, 22.0f/1.012600f,		// 100A  - offset + gain
				0.00000f,  2.20f/1.001970f,		// 100mA - offset + gain

				4.9953f,						// VREF - DAC
				1.0f/1.00007f, -0.03140f/10.0f,	// COARSE - gain + offset
				1.0f/1.00050f, -0.0000290f		// FINE   - gain + offset
		},

		// -------- Slave 2 --------
		{
				2.4414f,						// VREF  - ADC
				0.00420f, 1.00105f,				// 25V   - offset + gain
				0.0690f,  1.00105f,				// 500V  - offset + gain
				0.034970f, 22.0f/1.013750f,		// 100A  - offset + gain
				0.00000f,  2.20f/1.001668f,		// 100mA - offset + gain

				4.9954f,						// VREF - DAC
				1.0f/0.99967f, 0.08350f/10.0f,	// COARSE - gain + offset
				1.0f/1.00117f, 0.0000900f		// FINE   - gain + offset
		},

		// -------- Slave 3 --------
		{
				2.4407f,						// VREF  - ADC
				0.00320f, 1.00100f,				// 25V   - offset + gain
				0.0890f,  1.00040f,				// 500V  - offset + gain
				0.030000f, 22.0f/1.015100f,		// 100A  - offset + gain
				0.00000f,  2.20f/1.001830f,		// 100mA - offset + gain

				4.9945f,						// VREF - DAC
				1.0f/0.99967f, 0.05400f/10.0f,	// COARSE - gain + offset
				1.0f/1.00130f, 0.0000000f		// FINE   - gain + offset
		},

		// -------- Slave 4 --------
		{
				2.4398f,						// VREF  - ADC
				0.00160f, 1.00150f,				// 25V   - offset + gain
				0.0350f,  1.00120f,				// 500V  - offset + gain
				0.022000f, 22.0f/1.004400f,		// 100A  - offset + gain
				0.00000f,  2.20f/1.001660f,		// 100mA - offset + gain

				4.9949f,						// VREF - DAC
				1.0f/0.99883f, -0.02400f/10.0f,	// COARSE - gain + offset
				1.0f/1.00123f, 0.0000230f		// FINE   - gain + offset
		},

		// -------- Slave 5 --------
		{
				2.4412f,						// VREF  - ADC
				0.00420f, 1.00100f,				// 25V   - offset + gain
				0.0350f,  1.00180f,				// 500V  - offset + gain
				0.009000f, 22.0f/1.010500f,		// 100A  - offset + gain
				0.00000f,  2.20f/1.001400f,		// 100mA - offset + gain

				4.9953f,						// VREF - DAC
				1.0f/0.99933f, -0.00300f/10.0f,	// COARSE - gain + offset
				1.0f/1.00197f, 0.0000000f		// FINE   - gain + offset
		}
};


