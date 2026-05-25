/*
 * Calibration.h
 *
 *  Created on: May 4, 2026
 *      Author: Gady-Legion
 */

#ifndef INC_CALIBRATION_H_
#define INC_CALIBRATION_H_



#define SLAVE_ID   1						// choose Slave card for calibration

#if (SLAVE_ID < 1) || (SLAVE_ID > 5)
#error "Invalid SLAVE_ID"
#endif



typedef struct {

	// -------- ADC --------
	float vref_adc;

	float u25_offset;
	float u25_gain;

	float u500_offset;
	float u500_gain;

	float i_coarse_offset;
	float i_coarse_gain;

	float i_fine_offset;
	float i_fine_gain;



	// -------- DAC --------
	float vref_dac;

	float dac_coarse_cal;
	float dac_coarse_offset;

	float dac_fine_cal;
	float dac_fine_offset;

} calib_t;



extern const calib_t calib[5];



#define VREF_ADS131A04     (calib[SLAVE_ID-1].vref_adc)

#define u_25V_offset       (calib[SLAVE_ID-1].u25_offset)
#define u_25V_linear       (calib[SLAVE_ID-1].u25_gain)

#define u_500V_offset      (calib[SLAVE_ID-1].u500_offset)
#define u_500V_linear      (calib[SLAVE_ID-1].u500_gain)

#define i_coarse_offset    (calib[SLAVE_ID-1].i_coarse_offset)
#define i_coarse_gain      (calib[SLAVE_ID-1].i_coarse_gain)

#define i_fine_offset      (calib[SLAVE_ID-1].i_fine_offset)
#define i_fine_gain        (calib[SLAVE_ID-1].i_fine_gain)



#define VREF_DAC8552       (calib[SLAVE_ID-1].vref_dac)

#define DAC_coarse_cal     (calib[SLAVE_ID-1].dac_coarse_cal)
#define DAC_coarse_offset  (calib[SLAVE_ID-1].dac_coarse_offset)

#define DAC_fine_cal       (calib[SLAVE_ID-1].dac_fine_cal)
#define DAC_fine_offset    (calib[SLAVE_ID-1].dac_fine_offset)



#endif /* INC_CALIBRATION_H_ */


