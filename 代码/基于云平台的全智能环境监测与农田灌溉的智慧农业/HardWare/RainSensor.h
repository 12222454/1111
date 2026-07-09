#ifndef __RAIN_SENSOR_H
#define __RAIN_SENSOR_H

#include "stm32f4xx.h"

/* Rain sensor module (AO + DO)
 * Default wiring (chosen to avoid conflicts in this project):
 *  - AO -> PA2 (ADC1_CH2)
 *  - DO -> PB0 (optional, not used for rain decision now)
 */

void RainSensor_Init(void);

/* Legacy DO status (optional, not used by main rain decision) */
uint8_t RainSensor_ReadDO(void);

/* AO analog raw value */
uint16_t RainSensor_ReadRawAO(void);

/* AO analog filtered value (smoothed) */
uint16_t RainSensor_ReadFilteredAO(void);

/* AO-based rain state (1: raining, 0: no rain) */
uint8_t RainSensor_IsRainingByAO(void);

#endif

