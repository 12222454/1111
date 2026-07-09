#ifndef __LIGHT_SENSOR_H
#define __LIGHT_SENSOR_H

#include "stm32f4xx.h"

void LightSensor_Init(void);
uint16_t LightSensor_ReadRaw(void);
uint16_t LightSensor_ReadFiltered(void);
uint8_t LightSensor_RawToPercent(uint16_t raw);

#endif
