#ifndef __FLAME_SENSOR_H
#define __FLAME_SENSOR_H

#include "stm32f4xx.h"

void FlameSensor_Init(void);
void FlameSensor_RecalibrateBaseline(void);
uint16_t FlameSensor_ReadRaw(void);
uint16_t FlameSensor_ReadFiltered(void);
uint8_t FlameSensor_ToPercent(uint16_t raw);

#endif
