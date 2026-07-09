#ifndef __SMOKE_SENSOR_H
#define __SMOKE_SENSOR_H

#include "stm32f4xx.h"

void SmokeSensor_Init(void);
void SmokeSensor_RecalibrateBaseline(void);
uint16_t SmokeSensor_ReadRaw(void);
uint16_t SmokeSensor_ReadFiltered(void);
uint8_t SmokeSensor_ToPercent(uint16_t raw);

#endif
