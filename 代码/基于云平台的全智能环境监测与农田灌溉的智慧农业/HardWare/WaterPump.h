#ifndef __WATER_PUMP_H
#define __WATER_PUMP_H

#include "stm32f4xx.h"

/* 0/1: 水肥配比（清水、母液）；2: 灌溉专用，勿参与 Fertigation 角色 */
#define WATER_PUMP_COUNT 3U
#define WATER_PUMP_IRRIGATION_INDEX 2U

void WaterPump_Init(void);
void WaterPump_Set(uint8_t pump_index, uint8_t on);
uint8_t WaterPump_GetState(uint8_t pump_index);

#endif
