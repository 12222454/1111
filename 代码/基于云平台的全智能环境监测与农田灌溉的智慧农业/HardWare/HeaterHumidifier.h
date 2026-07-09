#ifndef __HEATER_HUMIDIFIER_H
#define __HEATER_HUMIDIFIER_H

#include "stm32f4xx.h"

void HeaterHumidifier_Init(void);

/* 加热：低电平开启。加湿：高电平开启（与 HeaterHumidifier.c 一致） */
void Heater_Set(uint8_t on);
void Humidifier_Set(uint8_t on);

uint8_t Heater_GetState(void);
uint8_t Humidifier_GetState(void);

#endif
