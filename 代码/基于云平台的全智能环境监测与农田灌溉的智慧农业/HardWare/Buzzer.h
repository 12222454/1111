#ifndef __BUZZER_H
#define __BUZZER_H

#include "stm32f4xx.h"

void Buzzer_Init(void);
void Buzzer_Set(uint8_t on);
uint8_t Buzzer_GetState(void);

#endif
