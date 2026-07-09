#ifndef __FILL_LIGHT_H
#define __FILL_LIGHT_H

#include "stm32f4xx.h"

void FillLight_Init(void);
void FillLight_Set(uint8_t on);
uint8_t FillLight_GetState(void);

#endif
