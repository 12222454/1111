#ifndef __UART5_H
#define __UART5_H

#include "stm32f4xx.h"

void UART5_Init(uint32_t baudrate);
void UART5_SendByte(uint8_t ch);
void UART5_SendString(uint8_t *str);
void UART5_SendBuffer(const uint8_t *data, uint16_t len);

#endif
