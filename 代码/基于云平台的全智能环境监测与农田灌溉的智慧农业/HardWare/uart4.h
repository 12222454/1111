#ifndef __UART4_H
#define __UART4_H

#include "stm32f4xx.h"

void UART4_Init(uint32_t baudrate);
void UART4_SendByte(uint8_t ch);
void UART4_SendString(uint8_t *str);
void UART4_SendBuffer(const uint8_t *data, uint16_t len);

#endif
