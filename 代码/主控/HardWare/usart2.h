#ifndef __USART2_H
#define __USART2_H

#include "stm32f4xx.h"

void USART2_Init(uint32_t baudrate);
void USART2_SendByte(uint8_t ch);
void USART2_SendString(uint8_t *str);
void USART2_SendBuffer(const uint8_t *data, uint16_t len);

#endif
