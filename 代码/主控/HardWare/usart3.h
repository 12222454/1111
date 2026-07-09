#ifndef __USART3_H
#define __USART3_H

#include "stm32f4xx.h"

void USART3_Init(uint32_t baudrate);
void USART3_SendByte(uint8_t ch);
void USART3_SendString(uint8_t *str);
void USART3_SendBuffer(const uint8_t *data, uint16_t len);

#endif
