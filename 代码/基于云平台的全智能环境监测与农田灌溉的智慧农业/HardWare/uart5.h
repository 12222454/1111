#ifndef __UART5_H
#define __UART5_H

#include "stm32f4xx.h"

extern uint8_t UART5_RX_BUF[200];
extern uint8_t UART5_RX_CNT;
extern uint8_t UART5_RX_FLAG;

void UART5_Init(uint32_t baudrate);
void UART5_SendByte(uint8_t ch);
void UART5_SendString(uint8_t *str);

#endif
