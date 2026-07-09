#ifndef __USART1_H
#define __USART1_H

#include "stm32f4xx.h"

// 外部变量声明
extern uint8_t USART1_RX_BUF[200];
extern uint8_t USART1_RX_CNT;
extern uint8_t USART1_RX_FLAG;

// 函数声明
void USART1_Init(uint32_t baudrate);
void USART1_SendByte(uint8_t ch);
void USART1_SendString(uint8_t *str);


#endif
