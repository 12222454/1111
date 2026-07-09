#ifndef __USART1_H
#define __USART1_H

#include "stm32f4xx.h"

#define LORA_BUF_SIZE           200U
#define LORA_MIN_FRAME_SIZE       9U
#define LORA_BYTE_COUNT_INDEX     6U

#define FRAME1_BUF_SIZE         200U
#define FRAME2_BUF_SIZE         200U

extern uint8_t FRAME1_BUF[FRAME1_BUF_SIZE];
extern volatile uint16_t FRAME1_CNT;
extern volatile uint8_t FRAME1_READY;

extern uint8_t FRAME2_BUF[FRAME2_BUF_SIZE];
extern volatile uint16_t FRAME2_CNT;
extern volatile uint8_t FRAME2_READY;

void USART1_Init(uint32_t baudrate);
void USART1_SendByte(uint8_t ch);
void USART1_SendString(uint8_t *str);
void USART1_SendBuffer(const uint8_t *data, uint16_t len);
void USART1_SendExecCtrlFrame(const uint8_t *data, uint16_t len);

#endif
