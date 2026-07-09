#ifndef __UART4_H
#define __UART4_H

#include "stm32f4xx.h"

#define UART4_RX_BUF_SIZE            200U
#define CTRL_DATA_BUF_SIZE           200U
#define EXEC_CTRL_FRAME_BUF_SIZE     200U
#define ESP12F_CTRL_STATE_FRAME_BUF_SIZE 200U

extern uint8_t UART4_RX_BUF[UART4_RX_BUF_SIZE];
extern volatile uint16_t UART4_RX_CNT;
extern volatile uint8_t UART4_RX_READY;

extern uint8_t CTRL_DATA_BUF[CTRL_DATA_BUF_SIZE];
extern volatile uint16_t CTRL_DATA_CNT;
extern volatile uint8_t CTRL_DATA_READY;

extern uint8_t EXEC_CTRL_FRAME[EXEC_CTRL_FRAME_BUF_SIZE];
extern volatile uint16_t EXEC_CTRL_FRAME_CNT;
extern volatile uint8_t EXEC_CTRL_FRAME_READY;

extern uint8_t ESP12F_CTRL_STATE_FRAME[ESP12F_CTRL_STATE_FRAME_BUF_SIZE];
extern volatile uint16_t ESP12F_CTRL_STATE_FRAME_CNT;
extern volatile uint8_t ESP12F_CTRL_STATE_FRAME_READY;

void UART4_Init(uint32_t baudrate);
void UART4_SendByte(uint8_t ch);
void UART4_SendString(uint8_t *str);
void UART4_SendBuffer(const uint8_t *data, uint16_t len);

#endif
