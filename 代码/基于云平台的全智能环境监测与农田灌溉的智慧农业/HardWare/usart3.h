#ifndef __USART3_H
#define __USART3_H

#include "stm32f4xx.h"

extern uint8_t USART3_RX_BUF[200];
extern uint8_t USART3_RX_CNT;
extern uint8_t USART3_RX_FLAG;

#define USART3_CTRL_FRAME_MAX_LEN 64U
extern uint8_t g_usart3_controller_ctrl_frame[USART3_CTRL_FRAME_MAX_LEN];
extern uint8_t g_usart3_controller_ctrl_frame_len;
extern uint8_t g_usart3_controller_ctrl_frame_ready;

void USART3_Init(uint32_t baudrate);
void USART3_SendByte(uint8_t ch);
void USART3_SendString(uint8_t *str);
void USART3_SendBuffer(const uint8_t *data, uint16_t len);
uint8_t USART3_FetchControllerCtrlFrame(uint8_t *dst, uint8_t *out_len, uint8_t max_len);
/* 云端轮询：解析 RX 中 01 03 读保持寄存器请求，用 holding15[0..14] 对应 40001..40015 应答 */
void USART3_ModbusSlavePoll(const uint16_t *holding15, uint8_t slave_id);
/* 主动上报：11 11 00 + [从机][0x46][起始地址2B][寄存器数2B][数据字节数1B][数据][CRC2B]，15 寄存器时总长 42 */
void USART3_UsrCloudActivePush(const uint16_t *holding15, uint8_t slave_id);

#endif
