#ifndef __USART2_H
#define __USART2_H

#include "stm32f4xx.h"

/* 七合一土壤传感器 Modbus 回包：01 03 10 [16 字节数据] CRC_L CRC_H，共 21 字节 */
#define USART2_SOIL_FRAME_LEN   21U
#define USART2_SOIL_PAYLOAD_LEN 16U

typedef struct
{
	uint16_t moisture_raw;   /* 0~1000 对应 0~100.0%RH（÷10 得一位小数） */
	float    temp_c;       /* -20.0~80.0℃，由寄存器 -200~800 换算 */
	uint16_t ec_uS_cm;     /* 0~20000 uS/cm */
	float    ph;           /* 约 3.0~10.0，由寄存器 30~100 换算 */
	uint16_t n_mgkg;       /* 0~2000 mg/kg */
	uint16_t p_mgkg;
	uint16_t k_mgkg;
	uint16_t salt_mgkg;
} USART2_SoilSensor_t;

extern volatile USART2_SoilSensor_t USART2_SoilData;
extern volatile uint8_t USART2_SoilDataFresh;
/* 最近一次有效帧中的 16 字节寄存器区原样（不含 01 03 10 与 CRC），供串口 3 拼包 */
extern volatile uint8_t USART2_SoilPayload16[USART2_SOIL_PAYLOAD_LEN];

void USART2_Init(uint32_t baudrate);
void USART2_SendByte(uint8_t ch);
void USART2_SendString(uint8_t *str);
void USART2_SendBuffer(const uint8_t *data, uint16_t len);

/* 固定 RTU：01 03 00 00 00 08 44 0C；须在 Poll 前周期性调用，否则从机不回包、载荷全 0 */
void USART2_SoilSensorRequest(void);
/* 主循环调用：从 RX 缓存中拆出完整帧、校验 CRC、更新 USART2_SoilData */
void USART2_SoilSensorPoll(void);

#endif
