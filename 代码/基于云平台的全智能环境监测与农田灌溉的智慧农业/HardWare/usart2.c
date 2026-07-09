#include "usart2.h"
#include "stm32f4xx.h"
#include <string.h>

#define USART2_MB_RX_CAP  128U

static uint8_t USART2_MB_RX[USART2_MB_RX_CAP];
static volatile uint16_t USART2_MB_Cnt = 0U;

volatile USART2_SoilSensor_t USART2_SoilData;
volatile uint8_t USART2_SoilDataFresh = 0U;
volatile uint8_t USART2_SoilPayload16[USART2_SOIL_PAYLOAD_LEN];

static uint16_t Modbus_CRC16(const uint8_t *data, uint16_t len)
{
	uint16_t crc = 0xFFFFU;
	uint16_t i;
	uint8_t b;
	int k;

	for (i = 0U; i < len; i++)
	{
		b = data[i];
		crc ^= (uint16_t)b;
		for (k = 0; k < 8; k++)
		{
			if (crc & 1U)
			{
				crc = (crc >> 1) ^ 0xA001U;
			}
			else
			{
				crc >>= 1;
			}
		}
	}
	return crc;
}

static uint16_t BE16(const uint8_t *p)
{
	return (uint16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}

void USART2_SoilSensorRequest(void)
{
	static const uint8_t kSoilModbusReq8[8] = {
		0x01U, 0x03U, 0x00U, 0x00U, 0x00U, 0x08U, 0x44U, 0x0CU
	};
	USART2_SendBuffer(kSoilModbusReq8, (uint16_t)sizeof(kSoilModbusReq8));
}

static void ParseSoilFrame(const uint8_t *f)
{
	int16_t temp_reg;
	uint16_t ph_reg;
	uint8_t j;

	for (j = 0U; j < USART2_SOIL_PAYLOAD_LEN; j++)
	{
		USART2_SoilPayload16[j] = f[3U + j];
	}

	USART2_SoilData.moisture_raw = BE16(&f[3]);

	temp_reg = (int16_t)BE16(&f[5]);
	USART2_SoilData.temp_c = -20.0f + ((float)temp_reg + 200.0f) * 0.1f;

	USART2_SoilData.ec_uS_cm = BE16(&f[7]);

	ph_reg = BE16(&f[9]);
	USART2_SoilData.ph = 3.0f + ((float)ph_reg - 30.0f) / 10.0f;

	USART2_SoilData.n_mgkg = BE16(&f[11]);
	USART2_SoilData.p_mgkg = BE16(&f[13]);
	USART2_SoilData.k_mgkg = BE16(&f[15]);
	USART2_SoilData.salt_mgkg = BE16(&f[17]);

	USART2_SoilDataFresh = 1U;
}

void USART2_Init(uint32_t baudrate)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	USART_InitTypeDef USART_InitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;

	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOD, ENABLE);
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);

	GPIO_PinAFConfig(GPIOD, GPIO_PinSource5, GPIO_AF_USART2);
	GPIO_PinAFConfig(GPIOD, GPIO_PinSource6, GPIO_AF_USART2);

	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_5 | GPIO_Pin_6;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
	GPIO_Init(GPIOD, &GPIO_InitStructure);

	USART_InitStructure.USART_BaudRate = baudrate;
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;
	USART_InitStructure.USART_StopBits = USART_StopBits_1;
	USART_InitStructure.USART_Parity = USART_Parity_No;
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
	USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
	USART_Init(USART2, &USART_InitStructure);

	USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);

	NVIC_InitStructure.NVIC_IRQChannel = USART2_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 2U;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 3U;
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_Init(&NVIC_InitStructure);

	USART_Cmd(USART2, ENABLE);

	USART2_MB_Cnt = 0U;
	memset((void *)USART2_MB_RX, 0, sizeof(USART2_MB_RX));
	memset((void *)USART2_SoilPayload16, 0, sizeof(USART2_SoilPayload16));
}

void USART2_SendByte(uint8_t ch)
{
	USART_SendData(USART2, ch);
	while (USART_GetFlagStatus(USART2, USART_FLAG_TXE) == RESET)
	{
	}
}

void USART2_SendString(uint8_t *str)
{
	while (*str != 0)
	{
		USART2_SendByte(*str);
		str++;
	}
}

void USART2_SendBuffer(const uint8_t *data, uint16_t len)
{
	uint16_t i;
	for (i = 0U; i < len; i++)
	{
		USART2_SendByte(data[i]);
	}
}

void USART2_IRQHandler(void)
{
	uint8_t b;

	if (USART_GetITStatus(USART2, USART_IT_RXNE) != RESET)
	{
		b = (uint8_t)USART_ReceiveData(USART2);
		if (USART2_MB_Cnt < USART2_MB_RX_CAP)
		{
			USART2_MB_RX[USART2_MB_Cnt] = b;
			USART2_MB_Cnt++;
		}
		else
		{
			USART2_MB_Cnt = 0U;
			USART2_MB_RX[0] = b;
			USART2_MB_Cnt = 1U;
		}
	}
}

void USART2_SoilSensorPoll(void)
{
	uint16_t n;
	uint16_t crc_calc;
	uint16_t crc_rx;

	for (;;)
	{
		__disable_irq();
		n = USART2_MB_Cnt;
		if (n < USART2_SOIL_FRAME_LEN)
		{
			__enable_irq();
			break;
		}

		if (USART2_MB_RX[0] == 0x01U && USART2_MB_RX[1] == 0x03U && USART2_MB_RX[2] == 0x10U)
		{
			crc_calc = Modbus_CRC16(USART2_MB_RX, 19U);
			crc_rx = (uint16_t)USART2_MB_RX[19] | ((uint16_t)USART2_MB_RX[20] << 8);
			if (crc_calc == crc_rx)
			{
				ParseSoilFrame(USART2_MB_RX);
				memmove(USART2_MB_RX, USART2_MB_RX + USART2_SOIL_FRAME_LEN,
						(size_t)(n - USART2_SOIL_FRAME_LEN));
				USART2_MB_Cnt = (uint16_t)(n - USART2_SOIL_FRAME_LEN);
				__enable_irq();
				continue;
			}
		}

		memmove(USART2_MB_RX, USART2_MB_RX + 1, (size_t)(n - 1U));
		USART2_MB_Cnt = (uint16_t)(n - 1U);
		__enable_irq();
	}
}
