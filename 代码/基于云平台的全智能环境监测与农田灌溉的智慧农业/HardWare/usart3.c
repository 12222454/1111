#include "usart3.h"
#include "stm32f4xx.h"
#include <string.h>

uint8_t USART3_RX_BUF[200];
uint8_t USART3_RX_CNT = 0;
uint8_t USART3_RX_FLAG = 0;

uint8_t g_usart3_controller_ctrl_frame[USART3_CTRL_FRAME_MAX_LEN];
uint8_t g_usart3_controller_ctrl_frame_len = 0U;
uint8_t g_usart3_controller_ctrl_frame_ready = 0U;

#define USART3_MB_RX_CAP          256U
#define USART3_CTRL_RX_CAP         64U
#define USART3_CTRL_FRAME_HEAD0  0xAAU
#define USART3_CTRL_FRAME_HEAD1  0xBBU
#define USART3_CTRL_FRAME_TAIL0  0xFEU
#define USART3_CTRL_FRAME_TAIL1  0xFFU

static uint8_t s_mb_rx[USART3_MB_RX_CAP];
static volatile uint16_t s_mb_rx_len = 0U;
static uint8_t s_ctrl_rx[USART3_CTRL_RX_CAP];
static uint8_t s_ctrl_rx_len = 0U;

static uint16_t USART3_Modbus_CRC16(const uint8_t *data, uint16_t len)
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

static void USART3_ParseControllerCtrlByte(uint8_t b)
{
	if (s_ctrl_rx_len >= USART3_CTRL_RX_CAP)
	{
		s_ctrl_rx_len = 0U;
	}

	if (s_ctrl_rx_len == 0U)
	{
		if (b == USART3_CTRL_FRAME_HEAD0)
		{
			s_ctrl_rx[s_ctrl_rx_len++] = b;
		}
		return;
	}

	if (s_ctrl_rx_len == 1U)
	{
		if (b == USART3_CTRL_FRAME_HEAD1)
		{
			s_ctrl_rx[s_ctrl_rx_len++] = b;
		}
		else if (b == USART3_CTRL_FRAME_HEAD0)
		{
			s_ctrl_rx[0] = b;
			s_ctrl_rx_len = 1U;
		}
		else
		{
			s_ctrl_rx_len = 0U;
		}
		return;
	}

	if (s_ctrl_rx_len < USART3_CTRL_RX_CAP)
	{
		s_ctrl_rx[s_ctrl_rx_len++] = b;
	}

	if (s_ctrl_rx_len >= 4U)
	{
		if ((s_ctrl_rx[s_ctrl_rx_len - 2U] == USART3_CTRL_FRAME_TAIL0) &&
			(s_ctrl_rx[s_ctrl_rx_len - 1U] == USART3_CTRL_FRAME_TAIL1))
		{
			uint8_t i;
			for (i = 0U; i < s_ctrl_rx_len; i++)
			{
				g_usart3_controller_ctrl_frame[i] = s_ctrl_rx[i];
			}
			g_usart3_controller_ctrl_frame_len = s_ctrl_rx_len;
			g_usart3_controller_ctrl_frame_ready = 1U;
			s_ctrl_rx_len = 0U;
		}
	}
}

void USART3_Init(uint32_t baudrate)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	USART_InitTypeDef USART_InitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;

	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);

	GPIO_PinAFConfig(GPIOB, GPIO_PinSource10, GPIO_AF_USART3);
	GPIO_PinAFConfig(GPIOB, GPIO_PinSource11, GPIO_AF_USART3);

	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10 | GPIO_Pin_11;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
	GPIO_Init(GPIOB, &GPIO_InitStructure);

	USART_InitStructure.USART_BaudRate = baudrate;
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;
	USART_InitStructure.USART_StopBits = USART_StopBits_1;
	USART_InitStructure.USART_Parity = USART_Parity_No;
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
	USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
	USART_Init(USART3, &USART_InitStructure);

	s_mb_rx_len = 0U;

	USART_ITConfig(USART3, USART_IT_RXNE, ENABLE);

	NVIC_InitStructure.NVIC_IRQChannel = USART3_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 2;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 4;
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_Init(&NVIC_InitStructure);

	USART_Cmd(USART3, ENABLE);
}

void USART3_SendByte(uint8_t ch)
{
	USART_SendData(USART3, ch);
	while (USART_GetFlagStatus(USART3, USART_FLAG_TXE) == RESET)
	{
	}
}

void USART3_SendString(uint8_t *str)
{
	while (*str != 0)
	{
		USART3_SendByte(*str);
		str++;
	}
}

void USART3_SendBuffer(const uint8_t *data, uint16_t len)
{
	uint16_t i;
	for (i = 0; i < len; i++)
	{
		USART3_SendByte(data[i]);
	}
	while (USART_GetFlagStatus(USART3, USART_FLAG_TC) == RESET)
	{
	}
}

uint8_t USART3_FetchControllerCtrlFrame(uint8_t *dst, uint8_t *out_len, uint8_t max_len)
{
	uint8_t i;
	uint8_t len;

	if (dst == NULL || out_len == NULL || max_len == 0U)
	{
		return 0U;
	}
	if (g_usart3_controller_ctrl_frame_ready == 0U)
	{
		return 0U;
	}

	__disable_irq();
	len = g_usart3_controller_ctrl_frame_len;
	if (len > max_len)
	{
		len = max_len;
	}
	for (i = 0U; i < len; i++)
	{
		dst[i] = g_usart3_controller_ctrl_frame[i];
	}
	*out_len = len;
	g_usart3_controller_ctrl_frame_ready = 0U;
	__enable_irq();
	return 1U;
}

void USART3_IRQHandler(void)
{
	while (USART_GetITStatus(USART3, USART_IT_RXNE) != RESET)
	{
		uint8_t b = (uint8_t)USART_ReceiveData(USART3);
		USART3_ParseControllerCtrlByte(b);
		if (s_mb_rx_len < USART3_MB_RX_CAP)
		{
			s_mb_rx[s_mb_rx_len] = b;
			s_mb_rx_len++;
		}
	}
}

void USART3_ModbusSlavePoll(const uint16_t *holding15, uint8_t slave_id)
{
	uint8_t rsp[256];
	uint8_t req[8];
	uint16_t max_shift;
	uint16_t crc_ok;
	uint16_t crc_got;
	uint16_t start;
	uint16_t qty;
	uint16_t i;
	uint16_t o;
	uint8_t fc;

	if (holding15 == NULL || slave_id == 0U)
	{
		return;
	}

	max_shift = 0U;
	while (s_mb_rx_len >= 8U && max_shift < 256U)
	{
		__disable_irq();
		if (s_mb_rx_len < 8U)
		{
			__enable_irq();
			break;
		}
		memcpy(req, s_mb_rx, 8U);
		__enable_irq();

		if (req[0] != slave_id)
		{
			__disable_irq();
			if (s_mb_rx_len >= 1U)
			{
				memmove(s_mb_rx, s_mb_rx + 1, (size_t)(s_mb_rx_len - 1U));
				s_mb_rx_len--;
			}
			__enable_irq();
			max_shift++;
			continue;
		}

		crc_ok = USART3_Modbus_CRC16(req, 6U);
		crc_got = (uint16_t)req[6] | ((uint16_t)req[7] << 8U);
		if (crc_ok != crc_got)
		{
			__disable_irq();
			if (s_mb_rx_len >= 1U)
			{
				memmove(s_mb_rx, s_mb_rx + 1, (size_t)(s_mb_rx_len - 1U));
				s_mb_rx_len--;
			}
			__enable_irq();
			max_shift++;
			continue;
		}

		fc = req[1];
		if (fc == 0x03U)
		{
			start = (uint16_t)(((uint16_t)req[2] << 8) | (uint16_t)req[3]);
			qty = (uint16_t)(((uint16_t)req[4] << 8) | (uint16_t)req[5]);

			if (qty == 0U || qty > 125U || (uint32_t)start + (uint32_t)qty > 15U)
			{
				o = 0U;
				rsp[o++] = slave_id;
				rsp[o++] = (uint8_t)(0x03U | 0x80U);
				rsp[o++] = 0x02U;
				crc_ok = USART3_Modbus_CRC16(rsp, o);
				rsp[o++] = (uint8_t)(crc_ok & 0xFFU);
				rsp[o++] = (uint8_t)((crc_ok >> 8) & 0xFFU);
				USART3_SendBuffer(rsp, o);
			}
			else
			{
				o = 0U;
				rsp[o++] = slave_id;
				rsp[o++] = 0x03U;
				rsp[o++] = (uint8_t)(qty * 2U);
				for (i = 0U; i < qty; i++)
				{
					uint16_t v = holding15[start + i];
					rsp[o++] = (uint8_t)(v >> 8);
					rsp[o++] = (uint8_t)(v & 0xFFU);
				}
				crc_ok = USART3_Modbus_CRC16(rsp, o);
				rsp[o++] = (uint8_t)(crc_ok & 0xFFU);
				rsp[o++] = (uint8_t)((crc_ok >> 8) & 0xFFU);
				USART3_SendBuffer(rsp, o);
			}
		}
		else
		{
			o = 0U;
			rsp[o++] = slave_id;
			rsp[o++] = (uint8_t)(fc | 0x80U);
			rsp[o++] = 0x01U;
			crc_ok = USART3_Modbus_CRC16(rsp, o);
			rsp[o++] = (uint8_t)(crc_ok & 0xFFU);
			rsp[o++] = (uint8_t)((crc_ok >> 8) & 0xFFU);
			USART3_SendBuffer(rsp, o);
		}

		__disable_irq();
		if (s_mb_rx_len >= 8U)
		{
			memmove(s_mb_rx, s_mb_rx + 8, (size_t)(s_mb_rx_len - 8U));
			s_mb_rx_len -= 8U;
		}
		__enable_irq();
		max_shift = 0U;
	}
}

void USART3_UsrCloudActivePush(const uint16_t *holding15, uint8_t slave_id)
{
	uint8_t tx[42];
	uint16_t i;
	uint16_t pos;
	uint16_t crc;
	/* 与示例一致：功能码 0x46；起始地址/寄存器数为大端；15 个寄存器时数据区 30 字节 */
	const uint16_t reg_start_pdu = 0x0000U;
	const uint16_t reg_qty = 15U;
	const uint8_t data_bytes = 30U;

	if (holding15 == NULL || slave_id == 0U)
	{
		return;
	}

	tx[0] = 0x11U;
	tx[1] = 0x11U;
	tx[2] = 0x00U;
	tx[3] = slave_id;
	tx[4] = 0x46U;
	tx[5] = (uint8_t)(reg_start_pdu >> 8);
	tx[6] = (uint8_t)(reg_start_pdu & 0xFFU);
	tx[7] = (uint8_t)(reg_qty >> 8);
	tx[8] = (uint8_t)(reg_qty & 0xFFU);
	tx[9] = data_bytes;
	pos = 10U;
	for (i = 0U; i < reg_qty; i++)
	{
		uint16_t v = holding15[i];
		tx[pos++] = (uint8_t)(v >> 8);
		tx[pos++] = (uint8_t)(v & 0xFFU);
	}
	/* CRC：Modbus 多项式，校验从「从机地址」到「数据末字节」，不含前缀 11 11 00 */
	crc = USART3_Modbus_CRC16(&tx[3], (uint16_t)(1U + 1U + 2U + 2U + 1U + (uint16_t)data_bytes));
	tx[pos++] = (uint8_t)(crc & 0xFFU);
	tx[pos++] = (uint8_t)((crc >> 8) & 0xFFU);
	USART3_SendBuffer(tx, pos);
}
