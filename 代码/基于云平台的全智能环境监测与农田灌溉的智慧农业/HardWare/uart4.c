#include "uart4.h"
#include "stm32f4xx.h"
#include <string.h>

#define UART4_RING_CAP   256U
#define UART4_LINE_MAX   128U

static volatile uint8_t s_rx_ring[UART4_RING_CAP];
static volatile uint16_t s_rx_w;
static volatile uint16_t s_rx_r;

static uint8_t s_line[UART4_LINE_MAX];
static uint16_t s_line_len;

void UART4_Init(uint32_t baudrate)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	USART_InitTypeDef USART_InitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;

	s_rx_w = 0U;
	s_rx_r = 0U;
	s_line_len = 0U;

	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_UART4, ENABLE);

	GPIO_PinAFConfig(GPIOC, GPIO_PinSource10, GPIO_AF_UART4);
	GPIO_PinAFConfig(GPIOC, GPIO_PinSource11, GPIO_AF_UART4);

	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10 | GPIO_Pin_11;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
	GPIO_Init(GPIOC, &GPIO_InitStructure);

	USART_InitStructure.USART_BaudRate = baudrate;
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;
	USART_InitStructure.USART_StopBits = USART_StopBits_1;
	USART_InitStructure.USART_Parity = USART_Parity_No;
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
	USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
	USART_Init(UART4, &USART_InitStructure);

	USART_ITConfig(UART4, USART_IT_RXNE, ENABLE);

	NVIC_InitStructure.NVIC_IRQChannel = UART4_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 2;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 4;
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_Init(&NVIC_InitStructure);

	USART_Cmd(UART4, ENABLE);
}

void UART4_SendByte(uint8_t ch)
{
	USART_SendData(UART4, ch);
	while (USART_GetFlagStatus(UART4, USART_FLAG_TXE) == RESET)
	{
	}
}

void UART4_SendString(uint8_t *str)
{
	while (*str != 0)
	{
		UART4_SendByte(*str);
		str++;
	}
}

void UART4_SendBuffer(const uint8_t *data, uint16_t len)
{
	uint16_t i;
	for (i = 0U; i < len; i++)
	{
		UART4_SendByte(data[i]);
	}
}

void UART4_IRQHandler(void)
{
	uint8_t b;
	uint16_t next;

	if (USART_GetITStatus(UART4, USART_IT_RXNE) == RESET)
	{
		return;
	}
	b = (uint8_t)USART_ReceiveData(UART4);
	next = (uint16_t)((s_rx_w + 1U) % UART4_RING_CAP);
	if (next != s_rx_r)
	{
		s_rx_ring[s_rx_w] = b;
		s_rx_w = next;
	}
}

static uint8_t RingPop(uint8_t *out)
{
	if (s_rx_r == s_rx_w)
	{
		return 0U;
	}
	*out = s_rx_ring[s_rx_r];
	s_rx_r = (uint16_t)((s_rx_r + 1U) % UART4_RING_CAP);
	return 1U;
}

uint8_t UART4_TryReadLine(uint8_t *out, uint16_t cap, uint16_t *out_len)
{
	uint8_t ch;
	uint8_t got;

	if (out == NULL || cap < 2U || out_len == NULL)
	{
		return 0U;
	}

	for (;;)
	{
		__disable_irq();
		got = RingPop(&ch);
		__enable_irq();
		if (!got)
		{
			break;
		}
		if (ch == '\n' || ch == '\r')
		{
			if (ch == '\r')
			{
				continue;
			}
			if (s_line_len > 0U)
			{
				break;
			}
			continue;
		}
		if (s_line_len + 1U < cap && s_line_len < UART4_LINE_MAX)
		{
			s_line[s_line_len++] = ch;
		}
		else
		{
			s_line_len = 0U;
		}
	}

	if (s_line_len == 0U)
	{
		*out_len = 0U;
		return 0U;
	}

	memcpy(out, s_line, s_line_len);
	out[s_line_len] = '\0';
	*out_len = s_line_len;
	s_line_len = 0U;
	return 1U;
}
