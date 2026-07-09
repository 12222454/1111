#include "uart4.h"
#include "stm32f4xx.h"

uint8_t UART4_RX_BUF[UART4_RX_BUF_SIZE];
volatile uint16_t UART4_RX_CNT = 0U;
volatile uint8_t UART4_RX_READY = 0U;
static uint8_t uart4_receiving = 0U;

uint8_t CTRL_DATA_BUF[CTRL_DATA_BUF_SIZE];
volatile uint16_t CTRL_DATA_CNT = 0U;
volatile uint8_t CTRL_DATA_READY = 0U;

uint8_t EXEC_CTRL_FRAME[EXEC_CTRL_FRAME_BUF_SIZE];
volatile uint16_t EXEC_CTRL_FRAME_CNT = 0U;
volatile uint8_t EXEC_CTRL_FRAME_READY = 0U;

uint8_t ESP12F_CTRL_STATE_FRAME[ESP12F_CTRL_STATE_FRAME_BUF_SIZE];
volatile uint16_t ESP12F_CTRL_STATE_FRAME_CNT = 0U;
volatile uint8_t ESP12F_CTRL_STATE_FRAME_READY = 0U;

static void UART4_ResetRxState(void)
{
	uart4_receiving = 0U;
}

static void UART4_BuildCtrlFrames(void)
{
	uint16_t frame_len;

	if (UART4_RX_CNT != 4U)
	{
		CTRL_DATA_CNT = 0U;
		CTRL_DATA_READY = 0U;
		EXEC_CTRL_FRAME_CNT = 0U;
		EXEC_CTRL_FRAME_READY = 0U;
		ESP12F_CTRL_STATE_FRAME_CNT = 0U;
		ESP12F_CTRL_STATE_FRAME_READY = 0U;
		return;
	}

	CTRL_DATA_CNT = 2U;
	CTRL_DATA_BUF[0] = UART4_RX_BUF[1];
	CTRL_DATA_BUF[1] = UART4_RX_BUF[2];
	CTRL_DATA_READY = 1U;

	frame_len = 9U;
	if (frame_len > EXEC_CTRL_FRAME_BUF_SIZE)
	{
		EXEC_CTRL_FRAME_CNT = 0U;
		EXEC_CTRL_FRAME_READY = 0U;
		return;
	}

	EXEC_CTRL_FRAME_CNT = 0U;
	EXEC_CTRL_FRAME[EXEC_CTRL_FRAME_CNT++] = 0x00U;
	EXEC_CTRL_FRAME[EXEC_CTRL_FRAME_CNT++] = 0x00U;
	EXEC_CTRL_FRAME[EXEC_CTRL_FRAME_CNT++] = 0x01U;
	EXEC_CTRL_FRAME[EXEC_CTRL_FRAME_CNT++] = 0xAAU;
	EXEC_CTRL_FRAME[EXEC_CTRL_FRAME_CNT++] = 0xBBU;
	EXEC_CTRL_FRAME[EXEC_CTRL_FRAME_CNT++] = CTRL_DATA_BUF[0];
	EXEC_CTRL_FRAME[EXEC_CTRL_FRAME_CNT++] = CTRL_DATA_BUF[1];
	EXEC_CTRL_FRAME[EXEC_CTRL_FRAME_CNT++] = 0xFEU;
	EXEC_CTRL_FRAME[EXEC_CTRL_FRAME_CNT++] = 0xFFU;
	EXEC_CTRL_FRAME_READY = 1U;

	frame_len = 6U;
	if (frame_len > ESP12F_CTRL_STATE_FRAME_BUF_SIZE)
	{
		ESP12F_CTRL_STATE_FRAME_CNT = 0U;
		ESP12F_CTRL_STATE_FRAME_READY = 0U;
		return;
	}

	ESP12F_CTRL_STATE_FRAME_CNT = 0U;
	ESP12F_CTRL_STATE_FRAME[ESP12F_CTRL_STATE_FRAME_CNT++] = 0xEEU;
	ESP12F_CTRL_STATE_FRAME[ESP12F_CTRL_STATE_FRAME_CNT++] = 0xFFU;
	ESP12F_CTRL_STATE_FRAME[ESP12F_CTRL_STATE_FRAME_CNT++] = CTRL_DATA_BUF[0];
	ESP12F_CTRL_STATE_FRAME[ESP12F_CTRL_STATE_FRAME_CNT++] = CTRL_DATA_BUF[1];
	ESP12F_CTRL_STATE_FRAME[ESP12F_CTRL_STATE_FRAME_CNT++] = 0xFFU;
	ESP12F_CTRL_STATE_FRAME[ESP12F_CTRL_STATE_FRAME_CNT++] = 0xFFU;
	ESP12F_CTRL_STATE_FRAME_READY = 1U;
}

void UART4_Init(uint32_t baudrate)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	USART_InitTypeDef USART_InitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;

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
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 2U;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 4U;
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_Init(&NVIC_InitStructure);

	UART4_RX_CNT = 0U;
	UART4_RX_READY = 0U;
	UART4_ResetRxState();

	CTRL_DATA_CNT = 0U;
	CTRL_DATA_READY = 0U;

	EXEC_CTRL_FRAME_CNT = 0U;
	EXEC_CTRL_FRAME_READY = 0U;

	ESP12F_CTRL_STATE_FRAME_CNT = 0U;
	ESP12F_CTRL_STATE_FRAME_READY = 0U;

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

	if (USART_GetITStatus(UART4, USART_IT_RXNE) != RESET)
	{
		b = (uint8_t)USART_ReceiveData(UART4);

		if (UART4_RX_READY != 0U)
		{
			return;
		}

		if (uart4_receiving == 0U)
		{
			if (b == 0xFFU)
			{
				UART4_RX_CNT = 0U;
				UART4_RX_BUF[UART4_RX_CNT++] = 0xFFU;
				uart4_receiving = 1U;
			}
		}
		else
		{
			if (UART4_RX_CNT < UART4_RX_BUF_SIZE)
			{
				UART4_RX_BUF[UART4_RX_CNT++] = b;

				if (b == 0xFEU)
				{
					uart4_receiving = 0U;
					UART4_RX_READY = 1U;
					UART4_BuildCtrlFrames();
				}
			}
			else
			{
				UART4_RX_CNT = 0U;
				UART4_RX_READY = 0U;
				CTRL_DATA_CNT = 0U;
				CTRL_DATA_READY = 0U;
				EXEC_CTRL_FRAME_CNT = 0U;
				EXEC_CTRL_FRAME_READY = 0U;
				ESP12F_CTRL_STATE_FRAME_CNT = 0U;
				ESP12F_CTRL_STATE_FRAME_READY = 0U;
				UART4_ResetRxState();
			}
		}
	}
}
