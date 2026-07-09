#include "usart1.h"
#include "stm32f4xx.h"

uint8_t FRAME1_BUF[FRAME1_BUF_SIZE];
volatile uint16_t FRAME1_CNT = 0U;
volatile uint8_t FRAME1_READY = 0U;
static uint8_t frame1_header_state = 0U;
static uint8_t frame1_receiving = 0U;
static uint16_t frame1_expected_len = 0U;

uint8_t FRAME2_BUF[FRAME2_BUF_SIZE];
volatile uint16_t FRAME2_CNT = 0U;
volatile uint8_t FRAME2_READY = 0U;
static uint8_t frame2_header_state = 0U;
static uint8_t frame2_receiving = 0U;
static uint8_t frame2_tail_state = 0U;

void USART1_Init(uint32_t baudrate)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	USART_InitTypeDef USART_InitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;

	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);

	GPIO_PinAFConfig(GPIOA, GPIO_PinSource9, GPIO_AF_USART1);
	GPIO_PinAFConfig(GPIOA, GPIO_PinSource10, GPIO_AF_USART1);

	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9 | GPIO_Pin_10;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
	GPIO_Init(GPIOA, &GPIO_InitStructure);

	USART_InitStructure.USART_BaudRate = baudrate;
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;
	USART_InitStructure.USART_StopBits = USART_StopBits_1;
	USART_InitStructure.USART_Parity = USART_Parity_No;
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
	USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
	USART_Init(USART1, &USART_InitStructure);

	USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);

	NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 2U;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 2U;
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_Init(&NVIC_InitStructure);

	FRAME1_CNT = 0U;
	FRAME1_READY = 0U;
	frame1_header_state = 0U;
	frame1_receiving = 0U;
	frame1_expected_len = 0U;

	FRAME2_CNT = 0U;
	FRAME2_READY = 0U;
	frame2_header_state = 0U;
	frame2_receiving = 0U;
	frame2_tail_state = 0U;

	USART_Cmd(USART1, ENABLE);
}

void USART1_SendByte(uint8_t ch)
{
	USART_SendData(USART1, ch);
	while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET)
	{
	}
}

void USART1_SendString(uint8_t *str)
{
	while (*str != 0)
	{
		USART1_SendByte(*str);
		str++;
	}
}

void USART1_SendBuffer(const uint8_t *data, uint16_t len)
{
	uint16_t i;
	for (i = 0U; i < len; i++)
	{
		USART1_SendByte(data[i]);
	}
}

void USART1_SendExecCtrlFrame(const uint8_t *data, uint16_t len)
{
	USART1_SendBuffer(data, len);
}

void USART1_IRQHandler(void)
{
	uint8_t b;

	if (USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)
	{
		b = (uint8_t)USART_ReceiveData(USART1);

		if (FRAME1_READY == 0U)
		{
			if (frame1_receiving != 0U)
			{
				if (FRAME1_CNT < FRAME1_BUF_SIZE)
				{
					FRAME1_BUF[FRAME1_CNT++] = b;

					if (FRAME1_CNT == (LORA_BYTE_COUNT_INDEX + 1U))
					{
						frame1_expected_len = (uint16_t)LORA_MIN_FRAME_SIZE + (uint16_t)FRAME1_BUF[LORA_BYTE_COUNT_INDEX];
						if (frame1_expected_len > FRAME1_BUF_SIZE)
						{
							FRAME1_CNT = 0U;
							frame1_receiving = 0U;
							frame1_header_state = 0U;
							frame1_expected_len = 0U;
						}
					}

					if ((frame1_expected_len != 0U) && (FRAME1_CNT >= frame1_expected_len))
					{
						frame1_receiving = 0U;
						frame1_header_state = 0U;
						frame1_expected_len = 0U;
						FRAME1_READY = 1U;
					}
				}
				else
				{
					FRAME1_CNT = 0U;
					frame1_receiving = 0U;
					frame1_header_state = 0U;
					frame1_expected_len = 0U;
				}
			}
			else if (frame1_header_state == 0U)
			{
				if (b == 0x01U)
				{
					frame1_header_state = 1U;
				}
			}
			else
			{
				if (b == 0x46U)
				{
					FRAME1_CNT = 0U;
					FRAME1_BUF[FRAME1_CNT++] = 0x01U;
					FRAME1_BUF[FRAME1_CNT++] = 0x46U;
					frame1_receiving = 1U;
					frame1_header_state = 0U;
					frame1_expected_len = 0U;
				}
				else if (b == 0x01U)
				{
					frame1_header_state = 1U;
				}
				else
				{
					frame1_header_state = 0U;
				}
			}
		}

		if (FRAME2_READY == 0U)
		{
			if (frame2_receiving != 0U)
			{
				if (FRAME2_CNT < FRAME2_BUF_SIZE)
				{
					FRAME2_BUF[FRAME2_CNT++] = b;

					if (frame2_tail_state == 0U)
					{
						if (b == 0xFEU)
						{
							frame2_tail_state = 1U;
						}
					}
					else
					{
						if (b == 0xFFU)
						{
							frame2_receiving = 0U;
							frame2_header_state = 0U;
							frame2_tail_state = 0U;
							FRAME2_READY = 1U;
						}
						else if (b == 0xFEU)
						{
							frame2_tail_state = 1U;
						}
						else
						{
							frame2_tail_state = 0U;
						}
					}
				}
				else
				{
					FRAME2_CNT = 0U;
					frame2_receiving = 0U;
					frame2_header_state = 0U;
					frame2_tail_state = 0U;
				}
			}
			else if (frame2_header_state == 0U)
			{
				if (b == 0xAAU)
				{
					frame2_header_state = 1U;
				}
			}
			else
			{
				if (b == 0xBBU)
				{
					FRAME2_CNT = 0U;
					FRAME2_BUF[FRAME2_CNT++] = 0xAAU;
					FRAME2_BUF[FRAME2_CNT++] = 0xBBU;
					frame2_receiving = 1U;
					frame2_header_state = 0U;
					frame2_tail_state = 0U;
				}
				else if (b == 0xAAU)
				{
					frame2_header_state = 1U;
				}
				else
				{
					frame2_header_state = 0U;
				}
			}
		}
	}
}
