#include "usart1.h"
#include "stm32f4xx.h"

// 接收缓冲区
uint8_t USART1_RX_BUF[200];
uint8_t USART1_RX_CNT = 0;
uint8_t USART1_RX_FLAG = 0;

/**
  * 功能：串口1初始化
  * 波特率：115200
  */
void USART1_Init(uint32_t baudrate)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    // 开时钟
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);

    // 引脚复用
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource9, GPIO_AF_USART1);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource10, GPIO_AF_USART1);

    // GPIO 配置
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9 | GPIO_Pin_10;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    // 串口参数配置
    USART_InitStructure.USART_BaudRate = baudrate;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART1, &USART_InitStructure);

    // 开启接收中断
    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);

    // 中断优先级配置
    NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 2;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 2;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    // 使能串口
    USART_Cmd(USART1, ENABLE);
}

/**
  * 功能：串口发送单个字节
  */
void USART1_SendByte(uint8_t ch)
{
    USART_SendData(USART1, ch);
    while(USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);
}

/**
  * 功能：串口发送字符串
  */
void USART1_SendString(uint8_t *str)
{
    while(*str != '\0')
    {
        USART1_SendByte(*str);
        str++;
    }
}

/**
  * 功能：串口1中断服务函数
  */

void USART1_IRQHandler(void)
{
    uint8_t temp;
    static uint8_t state = 0;  // 状态机：0=等待帧头 1=已收AA 2=接收数据中

    if(USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)
    {
        temp = USART_ReceiveData(USART1);  // 读取数据

        // ==========================================
        // 状态机：接收 AA BB 开头，FE FF 结尾（完整保存）
        // ==========================================
        switch(state)
        {
            // 0：等待第一个帧头 0xAA
            case 0:
                if(temp == 0xAA)
                {
                    USART1_RX_BUF[USART1_RX_CNT++] = temp;  // 保存 AA ?
                    state = 1;
                }
                break;

            // 1：等待第二个帧头 0xBB
            case 1:
                if(temp == 0xBB)
                {
                    USART1_RX_BUF[USART1_RX_CNT++] = temp;  // 保存 BB ?
                    state = 2;                             // 开始接收数据
                }
                else
                {
                    USART1_RX_CNT = 0;                     // 出错，清空
                    state = 0;                             // 重新等待
                }
                break;

            // 2：接收数据 + 检测结尾 FE FF
            case 2:
                // 防止缓冲区溢出
                if(USART1_RX_CNT < 198)
                {
                    USART1_RX_BUF[USART1_RX_CNT++] = temp;  // 保存数据/FE/FF ?
                }

                // 判断最后两个字节是不是 0xFE 0xFF
                if(USART1_RX_CNT >= 2)
                {
                    if( USART1_RX_BUF[USART1_RX_CNT-2] == 0xFE &&
                        USART1_RX_BUF[USART1_RX_CNT-1] == 0xFF )
                    {
                        USART1_RX_FLAG = 1;  // 帧接收完成
                        state = 0;           // 重置状态
                    }
                }
                break;

            default:
                state = 0;
                USART1_RX_CNT = 0;
                break;
        }
    }

						
  if(USART1_RX_FLAG == 1)
    {
    // 把接收到的数据 原样发送出去（十六进制/原始数据）
			for(uint16_t i=0; i<USART1_RX_CNT; i++)
			{
					USART1_SendByte(USART1_RX_BUF[i]);
			}

			// 清空接收
			USART1_RX_CNT = 0;
			USART1_RX_FLAG = 0;

			// 清空缓冲区
			for(uint16_t i=0; i<200; i++)
			{
					USART1_RX_BUF[i] = 0;
			}
    }

}

