#include "uart5.h"
#include "stm32f4xx.h"

uint8_t UART5_RX_BUF[200];
uint8_t UART5_RX_CNT = 0;
uint8_t UART5_RX_FLAG = 0;

void UART5_Init(uint32_t baudrate)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC | RCC_AHB1Periph_GPIOD, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_UART5, ENABLE);

    GPIO_PinAFConfig(GPIOC, GPIO_PinSource12, GPIO_AF_UART5);
    GPIO_PinAFConfig(GPIOD, GPIO_PinSource2, GPIO_AF_UART5);

    // TX:PC12
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_12;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init(GPIOC, &GPIO_InitStructure);

    // RX:PD2
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_2;
    GPIO_Init(GPIOD, &GPIO_InitStructure);

    USART_InitStructure.USART_BaudRate = baudrate;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(UART5, &USART_InitStructure);

    USART_ITConfig(UART5, USART_IT_RXNE, ENABLE);

    NVIC_InitStructure.NVIC_IRQChannel = UART5_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 2;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 6;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    USART_Cmd(UART5, ENABLE);
}

void UART5_SendByte(uint8_t ch)
{
    USART_SendData(UART5, ch);
    while(USART_GetFlagStatus(UART5, USART_FLAG_TXE) == RESET);
}

void UART5_SendString(uint8_t *str)
{
    while(*str != 0)
    {
        UART5_SendByte(*str);
        str++;
    }
}

void UART5_IRQHandler(void)
{
    uint8_t temp;
    static uint8_t state = 0;  // 状态机：0=等待帧头 1=已收AA 2=接收数据中

    if(USART_GetITStatus(UART5, USART_IT_RXNE) != RESET)
    {
        temp = USART_ReceiveData(UART5);  // 读取数据

        // ==========================================
        // 状态机：接收 AA BB 开头，FE FF 结尾（完整保存）
        // ==========================================
        switch(state)
        {
            // 0：等待第一个帧头 0xAA
            case 0:
                if(temp == 0xAA)
                {
                    UART5_RX_BUF[UART5_RX_CNT++] = temp;
                    state = 1;
                }
                break;

            // 1：等待第二个帧头 0xBB
            case 1:
                if(temp == 0xBB)
                {
                    UART5_RX_BUF[UART5_RX_CNT++] = temp;
                    state = 2;
                }
                else
                {
                    UART5_RX_CNT = 0;
                    state = 0;
                }
                break;

            // 2：接收数据 + 检测结尾 FE FF
            case 2:
                // 防止缓冲区溢出
                if(UART5_RX_CNT < 198)
                {
                    UART5_RX_BUF[UART5_RX_CNT++] = temp;
                }

                // 判断最后两个字节是不是 0xFE 0xFF
                if(UART5_RX_CNT >= 2)
                {
                    if( UART5_RX_BUF[UART5_RX_CNT-2] == 0xFE &&
                       UART5_RX_BUF[UART5_RX_CNT-1] == 0xFF )
                    {
                       UART5_RX_FLAG = 1;  // 帧接收完成
                        state = 0;           // 重置状态
                    }
                }
                break;

            default:
                state = 0;
               UART5_RX_CNT = 0;
                break;
        }
    }

    // ==========================================
    // 接收完成 → 原样回发数据
    // ==========================================
    if(UART5_RX_FLAG == 1)
    {
        // 把接收到的数据 原样发送出去
        for(uint16_t i=0; i<UART5_RX_CNT; i++)
        {
            UART5_SendByte(UART5_RX_BUF[i]);
        }

        // 清空接收
        UART5_RX_CNT = 0;
        UART5_RX_FLAG = 0;

        // 清空缓冲区
        for(uint16_t i=0; i<200; i++)
        {
            UART5_RX_BUF[i] = 0;
        }
    }
}

