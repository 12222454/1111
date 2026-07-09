#include "delay.h"

static u32 fac_us = 0;

void Delay_Init(void)
{
    SysTick_CLKSourceConfig(SysTick_CLKSource_HCLK_Div8);
    fac_us = SystemCoreClock / 8000000;
}

void Delay_us(u32 us)
{
    u32 temp;
    SysTick->LOAD = us * fac_us;
    SysTick->VAL = 0x00;
    SysTick->CTRL |= 1 << 0;

    do
    {
        temp = SysTick->CTRL;
    } while((temp & 0x01) && !(temp & (1 << 16)));

    SysTick->CTRL &= ~(1 << 0);
    SysTick->VAL = 0x00;
}

void Delay_ms(u32 ms)
{
    while(ms--)
    {
        Delay_us(1000);
    }
}
