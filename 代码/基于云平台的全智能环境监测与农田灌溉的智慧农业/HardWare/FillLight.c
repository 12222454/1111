#include "FillLight.h"

#define FILL_LIGHT_GPIO_PORT        GPIOB
#define FILL_LIGHT_GPIO_PIN         GPIO_Pin_14
#define FILL_LIGHT_GPIO_RCC         RCC_AHB1Periph_GPIOB

static uint8_t g_fill_light_state = 0U;

void FillLight_Init(void)
{
    GPIO_InitTypeDef gpio;

    RCC_AHB1PeriphClockCmd(FILL_LIGHT_GPIO_RCC, ENABLE);

    gpio.GPIO_Pin = FILL_LIGHT_GPIO_PIN;
    gpio.GPIO_Mode = GPIO_Mode_OUT;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd = GPIO_PuPd_NOPULL;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(FILL_LIGHT_GPIO_PORT, &gpio);

    FillLight_Set(0U);
}

void FillLight_Set(uint8_t on)
{
    g_fill_light_state = on ? 1U : 0U;
    if (g_fill_light_state)
    {
        GPIO_SetBits(FILL_LIGHT_GPIO_PORT, FILL_LIGHT_GPIO_PIN);
    }
    else
    {
        GPIO_ResetBits(FILL_LIGHT_GPIO_PORT, FILL_LIGHT_GPIO_PIN);
    }
}

uint8_t FillLight_GetState(void)
{
    return g_fill_light_state;
}
