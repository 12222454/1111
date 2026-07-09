#include "Fan.h"

#define FAN_GPIO_PORT              GPIOB
#define FAN_GPIO_PIN               GPIO_Pin_12
#define FAN_GPIO_RCC               RCC_AHB1Periph_GPIOB

static uint8_t g_fan_state = 0U;

static void Fan_PinAsInputHiZ(void)
{
    GPIO_InitTypeDef gpio;

    gpio.GPIO_Pin = FAN_GPIO_PIN;
    gpio.GPIO_Mode = GPIO_Mode_IN;
    gpio.GPIO_PuPd = GPIO_PuPd_NOPULL;
    gpio.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(FAN_GPIO_PORT, &gpio);
}

static void Fan_PinAsOutputLow(void)
{
    GPIO_InitTypeDef gpio;

    gpio.GPIO_Pin = FAN_GPIO_PIN;
    gpio.GPIO_Mode = GPIO_Mode_OUT;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd = GPIO_PuPd_NOPULL;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(FAN_GPIO_PORT, &gpio);
    GPIO_ResetBits(FAN_GPIO_PORT, FAN_GPIO_PIN);
}

void Fan_Init(void)
{
    RCC_AHB1PeriphClockCmd(FAN_GPIO_RCC, ENABLE);

    Fan_Set(0U);
}

void Fan_Set(uint8_t on)
{
    g_fan_state = on ? 1U : 0U;
    if (g_fan_state)
    {
        /* Active-low control: drive low to turn fan ON */
        Fan_PinAsOutputLow();
    }
    else
    {
        /* Release pin (Hi-Z), let module side pull-up to 5V */
        Fan_PinAsInputHiZ();
    }
}

uint8_t Fan_GetState(void)
{
    return g_fan_state;
}
