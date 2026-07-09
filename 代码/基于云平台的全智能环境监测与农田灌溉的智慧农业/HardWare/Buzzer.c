#include "Buzzer.h"

#define BUZZER_GPIO_PORT           GPIOB
#define BUZZER_GPIO_PIN            GPIO_Pin_13
#define BUZZER_GPIO_RCC            RCC_AHB1Periph_GPIOB

static uint8_t g_buzzer_state = 0U;

void Buzzer_Init(void)
{
    GPIO_InitTypeDef gpio;

    RCC_AHB1PeriphClockCmd(BUZZER_GPIO_RCC, ENABLE);

    gpio.GPIO_Pin = BUZZER_GPIO_PIN;
    gpio.GPIO_Mode = GPIO_Mode_OUT;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd = GPIO_PuPd_NOPULL;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(BUZZER_GPIO_PORT, &gpio);

    Buzzer_Set(0U);
}

void Buzzer_Set(uint8_t on)
{
    g_buzzer_state = on ? 1U : 0U;
    if (g_buzzer_state)
    {
        GPIO_SetBits(BUZZER_GPIO_PORT, BUZZER_GPIO_PIN);
    }
    else
    {
        GPIO_ResetBits(BUZZER_GPIO_PORT, BUZZER_GPIO_PIN);
    }
}

uint8_t Buzzer_GetState(void)
{
    return g_buzzer_state;
}
