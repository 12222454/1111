#include "HeaterHumidifier.h"

#define HH_GPIO_PORT               GPIOC
#define HH_GPIO_RCC                RCC_AHB1Periph_GPIOC
#define HEATER_GPIO_PIN            GPIO_Pin_4
#define HUMIDIFIER_GPIO_PIN        GPIO_Pin_5

static uint8_t g_heater_on;
static uint8_t g_humid_on;

void HeaterHumidifier_Init(void)
{
	GPIO_InitTypeDef gpio;

	RCC_AHB1PeriphClockCmd(HH_GPIO_RCC, ENABLE);

	gpio.GPIO_Pin = HEATER_GPIO_PIN | HUMIDIFIER_GPIO_PIN;
	gpio.GPIO_Mode = GPIO_Mode_OUT;
	gpio.GPIO_OType = GPIO_OType_PP;
	gpio.GPIO_PuPd = GPIO_PuPd_NOPULL;
	gpio.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(HH_GPIO_PORT, &gpio);

	Heater_Set(0U);
	Humidifier_Set(0U);
}

void Heater_Set(uint8_t on)
{
	/* 加热片模块为低电平导通：开加热=引脚拉低，关加热=引脚拉高 */
	g_heater_on = on ? 1U : 0U;
	if (g_heater_on)
	{
		GPIO_ResetBits(HH_GPIO_PORT, HEATER_GPIO_PIN);
	}
	else
	{
		GPIO_SetBits(HH_GPIO_PORT, HEATER_GPIO_PIN);
	}
}

void Humidifier_Set(uint8_t on)
{
	g_humid_on = on ? 1U : 0U;
	if (g_humid_on)
	{
		GPIO_SetBits(HH_GPIO_PORT, HUMIDIFIER_GPIO_PIN);
	}
	else
	{
		GPIO_ResetBits(HH_GPIO_PORT, HUMIDIFIER_GPIO_PIN);
	}
}

uint8_t Heater_GetState(void)
{
	return g_heater_on;
}

uint8_t Humidifier_GetState(void)
{
	return g_humid_on;
}
