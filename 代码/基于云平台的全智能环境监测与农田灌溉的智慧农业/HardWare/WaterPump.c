#include "WaterPump.h"
#include "PumpConfig.h"

/* 泵 0/1 在 PB，泵 2（灌溉）在 PC6；有效电平见 PumpConfig.h */
#define PUMP_GPIO_RCC_PB           RCC_AHB1Periph_GPIOB
#define PUMP_GPIO_RCC_PC           RCC_AHB1Periph_GPIOC

#define PUMP0_GPIO_PORT            GPIOB
#define PUMP0_GPIO_PIN             GPIO_Pin_1
#define PUMP1_GPIO_PORT            GPIOB
#define PUMP1_GPIO_PIN             GPIO_Pin_15
#define PUMP2_GPIO_PORT            GPIOC
#define PUMP2_GPIO_PIN             GPIO_Pin_6

static uint8_t g_pump_on[WATER_PUMP_COUNT];

static void WaterPump_WritePin(uint8_t pump_index, uint8_t on)
{
	GPIO_TypeDef *port;
	uint16_t pin;

	switch (pump_index)
	{
		case 0U:
			port = PUMP0_GPIO_PORT;
			pin = PUMP0_GPIO_PIN;
			break;
		case 1U:
			port = PUMP1_GPIO_PORT;
			pin = PUMP1_GPIO_PIN;
			break;
		case 2U:
			port = PUMP2_GPIO_PORT;
			pin = PUMP2_GPIO_PIN;
			break;
		default:
			return;
	}

	if (on)
	{
		GPIO_SetBits(port, pin);
	}
	else
	{
		GPIO_ResetBits(port, pin);
	}
}

void WaterPump_Init(void)
{
	GPIO_InitTypeDef gpio;

	RCC_AHB1PeriphClockCmd(PUMP_GPIO_RCC_PB | PUMP_GPIO_RCC_PC, ENABLE);

	gpio.GPIO_Pin = PUMP0_GPIO_PIN | PUMP1_GPIO_PIN;
	gpio.GPIO_Mode = GPIO_Mode_OUT;
	gpio.GPIO_OType = GPIO_OType_PP;
	gpio.GPIO_PuPd = GPIO_PuPd_NOPULL;
	gpio.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(PUMP0_GPIO_PORT, &gpio);

	gpio.GPIO_Pin = PUMP2_GPIO_PIN;
	GPIO_Init(PUMP2_GPIO_PORT, &gpio);

	WaterPump_Set(0U, 0U);
	WaterPump_Set(1U, 0U);
	WaterPump_Set(2U, 0U);
}

void WaterPump_Set(uint8_t pump_index, uint8_t on)
{
	if (pump_index >= WATER_PUMP_COUNT)
	{
		return;
	}

	g_pump_on[pump_index] = on ? 1U : 0U;
	WaterPump_WritePin(pump_index, g_pump_on[pump_index]);
}

uint8_t WaterPump_GetState(uint8_t pump_index)
{
	if (pump_index >= WATER_PUMP_COUNT)
	{
		return 0U;
	}
	return g_pump_on[pump_index];
}
