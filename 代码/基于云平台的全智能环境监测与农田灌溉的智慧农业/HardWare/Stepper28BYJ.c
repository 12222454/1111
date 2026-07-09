#include "Stepper28BYJ.h"
#include "Delay.h"

/* ULN2003: IN1~IN4 高电平有效；接 28BYJ-48 四相 */
#define STP_GPIO_PORT          GPIOC
#define STP_GPIO_RCC           RCC_AHB1Periph_GPIOC
#define STP_IN1_PIN            GPIO_Pin_0
#define STP_IN2_PIN            GPIO_Pin_1
#define STP_IN3_PIN            GPIO_Pin_2
#define STP_IN4_PIN            GPIO_Pin_3
#define STP_ALL_PINS           (STP_IN1_PIN | STP_IN2_PIN | STP_IN3_PIN | STP_IN4_PIN)

/* 半步序列：bit0=IN1 … bit3=IN4；转向反了可把 Step 改成负或调换电机线序 */
static const uint8_t kHalfStep[8] = {
	0x01U, 0x03U, 0x02U, 0x06U, 0x04U, 0x0CU, 0x08U, 0x09U
};

static const uint16_t kPinNibble[4] = {
	STP_IN1_PIN, STP_IN2_PIN, STP_IN3_PIN, STP_IN4_PIN
};

static uint8_t s_phase;
static uint16_t s_step_delay_ms;

static void Stepper28BYJ_OutputNibble(uint8_t nibble)
{
	uint8_t i;

	for (i = 0U; i < 4U; i++)
	{
		GPIO_WriteBit(STP_GPIO_PORT, kPinNibble[i],
			((nibble >> i) & 1U) ? Bit_SET : Bit_RESET);
	}
}

void Stepper28BYJ_Init(void)
{
	GPIO_InitTypeDef gpio;

	s_phase = 0U;
	s_step_delay_ms = 2U;

	RCC_AHB1PeriphClockCmd(STP_GPIO_RCC, ENABLE);

	gpio.GPIO_Pin = STP_ALL_PINS;
	gpio.GPIO_Mode = GPIO_Mode_OUT;
	gpio.GPIO_OType = GPIO_OType_PP;
	gpio.GPIO_PuPd = GPIO_PuPd_NOPULL;
	gpio.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(STP_GPIO_PORT, &gpio);

	GPIO_ResetBits(STP_GPIO_PORT, STP_ALL_PINS);
}

void Stepper28BYJ_SetStepDelayMs(uint16_t ms)
{
	if (ms == 0U)
	{
		ms = 1U;
	}
	s_step_delay_ms = ms;
}

uint16_t Stepper28BYJ_GetStepDelayMs(void)
{
	return s_step_delay_ms;
}

void Stepper28BYJ_Step(int32_t steps)
{
	int32_t n;
	uint8_t forward;

	if (steps == 0)
	{
		return;
	}

	if (steps > 0)
	{
		n = steps;
		forward = 1U;
	}
	else
	{
		n = -steps;
		forward = 0U;
	}

	while (n > 0L)
	{
		if (forward)
		{
			s_phase = (uint8_t)((s_phase + 1U) & 7U);
		}
		else
		{
			s_phase = (uint8_t)((s_phase + 7U) & 7U);
		}
		Stepper28BYJ_OutputNibble(kHalfStep[s_phase]);
		Delay_ms((uint32_t)s_step_delay_ms);
		n--;
	}
}

void Stepper28BYJ_Relax(void)
{
	GPIO_ResetBits(STP_GPIO_PORT, STP_ALL_PINS);
}
