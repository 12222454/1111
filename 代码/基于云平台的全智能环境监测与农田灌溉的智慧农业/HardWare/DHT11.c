#include "DHT11.h"
#include "delay.h"

#define DHT11_PORT GPIOA
/* DHT11 data line on PA3 */
#define DHT11_PIN  GPIO_Pin_3
#define DHT11_RCC  RCC_AHB1Periph_GPIOA

#define DHT11_RESP_TIMEOUT_US   200U
#define DHT11_BIT_TIMEOUT_US    120U

static void DHT11_SetOutput(void)
{
	GPIO_InitTypeDef gpio;

	gpio.GPIO_Pin = DHT11_PIN;
	gpio.GPIO_Mode = GPIO_Mode_OUT;
	gpio.GPIO_OType = GPIO_OType_OD;
	gpio.GPIO_PuPd = GPIO_PuPd_UP;
	gpio.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(DHT11_PORT, &gpio);
}

static void DHT11_SetInput(void)
{
	GPIO_InitTypeDef gpio;

	gpio.GPIO_Pin = DHT11_PIN;
	gpio.GPIO_Mode = GPIO_Mode_IN;
	gpio.GPIO_PuPd = GPIO_PuPd_UP;
	gpio.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(DHT11_PORT, &gpio);
}

static uint8_t DHT11_WaitLevel(BitAction level, uint32_t timeout_us)
{
	while (GPIO_ReadInputDataBit(DHT11_PORT, DHT11_PIN) == level)
	{
		if (timeout_us == 0)
		{
			return 1;
		}
		Delay_us(1);
		timeout_us--;
	}
	return 0;
}

static uint8_t DHT11_ReadByte(void)
{
	uint8_t i;
	uint8_t data = 0;

	for (i = 0; i < 8; i++)
	{
		if (DHT11_WaitLevel(Bit_SET, DHT11_BIT_TIMEOUT_US) != 0) /* wait previous high end */
		{
			return 0;
		}
		if (DHT11_WaitLevel(Bit_RESET, DHT11_BIT_TIMEOUT_US) != 0) /* wait bit high start */
		{
			return 0;
		}

		/* After ~30us: high means '1', low means '0' */
		Delay_us(30);
		data <<= 1;
		if (GPIO_ReadInputDataBit(DHT11_PORT, DHT11_PIN) == Bit_SET)
		{
			data |= 0x01;
		}
	}

	return data;
}

void DHT11_Init(void)
{
	RCC_AHB1PeriphClockCmd(DHT11_RCC, ENABLE);
	DHT11_SetOutput();
	GPIO_SetBits(DHT11_PORT, DHT11_PIN);
}

uint8_t DHT11_Read(uint8_t *humi, uint8_t *temp)
{
	uint8_t i;
	uint8_t buf[5] = {0};

	/* Host start signal */
	DHT11_SetOutput();
	GPIO_ResetBits(DHT11_PORT, DHT11_PIN);
	Delay_ms(20);
	GPIO_SetBits(DHT11_PORT, DHT11_PIN);
	Delay_us(30);

	/* Switch to input and wait DHT11 response */
	DHT11_SetInput();
	Delay_us(2);
	if (DHT11_WaitLevel(Bit_SET, DHT11_RESP_TIMEOUT_US) != 0)   /* wait response low */
	{
		return 1;
	}
	if (DHT11_WaitLevel(Bit_RESET, DHT11_RESP_TIMEOUT_US) != 0) /* wait response high */
	{
		return 2;
	}
	if (DHT11_WaitLevel(Bit_SET, DHT11_RESP_TIMEOUT_US) != 0)   /* wait data start low */
	{
		return 3;
	}

	for (i = 0; i < 5; i++)
	{
		buf[i] = DHT11_ReadByte();
	}

	/* restore idle output-high */
	DHT11_SetOutput();
	GPIO_SetBits(DHT11_PORT, DHT11_PIN);

	if ((uint8_t)(buf[0] + buf[1] + buf[2] + buf[3]) != buf[4])
	{
		return 4;
	}

	*humi = buf[0];
	*temp = buf[2];
	return 0;
}

uint8_t DHT11_read(uint8_t *humi, uint8_t *temp)
{
	return DHT11_Read(humi, temp);
}
