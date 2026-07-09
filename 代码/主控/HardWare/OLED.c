#include "OLED.h"
#include "OLED_Font.h"
#include "Delay.h"

#define OLED_SCL_PIN         GPIO_Pin_8
#define OLED_SDA_PIN         GPIO_Pin_9
#define OLED_GPIO_PORT       GPIOB
#define OLED_GPIO_RCC        RCC_AHB1Periph_GPIOB

#define OLED_I2C_ADDR0_WRITE 0x78  /* 0x3C << 1 */
#define OLED_I2C_ADDR1_WRITE 0x7A  /* 0x3D << 1 */

#define OLED_SCL(x) GPIO_WriteBit(OLED_GPIO_PORT, OLED_SCL_PIN, (BitAction)(x))
#define OLED_SDA(x) GPIO_WriteBit(OLED_GPIO_PORT, OLED_SDA_PIN, (BitAction)(x))

static void OLED_GPIO_Init(void)
{
	GPIO_InitTypeDef gpio;

	RCC_AHB1PeriphClockCmd(OLED_GPIO_RCC, ENABLE);

	gpio.GPIO_Pin = OLED_SCL_PIN | OLED_SDA_PIN;
	gpio.GPIO_Mode = GPIO_Mode_OUT;
	/* Bit-banged I2C should use open-drain with pull-up for bus compatibility */
	gpio.GPIO_OType = GPIO_OType_OD;
	gpio.GPIO_PuPd = GPIO_PuPd_UP;
	gpio.GPIO_Speed = GPIO_Speed_25MHz;
	GPIO_Init(OLED_GPIO_PORT, &gpio);

	OLED_SCL(1);
	OLED_SDA(1);
}

static void OLED_I2C_Start(void)
{
	OLED_SDA(1);
	OLED_SCL(1);
	Delay_us(4);
	OLED_SDA(0);
	Delay_us(4);
	OLED_SCL(0);
}

static void OLED_I2C_Stop(void)
{
	OLED_SDA(0);
	OLED_SCL(1);
	Delay_us(4);
	OLED_SDA(1);
	Delay_us(4);
}

static void OLED_I2C_WriteByte(uint8_t data)
{
	uint8_t i;

	for (i = 0; i < 8; i++)
	{
		OLED_SDA((data & 0x80) ? 1 : 0);
		Delay_us(2);
		OLED_SCL(1);
		Delay_us(4);
		OLED_SCL(0);
		Delay_us(2);
		data <<= 1;
	}

	/* Skip ACK read for simplified write-only OLED usage */
	OLED_SDA(1);
	OLED_SCL(1);
	Delay_us(4);
	OLED_SCL(0);
}

static void OLED_WriteCmd(uint8_t cmd)
{
	OLED_I2C_Start();
	OLED_I2C_WriteByte(OLED_I2C_ADDR0_WRITE);
	OLED_I2C_WriteByte(0x00);
	OLED_I2C_WriteByte(cmd);
	OLED_I2C_Stop();

	/* Try the other common SSD1306 address too (0x3D) for compatibility. */
	OLED_I2C_Start();
	OLED_I2C_WriteByte(OLED_I2C_ADDR1_WRITE);
	OLED_I2C_WriteByte(0x00);
	OLED_I2C_WriteByte(cmd);
	OLED_I2C_Stop();
}

static void OLED_WriteData(uint8_t data)
{
	OLED_I2C_Start();
	OLED_I2C_WriteByte(OLED_I2C_ADDR0_WRITE);
	OLED_I2C_WriteByte(0x40);
	OLED_I2C_WriteByte(data);
	OLED_I2C_Stop();

	OLED_I2C_Start();
	OLED_I2C_WriteByte(OLED_I2C_ADDR1_WRITE);
	OLED_I2C_WriteByte(0x40);
	OLED_I2C_WriteByte(data);
	OLED_I2C_Stop();
}

static uint8_t OLED_MapAscii(char ch)
{
	if (ch >= 'a' && ch <= 'z')
	{
		ch = (char)(ch - 'a' + 'A');
	}

	if (ch >= ' ' && ch <= 'Z')
	{
		return (uint8_t)(ch - ' ');
	}

	/* Keep old font table but avoid showing too many '?' */
	switch (ch)
	{
		case '[':
		case ']':
			return (uint8_t)('I' - ' ');
		case '\\':
		case '/':
			return (uint8_t)('/' - ' ');
		case '_':
		case '-':
			return (uint8_t)('-' - ' ');
		default:
			return (uint8_t)('?' - ' ');
	}
}

void OLED_SetCursor(uint8_t page, uint8_t x)
{
	OLED_WriteCmd(0xB0 + page);
	OLED_WriteCmd(((x >> 4) & 0x0F) | 0x10);
	OLED_WriteCmd(x & 0x0F);
}

void OLED_Clear(void)
{
	uint8_t page;
	uint8_t col;

	for (page = 0; page < 8; page++)
	{
		OLED_SetCursor(page, 0);
		for (col = 0; col < 128; col++)
		{
			OLED_WriteData(0x00);
		}
	}
}

void OLED_ShowChar(uint8_t Line, uint8_t Col, char ch)
{
	uint8_t i;
	uint8_t page;
	uint8_t x;
	uint8_t index;

	if (Line < 1 || Line > 4 || Col < 1 || Col > 16)
	{
		return;
	}
	page = (Line - 1) * 2;
	x = (Col - 1) * 8;
	index = OLED_MapAscii(ch);

	OLED_SetCursor(page, x);
	for (i = 0; i < 8; i++)
	{
		OLED_WriteData(F8X16[index][i]);
	}

	OLED_SetCursor(page + 1, x);
	for (i = 0; i < 8; i++)
	{
		OLED_WriteData(F8X16[index][i + 8]);
	}
}

void OLED_ShowChinese(uint8_t Line, uint8_t Col, uint8_t index)
{
	uint8_t i;
	uint8_t page;
	uint8_t x;

	/* 16x16 Chinese glyph, occupies 2 text lines and 2 ASCII columns */
	if (Line < 1 || Line > 3 || Col < 1 || Col > 8)
	{
		return;
	}
	if (index >= HZ16x16_Count)
	{
		return;
	}

	page = (Line - 1) * 2;
	x = (Col - 1) * 16;

	OLED_SetCursor(page, x);
	for (i = 0; i < 16; i++)
	{
		OLED_WriteData(HZ16x16[index][i]);
	}

	OLED_SetCursor(page + 1, x);
	for (i = 0; i < 16; i++)
	{
		OLED_WriteData(HZ16x16[index][i + 16]);
	}
}

void OLED_ShowChineseString(uint8_t Line, uint8_t Col, const uint8_t *indices, uint8_t count)
{
	uint8_t i;

	for (i = 0; i < count && Col <= 8; i++)
	{
		OLED_ShowChinese(Line, Col, indices[i]);
		Col++;
	}
}

void OLED_ShowChineseText(uint8_t Line, uint8_t Col, const OLED_CN_Char *text, uint8_t count)
{
	uint8_t i;

	for (i = 0; i < count && Col <= 8; i++)
	{
		OLED_ShowChinese(Line, Col, (uint8_t)text[i]);
		Col++;
	}
}

void OLED_ShowString(uint8_t Line, uint8_t Col, const char *str)
{
	while (*str != '\0' && Col <= 16)
	{
		OLED_ShowChar(Line, Col, *str);
		Col++;
		str++;
	}
}

static uint32_t OLED_Pow(uint32_t x, uint8_t y)
{
	uint32_t result = 1;

	while (y--)
	{
		result *= x;
	}
	return result;
}

void OLED_ShowNum(uint8_t Line, uint8_t Col, uint32_t num, uint8_t len)
{
	uint8_t i;

	for (i = 0; i < len; i++)
	{
		uint32_t divisor = OLED_Pow(10, len - i - 1);
		uint8_t digit = (uint8_t)((num / divisor) % 10);
		OLED_ShowChar(Line, Col + i, (char)('0' + digit));
	}
}

void OLED_Init(void)
{
	Delay_ms(100);
	OLED_GPIO_Init();
	Delay_ms(20);

	OLED_WriteCmd(0xAE);
	OLED_WriteCmd(0xD5);
	OLED_WriteCmd(0x80);
	OLED_WriteCmd(0xA8);
	OLED_WriteCmd(0x3F);
	OLED_WriteCmd(0xD3);
	OLED_WriteCmd(0x00);
	OLED_WriteCmd(0x40);
	OLED_WriteCmd(0xA1);
	OLED_WriteCmd(0xC8);
	OLED_WriteCmd(0xDA);
	OLED_WriteCmd(0x12);
	OLED_WriteCmd(0x81);
	OLED_WriteCmd(0xCF);
	OLED_WriteCmd(0xD9);
	OLED_WriteCmd(0xF1);
	OLED_WriteCmd(0xDB);
	OLED_WriteCmd(0x30);
	OLED_WriteCmd(0xA4);
	OLED_WriteCmd(0xA6);
	OLED_WriteCmd(0x8D);
	OLED_WriteCmd(0x14);
	OLED_WriteCmd(0xAF);

	OLED_Clear();
}
