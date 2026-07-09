#include "TDSSensor.h"

#define TDS_ADC                      ADC1
#define TDS_ADC_RCC                  RCC_APB2Periph_ADC1
#define TDS_GPIO_PORT                GPIOA
#define TDS_GPIO_RCC                 RCC_AHB1Periph_GPIOA

/* TDS AO -> PA6 (ADC1_CH6) */
#define TDS_PIN                      GPIO_Pin_6
#define TDS_ADC_CHANNEL              ADC_Channel_6

#define TDS_OVERSAMPLE_COUNT         32U
#define TDS_FILTER_DEN               6U

#define TDS_ADC_VREF                 3.3f
#define TDS_ADC_FULL_SCALE           4095.0f

static uint16_t g_tds_filtered = 0;
static uint8_t g_tds_ready = 0;

static uint16_t TDSSensor_ReadADCChannel(uint8_t channel)
{
	uint32_t sum = 0;
	uint16_t min_v = 0xFFFF;
	uint16_t max_v = 0;
	uint16_t i;

	for (i = 0; i < TDS_OVERSAMPLE_COUNT; i++)
	{
		uint16_t sample;
		uint32_t timeout = 100000;

		ADC_RegularChannelConfig(TDS_ADC, channel, 1, ADC_SampleTime_144Cycles);
		ADC_SoftwareStartConv(TDS_ADC);

		while (ADC_GetFlagStatus(TDS_ADC, ADC_FLAG_EOC) == RESET)
		{
			if (timeout-- == 0)
			{
				return g_tds_ready ? g_tds_filtered : 0;
			}
		}

		sample = ADC_GetConversionValue(TDS_ADC);
		sum += sample;
		if (sample < min_v) min_v = sample;
		if (sample > max_v) max_v = sample;
	}

	sum -= min_v;
	sum -= max_v;
	return (uint16_t)(sum / (TDS_OVERSAMPLE_COUNT - 2U));
}

void TDSSensor_Init(void)
{
	GPIO_InitTypeDef gpio;

	RCC_AHB1PeriphClockCmd(TDS_GPIO_RCC, ENABLE);
	RCC_APB2PeriphClockCmd(TDS_ADC_RCC, ENABLE);

	gpio.GPIO_Pin = TDS_PIN;
	gpio.GPIO_Mode = GPIO_Mode_AN;
	gpio.GPIO_PuPd = GPIO_PuPd_NOPULL;
	GPIO_Init(TDS_GPIO_PORT, &gpio);
}

uint16_t TDSSensor_ReadRaw(void)
{
	return TDSSensor_ReadADCChannel(TDS_ADC_CHANNEL);
}

uint16_t TDSSensor_ReadFiltered(void)
{
	uint16_t raw = TDSSensor_ReadRaw();

	if (!g_tds_ready)
	{
		g_tds_filtered = raw;
		g_tds_ready = 1;
	}
	else
	{
		g_tds_filtered = (uint16_t)(((uint32_t)g_tds_filtered * (TDS_FILTER_DEN - 1U) + raw) / TDS_FILTER_DEN);
	}

	return g_tds_filtered;
}

uint16_t TDSSensor_RawToPPM(uint16_t raw, float temp_c)
{
	float v;
	float comp_v;
	float tds;

	v = ((float)raw * TDS_ADC_VREF) / TDS_ADC_FULL_SCALE;
	comp_v = v / (1.0f + 0.02f * (temp_c - 25.0f));

	/* Common TDS cubic fit */
	tds = (133.42f * comp_v * comp_v * comp_v
		- 255.86f * comp_v * comp_v
		+ 857.39f * comp_v) * 0.5f;

	if (tds < 0.0f) tds = 0.0f;
	if (tds > 2000.0f) tds = 2000.0f;
	return (uint16_t)tds;
}
