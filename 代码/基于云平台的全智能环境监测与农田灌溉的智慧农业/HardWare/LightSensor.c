#include "LightSensor.h"

#define LIGHT_ADC                 ADC1
#define LIGHT_GPIO_PORT           GPIOA
#define LIGHT_GPIO_PIN            GPIO_Pin_1
#define LIGHT_ADC_CHANNEL         ADC_Channel_1
#define LIGHT_GPIO_RCC            RCC_AHB1Periph_GPIOA
#define LIGHT_ADC_RCC             RCC_APB2Periph_ADC1

#define LIGHT_SAMPLES             16U
#define LIGHT_TIMEOUT             120000U
#define LIGHT_IIR_DEN             4U

static uint16_t g_light_filtered = 0;
static uint8_t g_light_ready = 0;

static uint16_t Light_ADCReadOnce(void)
{
    uint32_t timeout = LIGHT_TIMEOUT;

    ADC_RegularChannelConfig(LIGHT_ADC, LIGHT_ADC_CHANNEL, 1, ADC_SampleTime_144Cycles);
    ADC_SoftwareStartConv(LIGHT_ADC);

    while (ADC_GetFlagStatus(LIGHT_ADC, ADC_FLAG_EOC) == RESET)
    {
        if (timeout-- == 0U)
        {
            return g_light_ready ? g_light_filtered : 0U;
        }
    }
    return ADC_GetConversionValue(LIGHT_ADC);
}

void LightSensor_Init(void)
{
    GPIO_InitTypeDef gpio;
    ADC_CommonInitTypeDef adc_common;
    ADC_InitTypeDef adc_init;

    RCC_AHB1PeriphClockCmd(LIGHT_GPIO_RCC, ENABLE);
    RCC_APB2PeriphClockCmd(LIGHT_ADC_RCC, ENABLE);

    gpio.GPIO_Pin = LIGHT_GPIO_PIN;
    gpio.GPIO_Mode = GPIO_Mode_AN;
    gpio.GPIO_PuPd = GPIO_PuPd_NOPULL;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(LIGHT_GPIO_PORT, &gpio);

    ADC_CommonStructInit(&adc_common);
    adc_common.ADC_Mode = ADC_Mode_Independent;
    adc_common.ADC_Prescaler = ADC_Prescaler_Div4;
    adc_common.ADC_DMAAccessMode = ADC_DMAAccessMode_Disabled;
    adc_common.ADC_TwoSamplingDelay = ADC_TwoSamplingDelay_5Cycles;
    ADC_CommonInit(&adc_common);

    ADC_StructInit(&adc_init);
    adc_init.ADC_Resolution = ADC_Resolution_12b;
    adc_init.ADC_ScanConvMode = DISABLE;
    adc_init.ADC_ContinuousConvMode = DISABLE;
    adc_init.ADC_ExternalTrigConvEdge = ADC_ExternalTrigConvEdge_None;
    adc_init.ADC_DataAlign = ADC_DataAlign_Right;
    adc_init.ADC_NbrOfConversion = 1;
    ADC_Init(LIGHT_ADC, &adc_init);
    ADC_Cmd(LIGHT_ADC, ENABLE);
}

uint16_t LightSensor_ReadRaw(void)
{
    uint32_t sum = 0;
    uint16_t i;

    /* Discard first sample after channel selection for stability. */
    (void)Light_ADCReadOnce();

    for (i = 0; i < LIGHT_SAMPLES; i++)
    {
        sum += Light_ADCReadOnce();
    }
    return (uint16_t)(sum / LIGHT_SAMPLES);
}

uint16_t LightSensor_ReadFiltered(void)
{
    uint16_t raw = LightSensor_ReadRaw();
    if (!g_light_ready)
    {
        g_light_filtered = raw;
        g_light_ready = 1U;
    }
    else
    {
        g_light_filtered = (uint16_t)(((uint32_t)g_light_filtered * (LIGHT_IIR_DEN - 1U) + raw) / LIGHT_IIR_DEN);
    }
    return g_light_filtered;
}

uint8_t LightSensor_RawToPercent(uint16_t raw)
{
    /* Typical LDR module: darker -> larger ADC raw. */
    if (raw >= 4095U) return 0U;
    return (uint8_t)((4095U - raw) * 100U / 4095U);
}
