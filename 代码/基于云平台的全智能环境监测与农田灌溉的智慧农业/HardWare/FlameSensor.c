#include "FlameSensor.h"
#include "delay.h"

#define FLAME_ADC                  ADC1
#define FLAME_GPIO_PORT            GPIOA
#define FLAME_GPIO_PIN             GPIO_Pin_4
#define FLAME_ADC_CHANNEL          ADC_Channel_4
#define FLAME_GPIO_RCC             RCC_AHB1Periph_GPIOA
#define FLAME_ADC_RCC              RCC_APB2Periph_ADC1

#define FLAME_SAMPLES              16U
#define FLAME_TIMEOUT              120000U
#define FLAME_IIR_DEN              6U
#define FLAME_BASELINE_SAMPLES     20U

static uint16_t g_flame_filtered = 0;
static uint8_t g_flame_ready = 0;
static uint16_t g_flame_baseline = 3000U;

static uint16_t Flame_ADCReadOnce(void)
{
    uint32_t timeout = FLAME_TIMEOUT;

    ADC_RegularChannelConfig(FLAME_ADC, FLAME_ADC_CHANNEL, 1, ADC_SampleTime_144Cycles);
    ADC_SoftwareStartConv(FLAME_ADC);
    while (ADC_GetFlagStatus(FLAME_ADC, ADC_FLAG_EOC) == RESET)
    {
        if (timeout-- == 0U)
        {
            return g_flame_ready ? g_flame_filtered : 0U;
        }
    }
    return ADC_GetConversionValue(FLAME_ADC);
}

void FlameSensor_Init(void)
{
    GPIO_InitTypeDef gpio;
    ADC_CommonInitTypeDef adc_common;
    ADC_InitTypeDef adc_init;

    RCC_AHB1PeriphClockCmd(FLAME_GPIO_RCC, ENABLE);
    RCC_APB2PeriphClockCmd(FLAME_ADC_RCC, ENABLE);

    gpio.GPIO_Pin = FLAME_GPIO_PIN;
    gpio.GPIO_Mode = GPIO_Mode_AN;
    gpio.GPIO_PuPd = GPIO_PuPd_NOPULL;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(FLAME_GPIO_PORT, &gpio);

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
    ADC_Init(FLAME_ADC, &adc_init);
    ADC_Cmd(FLAME_ADC, ENABLE);

    FlameSensor_RecalibrateBaseline();
}

void FlameSensor_RecalibrateBaseline(void)
{
    uint32_t sum = 0;
    uint16_t i;

    (void)Flame_ADCReadOnce();
    for (i = 0; i < FLAME_BASELINE_SAMPLES; i++)
    {
        sum += Flame_ADCReadOnce();
        Delay_ms(5);
    }
    g_flame_baseline = (uint16_t)(sum / FLAME_BASELINE_SAMPLES);
    g_flame_filtered = g_flame_baseline;
    g_flame_ready = 1U;
}

uint16_t FlameSensor_ReadRaw(void)
{
    uint32_t sum = 0;
    uint16_t i;

    (void)Flame_ADCReadOnce();
    for (i = 0; i < FLAME_SAMPLES; i++)
    {
        sum += Flame_ADCReadOnce();
    }
    return (uint16_t)(sum / FLAME_SAMPLES);
}

uint16_t FlameSensor_ReadFiltered(void)
{
    uint16_t raw = FlameSensor_ReadRaw();
    if (!g_flame_ready)
    {
        g_flame_filtered = raw;
        g_flame_ready = 1U;
    }
    else
    {
        g_flame_filtered = (uint16_t)(((uint32_t)g_flame_filtered * (FLAME_IIR_DEN - 1U) + raw) / FLAME_IIR_DEN);
    }
    return g_flame_filtered;
}

uint8_t FlameSensor_ToPercent(uint16_t raw)
{
    int32_t delta;
    int32_t scaled;

    /* Typical flame sensor AO drops when flame gets stronger. */
    if (raw >= g_flame_baseline)
    {
        return 0U;
    }

    delta = (int32_t)g_flame_baseline - (int32_t)raw;
    scaled = (delta * 100) / 1500;
    if (scaled > 100) scaled = 100;
    return (uint8_t)scaled;
}
