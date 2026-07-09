#include "SmokeSensor.h"
#include "delay.h"

#define SMOKE_ADC                  ADC1
#define SMOKE_GPIO_PORT            GPIOA
#define SMOKE_GPIO_PIN             GPIO_Pin_5
#define SMOKE_ADC_CHANNEL          ADC_Channel_5
#define SMOKE_GPIO_RCC             RCC_AHB1Periph_GPIOA
#define SMOKE_ADC_RCC              RCC_APB2Periph_ADC1

#define SMOKE_SAMPLES              16U
#define SMOKE_TIMEOUT              120000U
#define SMOKE_IIR_DEN              5U
#define SMOKE_BASELINE_SAMPLES     20U

static uint16_t g_smoke_filtered = 0;
static uint8_t g_smoke_ready = 0;
static uint16_t g_smoke_baseline = 1200U;

static uint16_t Smoke_ADCReadOnce(void)
{
    uint32_t timeout = SMOKE_TIMEOUT;

    ADC_RegularChannelConfig(SMOKE_ADC, SMOKE_ADC_CHANNEL, 1, ADC_SampleTime_144Cycles);
    ADC_SoftwareStartConv(SMOKE_ADC);
    while (ADC_GetFlagStatus(SMOKE_ADC, ADC_FLAG_EOC) == RESET)
    {
        if (timeout-- == 0U)
        {
            return g_smoke_ready ? g_smoke_filtered : 0U;
        }
    }
    return ADC_GetConversionValue(SMOKE_ADC);
}

void SmokeSensor_Init(void)
{
    GPIO_InitTypeDef gpio;
    ADC_CommonInitTypeDef adc_common;
    ADC_InitTypeDef adc_init;

    RCC_AHB1PeriphClockCmd(SMOKE_GPIO_RCC, ENABLE);
    RCC_APB2PeriphClockCmd(SMOKE_ADC_RCC, ENABLE);

    gpio.GPIO_Pin = SMOKE_GPIO_PIN;
    gpio.GPIO_Mode = GPIO_Mode_AN;
    gpio.GPIO_PuPd = GPIO_PuPd_NOPULL;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(SMOKE_GPIO_PORT, &gpio);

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
    ADC_Init(SMOKE_ADC, &adc_init);
    ADC_Cmd(SMOKE_ADC, ENABLE);

    SmokeSensor_RecalibrateBaseline();
}

void SmokeSensor_RecalibrateBaseline(void)
{
    uint32_t sum = 0;
    uint16_t i;

    (void)Smoke_ADCReadOnce();
    for (i = 0; i < SMOKE_BASELINE_SAMPLES; i++)
    {
        sum += Smoke_ADCReadOnce();
        Delay_ms(5);
    }
    g_smoke_baseline = (uint16_t)(sum / SMOKE_BASELINE_SAMPLES);
    g_smoke_filtered = g_smoke_baseline;
    g_smoke_ready = 1U;
}

uint16_t SmokeSensor_ReadRaw(void)
{
    uint32_t sum = 0;
    uint16_t i;

    (void)Smoke_ADCReadOnce();
    for (i = 0; i < SMOKE_SAMPLES; i++)
    {
        sum += Smoke_ADCReadOnce();
    }
    return (uint16_t)(sum / SMOKE_SAMPLES);
}

uint16_t SmokeSensor_ReadFiltered(void)
{
    uint16_t raw = SmokeSensor_ReadRaw();
    if (!g_smoke_ready)
    {
        g_smoke_filtered = raw;
        g_smoke_ready = 1U;
    }
    else
    {
        g_smoke_filtered = (uint16_t)(((uint32_t)g_smoke_filtered * (SMOKE_IIR_DEN - 1U) + raw) / SMOKE_IIR_DEN);
    }
    return g_smoke_filtered;
}

uint8_t SmokeSensor_ToPercent(uint16_t raw)
{
    int32_t delta;
    int32_t scaled;

    delta = (int32_t)raw - (int32_t)g_smoke_baseline;
    if (delta <= 0)
    {
        return 0U;
    }

    /* 1200 raw above baseline -> near 100% */
    scaled = (delta * 100) / 1200;
    if (scaled > 100) scaled = 100;
    return (uint8_t)scaled;
}
