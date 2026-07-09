#include "RainSensor.h"
#include "delay.h"

#define RAIN_ADC                   ADC1
#define RAIN_AO_GPIO_PORT          GPIOA
#define RAIN_AO_GPIO_PIN           GPIO_Pin_2
#define RAIN_AO_ADC_CHANNEL        ADC_Channel_2
#define RAIN_AO_GPIO_RCC           RCC_AHB1Periph_GPIOA
#define RAIN_ADC_RCC               RCC_APB2Periph_ADC1

#define RAIN_DO_GPIO_PORT          GPIOB
#define RAIN_DO_GPIO_PIN           GPIO_Pin_0
#define RAIN_DO_GPIO_RCC           RCC_AHB1Periph_GPIOB

#define RAIN_SAMPLES               16U
#define RAIN_TIMEOUT               120000U
#define RAIN_IIR_DEN               5U
#define RAIN_WET_ON_TH             2500U
#define RAIN_WET_OFF_TH            2800U

static uint16_t g_rain_filtered = 0;
static uint8_t g_rain_ready = 0;
static uint8_t g_rain_state = 0;

static uint16_t Rain_ADCReadOnce(void)
{
    uint32_t timeout = RAIN_TIMEOUT;

    ADC_RegularChannelConfig(RAIN_ADC, RAIN_AO_ADC_CHANNEL, 1, ADC_SampleTime_144Cycles);
    ADC_SoftwareStartConv(RAIN_ADC);
    while (ADC_GetFlagStatus(RAIN_ADC, ADC_FLAG_EOC) == RESET)
    {
        if (timeout-- == 0U)
        {
            return g_rain_ready ? g_rain_filtered : 0U;
        }
    }
    return ADC_GetConversionValue(RAIN_ADC);
}

void RainSensor_Init(void)
{
    GPIO_InitTypeDef gpio;
    ADC_CommonInitTypeDef adc_common;
    ADC_InitTypeDef adc_init;

    RCC_AHB1PeriphClockCmd(RAIN_AO_GPIO_RCC, ENABLE);
    RCC_AHB1PeriphClockCmd(RAIN_DO_GPIO_RCC, ENABLE);
    RCC_APB2PeriphClockCmd(RAIN_ADC_RCC, ENABLE);

    gpio.GPIO_Pin = RAIN_AO_GPIO_PIN;
    gpio.GPIO_Mode = GPIO_Mode_AN;
    gpio.GPIO_PuPd = GPIO_PuPd_NOPULL;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(RAIN_AO_GPIO_PORT, &gpio);

    gpio.GPIO_Pin = RAIN_DO_GPIO_PIN;
    gpio.GPIO_Mode = GPIO_Mode_IN;
    gpio.GPIO_PuPd = GPIO_PuPd_NOPULL;
    gpio.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(RAIN_DO_GPIO_PORT, &gpio);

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
    ADC_Init(RAIN_ADC, &adc_init);
    ADC_Cmd(RAIN_ADC, ENABLE);
}

uint8_t RainSensor_ReadDO(void)
{
    return GPIO_ReadInputDataBit(RAIN_DO_GPIO_PORT, RAIN_DO_GPIO_PIN) ? 1U : 0U;
}

uint16_t RainSensor_ReadRawAO(void)
{
    uint32_t sum = 0;
    uint16_t i;

    (void)Rain_ADCReadOnce();
    for (i = 0; i < RAIN_SAMPLES; i++)
    {
        sum += Rain_ADCReadOnce();
    }
    return (uint16_t)(sum / RAIN_SAMPLES);
}

uint16_t RainSensor_ReadFilteredAO(void)
{
    uint16_t raw = RainSensor_ReadRawAO();
    if (!g_rain_ready)
    {
        g_rain_filtered = raw;
        g_rain_ready = 1U;
    }
    else
    {
        g_rain_filtered = (uint16_t)(((uint32_t)g_rain_filtered * (RAIN_IIR_DEN - 1U) + raw) / RAIN_IIR_DEN);
    }
    return g_rain_filtered;
}

uint8_t RainSensor_IsRainingByAO(void)
{
    uint16_t ao = g_rain_ready ? g_rain_filtered : RainSensor_ReadFilteredAO();
    if (ao <= RAIN_WET_ON_TH)
    {
        g_rain_state = 1U;
    }
    else if (ao >= RAIN_WET_OFF_TH)
    {
        g_rain_state = 0U;
    }
    return g_rain_state;
}

