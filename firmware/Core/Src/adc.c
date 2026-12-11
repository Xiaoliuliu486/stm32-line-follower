#include "adc.h"

/* 逻辑通道 0~7 对应的 ADC 物理通道 */
static const uint8_t s_channel[GRAY_COUNT] = {
    ADC_Channel_2, ADC_Channel_3, ADC_Channel_4, ADC_Channel_5,
    ADC_Channel_6, ADC_Channel_7, ADC_Channel_8, ADC_Channel_9
};

void ADC8_Init(void)
{
    GPIO_InitTypeDef gpio;
    ADC_InitTypeDef  adc;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB |
                           RCC_APB2Periph_ADC1, ENABLE);

    /* ADC 时钟 = PCLK2 / 6 = 72MHz / 6 = 12MHz（不超过 14MHz） */
    RCC_ADCCLKConfig(RCC_PCLK2_Div6);

    /* PA2~PA7 模拟输入 */
    gpio.GPIO_Pin  = GPIO_Pin_2 | GPIO_Pin_3 | GPIO_Pin_4 | GPIO_Pin_5 |
                     GPIO_Pin_6 | GPIO_Pin_7;
    gpio.GPIO_Mode = GPIO_Mode_AIN;
    GPIO_Init(GPIOA, &gpio);

    /* PB0/PB1 模拟输入 */
    gpio.GPIO_Pin  = GPIO_Pin_0 | GPIO_Pin_1;
    gpio.GPIO_Mode = GPIO_Mode_AIN;
    GPIO_Init(GPIOB, &gpio);

    ADC_DeInit(ADC1);
    adc.ADC_Mode               = ADC_Mode_Independent;
    adc.ADC_ScanConvMode       = DISABLE;   /* 每次只读一个通道 */
    adc.ADC_ContinuousConvMode = DISABLE;   /* 软件触发单次转换 */
    adc.ADC_ExternalTrigConv   = ADC_ExternalTrigConv_None;
    adc.ADC_DataAlign          = ADC_DataAlign_Right;
    adc.ADC_NbrOfChannel       = 1;
    ADC_Init(ADC1, &adc);

    ADC_Cmd(ADC1, ENABLE);

    /* 上电自校准，必须做，否则读数有固定偏差 */
    ADC_ResetCalibration(ADC1);
    while (ADC_GetResetCalibrationStatus(ADC1) == SET);
    ADC_StartCalibration(ADC1);
    while (ADC_GetCalibrationStatus(ADC1) == SET);
}

uint16_t ADC8_ReadChannel(uint8_t channel)
{
    ADC_RegularChannelConfig(ADC1, channel, 1, ADC_SampleTime_55Cycles5);
    ADC_SoftwareStartConvCmd(ADC1, ENABLE);

    while (ADC_GetFlagStatus(ADC1, ADC_FLAG_EOC) == RESET);

    return ADC_GetConversionValue(ADC1);
}

void ADC8_ReadAll(uint16_t raw[GRAY_COUNT])
{
    uint8_t i;
    for (i = 0; i < GRAY_COUNT; i++) {
        raw[i] = ADC8_ReadChannel(s_channel[i]);
    }
}
