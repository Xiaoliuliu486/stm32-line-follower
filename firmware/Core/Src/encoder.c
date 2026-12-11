#include "encoder.h"

static void encoder_tim_init(TIM_TypeDef *tim)
{
    TIM_TimeBaseInitTypeDef tb;

    tb.TIM_Prescaler         = 0;
    tb.TIM_Period            = 65535;
    tb.TIM_ClockDivision     = 0;
    tb.TIM_CounterMode       = TIM_CounterMode_Up;
    tb.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(tim, &tb);

    /* A/B 双相，四倍频计数 */
    TIM_EncoderInterfaceConfig(tim, TIM_EncoderMode_TI12,
                               TIM_ICPolarity_Rising, TIM_ICPolarity_Rising);

    TIM_SetCounter(tim, 0);
    TIM_Cmd(tim, ENABLE);
}

void Encoder_Init(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2 | RCC_APB1Periph_TIM4, ENABLE);

    /* 左编码器：PA0/PA1 -> TIM2_CH1/CH2 */
    gpio.GPIO_Pin   = GPIO_Pin_0 | GPIO_Pin_1;
    gpio.GPIO_Mode  = GPIO_Mode_IN_FLOATING;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);

    /* 右编码器：PB6/PB7 -> TIM4_CH1/CH2 */
    gpio.GPIO_Pin   = GPIO_Pin_6 | GPIO_Pin_7;
    gpio.GPIO_Mode  = GPIO_Mode_IN_FLOATING;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &gpio);

    encoder_tim_init(TIM2);
    encoder_tim_init(TIM4);
}

int16_t Encoder_ReadLeftDelta(void)
{
    int16_t d = (int16_t)TIM_GetCounter(TIM2);
    TIM_SetCounter(TIM2, 0);
    return (int16_t)(d * ENCODER_LEFT_SIGN);
}

int16_t Encoder_ReadRightDelta(void)
{
    int16_t d = (int16_t)TIM_GetCounter(TIM4);
    TIM_SetCounter(TIM4, 0);
    return (int16_t)(d * ENCODER_RIGHT_SIGN);
}

float Encoder_CountsToRPM(int16_t delta, float dt_s)
{
    /* delta / CPR = 圈数；圈数 / dt = 圈/秒；×60 = rpm */
    return ((float)delta / ENCODER_CPR) / dt_s * 60.0f;
}
