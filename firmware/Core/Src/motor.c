#include "motor.h"

/*
 * 2 × IBT-2（BTS7960 单路模块）
 *
 * 每个模块：
 *   VCC  = 5V 逻辑电源
 *   GND  = 公共地
 *   R_EN = L_EN = 5V（常开）
 *   RPWM = 正转 PWM，LPWM = 反转 PWM
 *   正转：RPWM=PWM, LPWM=0
 *   反转：RPWM=0,  LPWM=PWM
 *   停止：两个 0（EN 常开时相当于刹车）
 */

#define PWM_MAX ((int)MOTOR_PWM_PERIOD)

static int clamp_speed(int s)
{
    if (s >  PWM_MAX) return  PWM_MAX;
    if (s < -PWM_MAX) return -PWM_MAX;
    return s;
}

static void set_one(int speed, uint8_t ch_fwd, uint8_t ch_rev)
{
    uint16_t fwd = 0;
    uint16_t rev = 0;

    speed = clamp_speed(speed);

    if (speed > 0) {
        fwd = (uint16_t)speed;
    } else if (speed < 0) {
        rev = (uint16_t)(-speed);
    }

    switch (ch_fwd) {
    case 1: TIM_SetCompare1(TIM1, fwd); break;
    case 3: TIM_SetCompare3(TIM1, fwd); break;
    default: break;
    }
    switch (ch_rev) {
    case 2: TIM_SetCompare2(TIM1, rev); break;
    case 4: TIM_SetCompare4(TIM1, rev); break;
    default: break;
    }
}

void Motor_Init(void)
{
    /* 直接写寄存器：SPL 的 TIM_OCxInit 对 TIM1 的高级通道配置不可靠
     * （实测 CCER 极性被写成低有效、CCR 不更新），这里绕开它 */

    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_TIM1EN;

    /* PA8~PA11 = 复用推挽输出 50MHz（CRH 每个引脚 4 bit，值 0xB） */
    GPIOA->CRH = (GPIOA->CRH & 0xFFFF0000U) | 0x0000BBBBU;

    TIM1->CR1   = 0;                 /* 停止，向上计数 */
    TIM1->PSC   = 0;                 /* 72MHz */
    TIM1->ARR   = MOTOR_PWM_PERIOD;  /* 20kHz */
    TIM1->RCR   = 0;
    TIM1->CCR1  = 0;
    TIM1->CCR2  = 0;
    TIM1->CCR3  = 0;
    TIM1->CCR4  = 0;

    /* CH1~CH4 = PWM1 模式，预装载关闭（写 CCR 立即生效） */
    TIM1->CCMR1 = (0x60U) | (0x60U << 8);
    TIM1->CCMR2 = (0x60U) | (0x60U << 8);

    TIM1->CCER  = 0x1111U;           /* CC1E~CC4E，高电平有效 */
    TIM1->BDTR  = 0x8000U;           /* MOE */
    TIM1->EGR   = 0x0001U;           /* UG：立即加载 */
    TIM1->CR1   = 0x0001U;           /* CEN：启动 */

    Motor_Coast();
}

void Motor_Set(int left, int right)
{
    /* 左模块：CH1 正转，CH2 反转 */
    set_one(left,  1, 2);
    /* 右模块：CH3 正转，CH4 反转 */
    set_one(right, 3, 4);
}

void Motor_Coast(void)
{
    TIM_SetCompare1(TIM1, 0);
    TIM_SetCompare2(TIM1, 0);
    TIM_SetCompare3(TIM1, 0);
    TIM_SetCompare4(TIM1, 0);
}

void Motor_Brake(void)
{
    /* 两路输入都拉满：BTS7960 两个高边同时导通，电机两端短接到 B+ */
    TIM_SetCompare1(TIM1, MOTOR_PWM_PERIOD);
    TIM_SetCompare2(TIM1, MOTOR_PWM_PERIOD);
    TIM_SetCompare3(TIM1, MOTOR_PWM_PERIOD);
    TIM_SetCompare4(TIM1, MOTOR_PWM_PERIOD);
}
