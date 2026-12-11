#ifndef BOARD_H
#define BOARD_H

#include "stm32f10x.h"

/* ================= 电机（2 × IBT-2 / BTS7960 单路模块） =================
 * 每个模块两个 PWM 输入：RPWM 正转、LPWM 反转，EN 接 5V 常开。
 * 左模块：RPWM=PA8(TIM1_CH1)，LPWM=PA9(TIM1_CH2)
 * 右模块：RPWM=PA10(TIM1_CH3)，LPWM=PA11(TIM1_CH4)
 */
#define MOTOR_PWM_PERIOD      3599U   /* 72MHz / 3600 = 20kHz */

#define MOTOR_L_RPWM_PIN      GPIO_Pin_8    /* TIM1_CH1 */
#define MOTOR_L_LPWM_PIN      GPIO_Pin_9    /* TIM1_CH2 */
#define MOTOR_R_RPWM_PIN      GPIO_Pin_10   /* TIM1_CH3 */
#define MOTOR_R_LPWM_PIN      GPIO_Pin_11   /* TIM1_CH4 */

/* ================= 编码器 ================= */
/* 左：PA0/PA1 = TIM2_CH1/CH2，右：PB6/PB7 = TIM4_CH1/CH2 */

/* ================= 8 路模拟灰度 ================= */
/* A0~A5 -> PA2~PA7 (ADC1_IN2~IN7)，A6/A7 -> PB0/PB1 (ADC1_IN8/IN9) */
#define GRAY_CHANNELS         8U

/* ================= 串口调试 USART3 ================= */
#define UART_DEBUG_PORT       GPIOB
#define UART_DEBUG_TX_PIN     GPIO_Pin_10
#define UART_DEBUG_RX_PIN     GPIO_Pin_11
#define UART_DEBUG_BAUD       115200U

/* ================= 校准按键 ================= */
#define KEY_CALIB_PORT        GPIOB
#define KEY_CALIB_PIN         GPIO_Pin_5     /* 上拉，按下为低 */

/* ================= 蜂鸣器（3.3V 有源蜂鸣器，高电平响） ================= */
#define BUZZER_PORT           GPIOB
#define BUZZER_PIN            GPIO_Pin_8

/* ================= 运行参数 ================= */
#define CONTROL_HZ            1000U
#define CONTROL_DT_S          (1.0f / (float)CONTROL_HZ)
#define ENCODER_CPR           1320.0f        /* 11 线 × 4 倍频 × 30 */
#define WHEEL_DIAMETER_M      0.065f

#endif /* BOARD_H */
