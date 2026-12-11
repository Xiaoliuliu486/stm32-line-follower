#ifndef MOTOR_H
#define MOTOR_H

#include "stm32f10x.h"
#include "board.h"

void Motor_Init(void);

/*
 * 有符号速度：-MOTOR_PWM_PERIOD ~ +MOTOR_PWM_PERIOD
 * 正数前进，负数后退，0 滑行。
 * 2 × IBT-2（BTS7960）：RPWM 正转、LPWM 反转，EN 接 5V 常开。
 */
void Motor_Set(int left, int right);

void Motor_Coast(void);   /* 两路都关，滑行 */
void Motor_Brake(void);   /* 两路都高，短接刹车 */

#endif /* MOTOR_H */
