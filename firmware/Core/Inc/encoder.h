#ifndef ENCODER_H
#define ENCODER_H

#include "stm32f10x.h"

#define ENCODER_CPR   1320.0f   /* 11 线 × 4 倍频 × 1:30 */

void    Encoder_Init(void);

/* 读取本周期计数并清零。正转返回正数，反转返回负数。 */
int16_t Encoder_ReadLeftDelta(void);
int16_t Encoder_ReadRightDelta(void);

/* 把计数差换算成转速 rpm */
float   Encoder_CountsToRPM(int16_t delta, float dt_s);

/* 方向修正：如果电机反装，把对应宏改成 -1 */
#define ENCODER_LEFT_SIGN   (1)
#define ENCODER_RIGHT_SIGN  (-1)

#endif /* ENCODER_H */
