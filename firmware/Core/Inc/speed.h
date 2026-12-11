#ifndef SPEED_H
#define SPEED_H

#include "board.h"

#define SPEED_CTRL_HZ         100U

/* 前馈：12V 满占空比空载约 320 rpm，3599 / 320 ≈ 11.2 */
#define SPEED_FF_PWM_PER_RPM  11.2f

/* 起点参数，跑 mode 7 再调 */
#define SPEED_KP              10.0f   /* PWM / rpm */
#define SPEED_KI              20.0f   /* PWM / (rpm·s) */
#define SPEED_INT_LIMIT       250.0f  /* 积分项最多贡献的 PWM */
#define SPEED_INT_RESET_JUMP  40.0f   /* 目标突变超过此值就清积分 */
#define SPEED_RPM_MAX         320.0f

void Speed_Init(void);
void Speed_SetTarget(float rpm_l, float rpm_r);

/* 调用间隔应约 10ms，dt_s 传实际间隔（秒） */
void Speed_Update(float dt_s);

void Speed_Stop(void);

void Speed_Get(float *rpm_l, float *rpm_r,
               int *pwm_l, int *pwm_r,
               float *tgt_l, float *tgt_r);

/* 编码器累计计数，用来算行驶距离 */
void Speed_ResetCounts(void);
void Speed_GetCounts(int32_t *cnt_l, int32_t *cnt_r);

#endif /* SPEED_H */
