#include "speed.h"
#include "motor.h"
#include "encoder.h"

static float s_tgt_l, s_tgt_r;
static float s_prev_tgt_l, s_prev_tgt_r;
static float s_int_l, s_int_r;
static float s_rpm_l, s_rpm_r;
static int   s_pwm_l, s_pwm_r;
static int32_t s_cnt_l, s_cnt_r;

static float clampf(float v, float lim)
{
    if (v >  lim) return  lim;
    if (v < -lim) return -lim;
    return v;
}

static int speed_pi(float tgt, float rpm, float dt_s, float *integ)
{
    const float pwm_max = (float)MOTOR_PWM_PERIOD;
    float err = tgt - rpm;
    float ff  = tgt * SPEED_FF_PWM_PER_RPM;
    float cand, u, u_p;

    u_p  = ff + SPEED_KP * err;
    cand = *integ + err * dt_s;

    /* 饱和且误差继续同向：冻结积分，防超调 */
    u = u_p + SPEED_KI * cand;
    if ((u >= pwm_max && err > 0.0f) || (u <= -pwm_max && err < 0.0f)) {
        cand = *integ;
    } else if (SPEED_KI > 0.0f) {
        cand = clampf(cand, SPEED_INT_LIMIT / SPEED_KI);
    }
    *integ = cand;

    u = u_p + SPEED_KI * (*integ);
    return (int)clampf(u, pwm_max);
}

void Speed_Init(void)
{
    s_tgt_l = s_tgt_r = 0.0f;
    s_prev_tgt_l = s_prev_tgt_r = 0.0f;
    s_int_l = s_int_r = 0.0f;
    s_rpm_l = s_rpm_r = 0.0f;
    s_pwm_l = s_pwm_r = 0;
    Motor_Coast();
}

void Speed_SetTarget(float rpm_l, float rpm_r)
{
    s_tgt_l = clampf(rpm_l, SPEED_RPM_MAX);
    s_tgt_r = clampf(rpm_r, SPEED_RPM_MAX);
}

void Speed_Update(float dt_s)
{
    float rpm_l, rpm_r;
    int16_t dl, dr;

    if (dt_s <= 0.0f) return;

    dl = Encoder_ReadLeftDelta();
    dr = Encoder_ReadRightDelta();
    s_cnt_l += dl;
    s_cnt_r += dr;

    /* 目标突变（弯道减速/滑行接手）时清积分，否则旧的刹车积分会压住电机 */
    {
        float jl = s_tgt_l - s_prev_tgt_l;
        float jr = s_tgt_r - s_prev_tgt_r;

        if (jl < 0.0f) jl = -jl;
        if (jr < 0.0f) jr = -jr;
        if (jl > SPEED_INT_RESET_JUMP) s_int_l = 0.0f;
        if (jr > SPEED_INT_RESET_JUMP) s_int_r = 0.0f;
        s_prev_tgt_l = s_tgt_l;
        s_prev_tgt_r = s_tgt_r;
    }

    rpm_l = Encoder_CountsToRPM(dl, dt_s);
    rpm_r = Encoder_CountsToRPM(dr, dt_s);

    /* 一阶低通：10ms 周期下量化噪声约 ±4.5 rpm，压一压再进 PI */
    s_rpm_l = s_rpm_l * 0.7f + rpm_l * 0.3f;
    s_rpm_r = s_rpm_r * 0.7f + rpm_r * 0.3f;

    s_pwm_l = speed_pi(s_tgt_l, s_rpm_l, dt_s, &s_int_l);
    s_pwm_r = speed_pi(s_tgt_r, s_rpm_r, dt_s, &s_int_r);

    Motor_Set(s_pwm_l, s_pwm_r);
}

void Speed_Stop(void)
{
    s_tgt_l = s_tgt_r = 0.0f;
    s_prev_tgt_l = s_prev_tgt_r = 0.0f;
    s_int_l = s_int_r = 0.0f;
    s_pwm_l = s_pwm_r = 0;
    Motor_Coast();
}

void Speed_Get(float *rpm_l, float *rpm_r,
               int *pwm_l, int *pwm_r,
               float *tgt_l, float *tgt_r)
{
    if (rpm_l) *rpm_l = s_rpm_l;
    if (rpm_r) *rpm_r = s_rpm_r;
    if (pwm_l) *pwm_l = s_pwm_l;
    if (pwm_r) *pwm_r = s_pwm_r;
    if (tgt_l) *tgt_l = s_tgt_l;
    if (tgt_r) *tgt_r = s_tgt_r;
}

void Speed_ResetCounts(void)
{
    s_cnt_l = 0;
    s_cnt_r = 0;
}

void Speed_GetCounts(int32_t *cnt_l, int32_t *cnt_r)
{
    if (cnt_l) *cnt_l = s_cnt_l;
    if (cnt_r) *cnt_r = s_cnt_r;
}
