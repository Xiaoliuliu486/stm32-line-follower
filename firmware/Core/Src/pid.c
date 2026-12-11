#include "pid.h"

static float clampf(float value, float limit)
{
    if (value > limit)  return limit;
    if (value < -limit) return -limit;
    return value;
}

void PID_Init(PID *pid, float kp, float ki, float kd,
              float out_limit, float int_limit)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->out_limit = out_limit;
    pid->int_limit = int_limit;
    PID_Reset(pid);
}

void PID_Reset(PID *pid)
{
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
}

float PID_Update(PID *pid, float setpoint, float measurement, float dt)
{
    float error = setpoint - measurement;
    float derivative;
    float output;

    /* 积分：误差 × 时间，再限幅 */
    pid->integral = clampf(pid->integral + error * dt, pid->int_limit);

    /* 微分：误差变化率。dt 固定时等价于差分，但保留 dt 更通用 */
    derivative = (error - pid->prev_error) / dt;

    output = pid->kp * error
           + pid->ki * pid->integral
           + pid->kd * derivative;

    pid->prev_error = error;

    return clampf(output, pid->out_limit);
}
