#ifndef PID_H
#define PID_H

/*
 * 位置式 PID。
 *
 * 输入：setpoint（目标）、measurement（实际）、dt（周期，秒）
 * 输出：out_limit 范围内的控制量
 *
 * 积分项和输出都做了限幅，防止堵转/长时间偏差导致积分饱和。
 */
typedef struct {
    float kp;
    float ki;
    float kd;

    float integral;       /* 误差积分 */
    float prev_error;     /* 上一次误差，用于微分 */
    float out_limit;      /* 输出绝对值上限 */
    float int_limit;      /* 积分绝对值上限 */
} PID;

void  PID_Init(PID *pid, float kp, float ki, float kd,
               float out_limit, float int_limit);
void  PID_Reset(PID *pid);
float PID_Update(PID *pid, float setpoint, float measurement, float dt);

#endif /* PID_H */
