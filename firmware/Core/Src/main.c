#include "main.h"
#include "board.h"
#include "uart.h"
#include "sensor.h"
#include "motor.h"
#include "encoder.h"
#include "pid.h"
#include "speed.h"
#include "button.h"
#include "tests.h"

/* 0 = 循迹，1 = 串口，2 = ADC，3 = 电机，4 = 编码器，5 = 灰度归一化，
 * 6 = 速度阶梯，7 = 速度闭环直行，8 = 直线定距 2m 自停 */
#define APP_TEST_MODE   0

/* PB5 按键还没装：上电后用默认标定自动进入 RUN，方便测循迹 */
#define AUTO_START        1

/* ================= 可调参数 ================= */
#define BASE_RPM          210.0f  /* 重心调整后尝试 210，直道再快一点 */
#define TURN_LIMIT_RPM    130.0f  /* 差速上限（低速急弯可反转） */
#define LINE_KP_LOW       15.0f   /* 小偏差：温和修正 */
#define LINE_KP_HIGH      32.0f   /* 大偏差：果断修正，急 S 弯需要更大转向 */
#define LINE_KI           0.0f
#define LINE_KD           4.0f    /* 文献推荐 2~4，配合低通微分 */
#define TURN_SLEW_RPM     4.0f    /* 每 10ms 转向量最多变 4 rpm，渐进修正 */
#define LINE_INT_LIMIT    30.0f
#define LOST_STRENGTH     0.15f   /* 低于此值进入丢线（比赛垫子信号偏弱） */
#define LOST_RECOVER      0.22f   /* 高于此值才算恢复（滞回） */
#define SPEED_UPDATE_MS   10U
#define STEER_UPDATE_MS   10U     /* 位置环 100Hz，别在 1kHz 上放大量化噪声 */

/* 弯道减速：再抬高下限，S 弯基本不减速 */
#define SLOW_E1           2.0f
#define SLOW_E2           2.8f
#define SLOW_E3           3.2f
#define SLOW_E4           3.5f
#define SLOW_V1           195.0f
#define SLOW_V2           170.0f
#define SLOW_V3           130.0f
#define SLOW_V4           90.0f
#define SLOW_LEAD         1.5f    /* 偏差增长趋势的前瞻系数（仅滤波后使用） */

/* 起步软启动只在前 0.8 秒生效，之后速度直接跟随目标 */
#define ACC_RPM_PER_S     200.0f
#define DECEL_RPM_PER_S   900.0f

/* 终点：8 路全黑（很粗的终点线）持续 50ms 且累计跑过 1.2m 才认 */
#define FINISH_STRENGTH   7.5f
#define FINISH_HOLD_MS    50U
#define FINISH_MIN_COUNTS 8000L
#define BEEP_MS           2000U

/* 丢线处理：先滑行，再低速蛇形搜线，仍找不到才停车 */
#define LOST_COAST_MS     400U    /* 直道盲区滑行时间 */
#define CORNER_COAST_MS   350U    /* 弯道丢线后继续拧的时间（直角弯用） */
#define SEARCH_MS         1500U   /* 蛇形搜线最长时间 */
#define SEARCH_RPM        40.0f   /* 搜线基础轮速 */
#define SEARCH_SWING_RPM  25.0f   /* 左右摆动的差速幅度 */
#define SEARCH_PERIOD_MS  150U    /* 每 150ms 换一次方向 */

/* 脱机日志：环形缓冲，始终保留最近 24 秒；停车后串口回放 */
#define LOG_ENABLE        1
#define LOG_SAMPLES       1200U   /* 20ms × 1200 = 最近 24 秒 */
#define LOG_PERIOD_MS     20U
#define LOG_REPLAY_MS     5000U

typedef enum {
    ST_IDLE = 0,
    ST_RUN,
    ST_CAL_WHITE,
    ST_CAL_BLACK
} CarState;

volatile uint32_t g_systick_ms = 0;

static PID      s_pid;
static CarState s_state = ST_IDLE;

static uint32_t s_last_ctrl  = 0;
static uint32_t s_last_print = 0;
static uint32_t s_last_speed = 0;

static float s_error = 0.0f;
static float s_strength = 0.0f;
static float s_rpm_l = 0.0f;
static float s_rpm_r = 0.0f;
static int   s_pwm_l = 0;
static int   s_pwm_r = 0;

static uint32_t s_run_start = 0;
static uint32_t s_finish_since = 0;
static uint32_t s_beep_until = 0;

static void buzzer_on(void)
{
    GPIO_SetBits(BUZZER_PORT, BUZZER_PIN);
}

static void buzzer_off(void)
{
    GPIO_ResetBits(BUZZER_PORT, BUZZER_PIN);
}

static void buzzer_init(void)
{
    GPIO_InitTypeDef g;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    g.GPIO_Pin   = BUZZER_PIN;
    g.GPIO_Mode  = GPIO_Mode_Out_PP;
    g.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(BUZZER_PORT, &g);
    buzzer_off();
}

static uint32_t s_lost_since = 0;   /* 0 = 线正常 */
static uint8_t  s_line_ok = 1;      /* 丢线滞回状态 */
static float    s_ae_f = 0.0f;      /* 滤波后的 |E| */
static float    s_ae_ref = 0.0f;    /* 200ms 前的 |E| 参考值 */
static float    s_e_f = 0.0f;       /* 滤波后的有符号偏差，用于微分阻尼 */
static float    s_e_prev = 0.0f;
static float    s_de_f = 0.0f;      /* 低通后的误差变化率 */
static uint32_t s_ae_ref_t = 0;
static float    s_base_cmd = 0.0f;  /* 斜坡后的基础速度，限加速度 */
static uint32_t s_last_steer = 0;   /* 位置环上次更新时间 */
static float    s_last_turn = 0.0f; /* 上一拍转向量，丢线滑行时沿用一部分 */
static float    s_turn_cmd = 0.0f;  /* 每 10ms 渐进修正后的转向量 */
static uint32_t s_corner_t = 0;     /* 最近一次检测到转角特征（多路黑+大偏差）的时刻 */
static uint32_t s_junction_t = 0;   /* 最近一次检测到十字路口的时刻 */

static float speed_for_error(float ae)
{
    float t;

    if (ae <= 0.0f)      return BASE_RPM;
    if (ae <= SLOW_E1) {
        t = ae / SLOW_E1;
        return BASE_RPM + (SLOW_V1 - BASE_RPM) * t;
    }
    if (ae <= SLOW_E2) {
        t = (ae - SLOW_E1) / (SLOW_E2 - SLOW_E1);
        return SLOW_V1 + (SLOW_V2 - SLOW_V1) * t;
    }
    if (ae <= SLOW_E3) {
        t = (ae - SLOW_E2) / (SLOW_E3 - SLOW_E2);
        return SLOW_V2 + (SLOW_V3 - SLOW_V2) * t;
    }
    if (ae <= SLOW_E4) {
        t = (ae - SLOW_E3) / (SLOW_E4 - SLOW_E3);
        return SLOW_V3 + (SLOW_V4 - SLOW_V3) * t;
    }
    return SLOW_V4;
}

#if LOG_ENABLE
typedef struct {
    int16_t err100;
    int16_t str100;
    int16_t rpm_l;
    int16_t rpm_r;
    int16_t pwm_l;
    int16_t pwm_r;
} LogRec;

static LogRec   s_log[LOG_SAMPLES];
static uint16_t s_log_head;   /* 下一个写入位置（环形） */
static uint16_t s_log_n;      /* 有效条数，最多 LOG_SAMPLES */
static uint32_t s_log_t;
static uint32_t s_last_dump;

static void log_reset(void)
{
    s_log_head = 0;
    s_log_n = 0;
    s_log_t = g_systick_ms;
    s_last_dump = g_systick_ms;
    s_lost_since = 0;
    s_line_ok = 1;
    s_ae_f = 0.0f;
    s_ae_ref = 0.0f;
    s_ae_ref_t = g_systick_ms;
    s_e_f = 0.0f;
    s_e_prev = 0.0f;
    s_de_f = 0.0f;
    s_turn_cmd = 0.0f;
    s_base_cmd = 0.0f;
    s_last_steer = g_systick_ms - STEER_UPDATE_MS;
    s_last_turn = 0.0f;
    s_corner_t = 0;
    s_junction_t = 0;
    s_run_start = g_systick_ms;
    s_finish_since = 0;
    Speed_ResetCounts();
}

static void log_push(const LogRec *r)
{
    s_log[s_log_head] = *r;
    s_log_head++;
    if (s_log_head >= LOG_SAMPLES) s_log_head = 0;
    if (s_log_n < LOG_SAMPLES) s_log_n++;
}

static void log_dump(void)
{
    uint16_t i, idx, start;

    start = (s_log_n == LOG_SAMPLES) ? s_log_head : 0;

    UART_Printf("\r\n===== LOG %u samples x %ums (latest window) =====\r\n",
                (unsigned)s_log_n, (unsigned)LOG_PERIOD_MS);
    UART_Printf("t_ms,E,S,RPM_L,RPM_R,PWM_L,PWM_R\r\n");
    for (i = 0; i < s_log_n; i++) {
        idx = start + i;
        if (idx >= LOG_SAMPLES) idx -= LOG_SAMPLES;
        UART_Printf("%u,%d,%d,%d,%d,%d,%d\r\n",
                    (unsigned)((uint32_t)i * LOG_PERIOD_MS),
                    s_log[idx].err100, s_log[idx].str100,
                    s_log[idx].rpm_l, s_log[idx].rpm_r,
                    s_log[idx].pwm_l, s_log[idx].pwm_r);
    }
    UART_Printf("===== END LOG =====\r\n");
}
#endif

static void print_status(void)
{
    Speed_Get(&s_rpm_l, &s_rpm_r, &s_pwm_l, &s_pwm_r, 0, 0);
    UART_Printf("E=%+.2f S=%.2f RPM L=%.0f R=%.0f PWM=%d,%d\r\n",
                s_error, s_strength, s_rpm_l, s_rpm_r, s_pwm_l, s_pwm_r);
}

static void control_step(void)
{
    float turn;
    uint32_t now = g_systick_ms;

    if (s_state != ST_RUN) {
        Speed_Stop();
        return;
    }

    s_error = Sensor_GetError(&s_strength);

    /* 十字路口：左右端点同时见黑 → 对称宽黑，直行通过，不算转角 */
    if (s_strength > 2.0f && Sensor_BothSidesBlack()) {
        s_junction_t = now;
        s_corner_t = 0;         /* 取消转角提示，避免误拧 */
    }

    /* 1ms 级转角提示：本赛道直角弯只有右转，只认「线在右侧」的宽黑 */
    if (s_strength > 1.6f && s_error > 0.8f && (now - s_junction_t) > 400U) {
        s_corner_t = now;
    }

    /* 终点判定：8 路全黑（很粗的终点线）持续 50ms，且已跑过 1.2m */
    if (s_strength >= FINISH_STRENGTH) {
        if (s_finish_since == 0) s_finish_since = now;
    } else {
        s_finish_since = 0;
    }
    if (s_finish_since != 0 && (now - s_finish_since) >= FINISH_HOLD_MS) {
        int32_t cl = 0, cr = 0;

        Speed_GetCounts(&cl, &cr);
        if (cl < 0) cl = -cl;
        if (cr < 0) cr = -cr;
        if (((cl + cr) / 2) > FINISH_MIN_COUNTS && (now - s_run_start) > 3000U) {
            Speed_Stop();
            PID_Reset(&s_pid);
            s_finish_since = 0;
            s_state = ST_IDLE;
            buzzer_on();
            s_beep_until = now + BEEP_MS;
            UART_Printf("FINISH: stop + beep\r\n");
            return;
        }
    }

    /* 丢线判定加滞回：S 在阈值附近抖时，不要正常/滑行来回切 */
    if (s_line_ok) {
        if (s_strength < LOST_STRENGTH) s_line_ok = 0;
    } else if (s_strength >= LOST_RECOVER) {
        s_line_ok = 1;
    }

    if (s_line_ok) {
        /* 线在视野内，正常循迹 */
        if (s_lost_since != 0) {
            PID_Reset(&s_pid);   /* 从滑行/搜线恢复，清掉旧积分 */
            s_lost_since = 0;
            s_ae_f = 0.0f;
            s_ae_ref = 0.0f;
            s_ae_ref_t = now;
            /* D 项状态对齐当前误差，避免恢复瞬间微分冲击 */
            s_e_f = s_error;
            s_e_prev = s_error;
            s_de_f = 0.0f;
            s_turn_cmd = 0.0f;
        }

        /* 位置环 100Hz：1kHz 上会把传感器量化跳变放大成 PWM 抖动 */
        if (now - s_last_steer >= STEER_UPDATE_MS) {
            float ae, trend, eff, base;
            const float dt = (float)STEER_UPDATE_MS / 1000.0f;

            s_last_steer = now;

            ae = s_error;
            if (ae < 0.0f) ae = -ae;

            /* 减速判断用原始 |E|：进弯刹车要快；趋势仍用滤波值做前瞻 */
            s_ae_f = s_ae_f * 0.85f + ae * 0.15f;
            trend = s_ae_f - s_ae_ref;
            if (now - s_ae_ref_t >= 200) {
                s_ae_ref_t = now;
                s_ae_ref = s_ae_f;
            }
            /* 前瞻只给真急弯（|E|>2.2）用，S 弯别被趋势误触发减速 */
            eff = ae + ((trend > 0.0f && ae > 2.2f) ? trend * SLOW_LEAD : 0.0f);

            /* 分段增益 + 转向斜率限幅：渐进修正，不一下回正 */
            s_e_f = s_e_f * 0.7f + s_error * 0.3f;
            s_de_f = s_de_f * 0.7f + ((s_e_f - s_e_prev) / dt) * 0.3f;
            s_e_prev = s_e_f;
            {
                float kp, tgt_turn, d;

                if (ae < 0.8f) {
                    kp = LINE_KP_LOW;
                } else if (ae > 2.0f) {
                    kp = LINE_KP_HIGH;
                } else {
                    kp = LINE_KP_LOW
                       + (LINE_KP_HIGH - LINE_KP_LOW) * (ae - 0.8f) / 1.2f;
                }

                tgt_turn = -(kp * s_error) - LINE_KD * s_de_f;

                /* 慢加、快收：加大转向渐进；减小/反向立即执行，防冲过头 */
                if (tgt_turn * s_turn_cmd < 0.0f) {
                    s_turn_cmd = tgt_turn;
                } else {
                    float a_t = tgt_turn < 0.0f ? -tgt_turn : tgt_turn;
                    float a_c = s_turn_cmd < 0.0f ? -s_turn_cmd : s_turn_cmd;

                    if (a_t <= a_c) {
                        s_turn_cmd = tgt_turn;
                    } else {
                        d = tgt_turn - s_turn_cmd;
                        if (d >  TURN_SLEW_RPM) d =  TURN_SLEW_RPM;
                        if (d < -TURN_SLEW_RPM) d = -TURN_SLEW_RPM;
                        s_turn_cmd += d;
                    }
                }

                turn = s_turn_cmd;
                if (turn >  TURN_LIMIT_RPM) turn =  TURN_LIMIT_RPM;
                if (turn < -TURN_LIMIT_RPM) turn = -TURN_LIMIT_RPM;
            }

            /* 路口内强制直行 */
            if (s_junction_t != 0 && (now - s_junction_t) < 250U) {
                s_turn_cmd = 0.0f;
                turn = 0.0f;
            }

            base = speed_for_error(eff);

            /* 转角特征：多路见黑 + 大偏差，提前压速（方向已在 1ms 循环记录） */
            if (s_strength > 2.5f && ae > 1.0f && base > 80.0f) {
                base = 80.0f;
            }

            /* 接近阵列边缘（快出线）：强制降速，给转向留时间 */
            if (ae > 3.0f && base > 70.0f) {
                base = 70.0f;
            } else if (ae > 2.6f && base > 95.0f) {
                base = 95.0f;
            }
            if (s_strength > 3.5f && ae > 1.0f && base > 50.0f) {
                base = 50.0f;
            }

            /* 非对称速度斜坡：降速立即生效（进弯快刹），升速渐进（不抽速度） */
            if (base < s_base_cmd) {
                s_base_cmd = base;
            } else if (base > s_base_cmd) {
                float lim = ACC_RPM_PER_S * dt;
                if (base - s_base_cmd > lim) s_base_cmd += lim;
                else s_base_cmd = base;
                /* 加速阶段禁止内轮反转，防起步翘头/出弯打滑 */
                if (turn > s_base_cmd) turn = s_base_cmd;
                if (turn < -s_base_cmd) turn = -s_base_cmd;
            }

            s_last_turn = turn;
            Speed_SetTarget(s_base_cmd - turn, s_base_cmd + turn);
        }
    } else {
        uint32_t lost_ms;

        if (s_lost_since == 0) s_lost_since = now;
        lost_ms = now - s_lost_since;

        {
            float at = s_last_turn;
            uint32_t coast_ms;
            uint8_t urgent;

            if (at < 0.0f) at = -at;
            coast_ms = (at > 25.0f) ? CORNER_COAST_MS : LOST_COAST_MS;
            /* 刚检测到转角特征就丢线：立刻硬拧，别直行半米再拐 */
            urgent = (s_corner_t != 0 && (now - s_corner_t) < 300U);

            if (lost_ms < coast_ms) {
                float cb, tc;

                if (s_junction_t != 0 && (now - s_junction_t) < 400U) {
                    /* 刚经过十字路口：保持直行，别当转角拧 */
                    cb = (s_base_cmd > 120.0f) ? s_base_cmd : 120.0f;
                    tc = 0.0f;
                } else if (urgent) {
                    /* 本赛道直角弯只有右转：原地大差速向右拧 */
                    cb = 20.0f;
                    tc = -130.0f;
                } else if (at > 25.0f && (lost_ms > 150U || at > 60.0f)) {
                    /* 弯道丢线：接近原地拧，按原方向转 */
                    cb = 20.0f;
                    tc = (s_last_turn < 0.0f) ? -130.0f : 130.0f;
                } else {
                    /* 直道传感器缝隙：小转向 + 保持巡航，别掉到搜线速度 */
                    cb = (s_base_cmd > 120.0f) ? s_base_cmd : 120.0f;
                    tc = s_last_turn * 0.4f;
                    if (tc >  40.0f) tc =  40.0f;
                    if (tc < -40.0f) tc = -40.0f;
                }
                Speed_SetTarget(cb - tc, cb + tc);
            } else if (lost_ms < coast_ms + SEARCH_MS) {
                /* 低速蛇形搜线，每 150ms 换方向 */
                uint32_t ph = (lost_ms - coast_ms) / SEARCH_PERIOD_MS;
                float sw = (ph & 1U) ? -SEARCH_SWING_RPM : SEARCH_SWING_RPM;

                Speed_SetTarget(SEARCH_RPM + sw, SEARCH_RPM - sw);
            } else {
                /* 确实丢线，停车等日志回放 */
                Speed_Stop();
                PID_Reset(&s_pid);
                s_lost_since = 0;
                s_state = ST_IDLE;
                UART_Printf("line lost, STOP. plug USB to replay log\r\n");
                return;
            }
        }
    }

    /* 速度内环：10ms 一次，用实际间隔算 rpm，串口打印的阻塞不会把转速算错 */
    if (now - s_last_speed >= SPEED_UPDATE_MS) {
        uint32_t elapsed = now - s_last_speed;
        s_last_speed = now;
        Speed_Update((float)elapsed / 1000.0f);
    }

#if LOG_ENABLE
    /* 每 20ms 记一条；环形覆盖，跑多久都保留最近 24 秒 */
    if (g_systick_ms - s_log_t >= LOG_PERIOD_MS) {
        float rl, rr;
        int   pl, pr;
        LogRec rec;

        s_log_t = g_systick_ms;
        Speed_Get(&rl, &rr, &pl, &pr, 0, 0);

        rec.err100 = (int16_t)(s_error * 100.0f);
        rec.str100 = (int16_t)(s_strength * 100.0f);
        rec.rpm_l  = (int16_t)rl;
        rec.rpm_r  = (int16_t)rr;
        rec.pwm_l  = (int16_t)pl;
        rec.pwm_r  = (int16_t)pr;
        log_push(&rec);
    }
#endif
}

static void handle_button(uint8_t event)
{
    if (event == 2) {
        /* 长按：任何时候进入重新标定 */
        Speed_Stop();
        PID_Reset(&s_pid);
        s_state = ST_CAL_WHITE;
        UART_Printf("CAL: put sensor on WHITE, short press\r\n");
        return;
    }
    if (event != 1) return;

    switch (s_state) {
    case ST_CAL_WHITE:
        Sensor_CalibrateWhite();
        s_state = ST_CAL_BLACK;
        UART_Printf("WHITE ok. put sensor on BLACK, short press\r\n");
        break;

    case ST_CAL_BLACK:
        Sensor_CalibrateBlack();
        if (Sensor_SaveCalib()) {
            UART_Printf("BLACK ok. calib saved to Flash. RUN\r\n");
        } else {
            UART_Printf("BLACK ok. Flash save FAILED, check wiring\r\n");
        }
        PID_Reset(&s_pid);
        s_lost_since = 0;
#if LOG_ENABLE
        log_reset();
#endif
        s_state = ST_RUN;
        break;

    case ST_RUN:
        Speed_Stop();
        s_state = ST_IDLE;
        UART_Printf("STOP\r\n");
        break;

    case ST_IDLE:
    default:
        if (Sensor_IsCalibrated()) {
            PID_Reset(&s_pid);
            Speed_Stop();
            s_last_speed = g_systick_ms;
            s_lost_since = 0;
#if LOG_ENABLE
            log_reset();
#endif
            s_state = ST_RUN;
            UART_Printf("RUN\r\n");
        } else {
            s_state = ST_CAL_WHITE;
            UART_Printf("No calib. put sensor on WHITE, short press\r\n");
        }
        break;
    }
}

int app_main(void)
{
    UART_Init();
    UART_Printf("\r\nSTM32 line car boot\r\n");
    UART_Printf("build %s %s\r\n", __DATE__, __TIME__);

    Sensor_Init();
    Motor_Init();
    Encoder_Init();
    Speed_Init();
    Button_Init();
    buzzer_init();

    if (Sensor_LoadCalib()) {
        UART_Printf("calib loaded. short press = RUN, long press = CAL\r\n");
    } else {
        /* PB5 按键未装：Flash 没标定就用内置台架标定，保证能直接跑 */
        Sensor_LoadDefaultCalib();
        UART_Printf("no flash calib, use built-in default calib\r\n");
    }

    PID_Init(&s_pid, LINE_KP_HIGH, LINE_KI, 0.0f, TURN_LIMIT_RPM, LINE_INT_LIMIT);

    SysTick_Config(SystemCoreClock / CONTROL_HZ);

#if AUTO_START
    if (Sensor_IsCalibrated()) {
        uint32_t t0;
        UART_Printf("auto RUN in 2s, put the car on the line\r\n");
        t0 = g_systick_ms;
        while (g_systick_ms - t0 < 2000) { }
        PID_Reset(&s_pid);
        Speed_Stop();
        s_last_speed = g_systick_ms;
        s_lost_since = 0;
#if LOG_ENABLE
        log_reset();
#endif
        s_state = ST_RUN;
        UART_Printf("RUN\r\n");
    }
#endif

    while (1) {
        uint32_t now = g_systick_ms;

        if (now - s_last_ctrl >= 1) {
            s_last_ctrl = now;
            handle_button(Button_GetEvent());
            control_step();
        }

        if (s_state == ST_RUN && now - s_last_print >= 100) {
            s_last_print = now;
            print_status();
        }

        if (s_beep_until != 0 && now >= s_beep_until) {
            buzzer_off();
            s_beep_until = 0;
        }

#if LOG_ENABLE
        /* 停车后每隔 5 秒把这次录音回放一遍，方便随时接串口抓取 */
        if (s_state == ST_IDLE && s_log_n > 0 && now - s_last_dump >= LOG_REPLAY_MS) {
            s_last_dump = now;
            log_dump();
        }
#endif
    }
}

#if APP_TEST_MODE
int main(void)
{
    Test_Run(APP_TEST_MODE);
    return 0;
}
#else
int main(void)
{
    return app_main();
}
#endif
