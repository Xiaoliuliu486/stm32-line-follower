#include "tests.h"
#include "uart.h"
#include "adc.h"
#include "motor.h"
#include "encoder.h"
#include "sensor.h"
#include "speed.h"
#include "Delay.h"

/* 1. 串口：每 500ms 打印一次计数 */
static void test_uart(void)
{
    uint32_t n = 0;

    UART_Init();
    UART_Printf("\r\n[TEST 1] UART\r\n");
    UART_Printf("USART3 PB10=TX PB11=RX 115200 8N1\r\n");

    while (1) {
        UART_Printf("tick=%lu\r\n", (unsigned long)n++);
        Delay_ms(500);
    }
}

/* 2. ADC：每 200ms 打印 8 路原始值 */
static void test_adc(void)
{
    uint16_t raw[GRAY_COUNT];
    uint8_t  i;

    UART_Init();
    ADC8_Init();
    UART_Printf("\r\n[TEST 2] ADC 8ch\r\n");
    UART_Printf("A0..A7 raw (0-4095)\r\n");

    while (1) {
        ADC8_ReadAll(raw);
        UART_Printf("raw:");
        for (i = 0; i < GRAY_COUNT; i++) {
            UART_Printf(" %4u", raw[i]);
        }
        UART_Printf("\r\n");
        Delay_ms(200);
    }
}

/* PC13 板载 LED：程序在跑就闪，用来判断死机/没烧进去 */
static void dbg_led_init(void)
{
    GPIO_InitTypeDef g;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC, ENABLE);
    g.GPIO_Pin   = GPIO_Pin_13;
    g.GPIO_Mode  = GPIO_Mode_Out_PP;
    g.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(GPIOC, &g);
    GPIO_SetBits(GPIOC, GPIO_Pin_13);
}

static void dump_tim1(void)
{
    UART_Printf("  CCR=%u/%u/%u/%u\r\n",
                (unsigned)TIM1->CCR1, (unsigned)TIM1->CCR2,
                (unsigned)TIM1->CCR3, (unsigned)TIM1->CCR4);
}

/* led: 0=灭 1=常亮 2=闪烁，用来肉眼区分当前阶段 */
static void motor_phase(int left, int right, uint32_t ms, int led, const char *name)
{
    uint32_t t;

    UART_Printf("%s  (args %d/%d)\r\n", name, left, right);
    Motor_Set(left, right);
    dump_tim1();
    for (t = 0; t < ms; t += 250) {
        if (led == 1) {
            GPIO_ResetBits(GPIOC, GPIO_Pin_13);
        } else if (led == 0) {
            GPIO_SetBits(GPIOC, GPIO_Pin_13);
        } else {
            GPIO_WriteBit(GPIOC, GPIO_Pin_13,
                          (BitAction)(1 - GPIO_ReadOutputDataBit(GPIOC, GPIO_Pin_13)));
        }
        Delay_ms(250);
    }
}

/* 3. 正转 2s → 停 2s → 反转 2s → 停 2s
 * LED：正转常亮、停止灭、反转闪烁。 */
static void test_motor(void)
{
    dbg_led_init();
    Motor_Init();
    UART_Init();
    UART_Printf("\r\n[TEST 3] MOTOR fwd / stop / rev / stop\r\n");
    UART_Printf("LED on=fwd, off=stop, blink=rev\r\n");

    while (1) {
        motor_phase( 900,  900, 2000, 1, "forward 25%");
        motor_phase(   0,    0, 2000, 0, "stop");
        motor_phase(-900, -900, 2000, 2, "reverse 25%");
        motor_phase(   0,    0, 2000, 0, "stop");
    }
}

/* 4. 编码器：每 100ms 打印两轮计数差与 rpm，手转轮子即可观察 */
static void test_encoder(void)
{
    int16_t dl, dr;
    float   rl, rr;
    int32_t totalL = 0, totalR = 0;

    UART_Init();
    Encoder_Init();
    UART_Printf("\r\n[TEST 4] ENCODER\r\n");
    UART_Printf("turn each wheel by hand; totL/totR accumulate\r\n");

    while (1) {
        dl = Encoder_ReadLeftDelta();
        dr = Encoder_ReadRightDelta();
        totalL += dl;
        totalR += dr;
        rl = Encoder_CountsToRPM(dl, 0.1f);
        rr = Encoder_CountsToRPM(dr, 0.1f);

        UART_Printf("dL=%5d dR=%5d  rpmL=%7.1f rpmR=%7.1f  totL=%6ld totR=%6ld\r\n",
                    dl, dr, rl, rr, (long)totalL, (long)totalR);
        Delay_ms(100);
    }
}

/* 6. 不看传感器，按 25/50/75/100% 阶梯前进，串口打印实测转速和估算车速 */
static void speed_step(int pct, uint32_t ms)
{
    int pwm = (int)((long)MOTOR_PWM_PERIOD * pct / 100);
    uint32_t t;
    int32_t tl = 0, tr = 0;

    Motor_Set(pwm, pwm);
    UART_Printf("target %d%%  pwm=%d\r\n", pct, pwm);

    for (t = 0; t < ms; t += 100) {
        int16_t dl = Encoder_ReadLeftDelta();
        int16_t dr = Encoder_ReadRightDelta();
        float rl = Encoder_CountsToRPM(dl, 0.1f);
        float rr = Encoder_CountsToRPM(dr, 0.1f);

        tl += dl;
        tr += dr;

        if ((t % 500) == 400) {
            /* 65mm 轮：v = rpm / 60 * pi * 0.065 ≈ rpm * 0.0034 m/s */
            UART_Printf("  rpm L=%4.0f R=%4.0f   v≈%.2f m/s   tot=%ld/%ld\r\n",
                        rl, rr, (rl + rr) * 0.5f * 0.0034f, (long)tl, (long)tr);
        }
        Delay_ms(100);
    }
}

static void test_speed(void)
{
    int i;

    dbg_led_init();
    Motor_Init();
    Encoder_Init();
    UART_Init();
    UART_Printf("\r\n[TEST 6] SPEED ladder (no sensor)\r\n");
    UART_Printf("put the car on the ground after the 2s countdown\r\n");

    /* 2 秒倒计时，给放车的时间 */
    for (i = 0; i < 4; i++) {
        GPIO_WriteBit(GPIOC, GPIO_Pin_13,
                      (BitAction)(1 - GPIO_ReadOutputDataBit(GPIOC, GPIO_Pin_13)));
        Delay_ms(500);
    }
    GPIO_SetBits(GPIOC, GPIO_Pin_13);

    while (1) {
        speed_step(25, 2000);
        Motor_Set(0, 0);
        Delay_ms(1000);
        speed_step(50, 2000);
        Motor_Set(0, 0);
        Delay_ms(1000);
        speed_step(75, 2000);
        Motor_Set(0, 0);
        Delay_ms(1000);
        speed_step(100, 2000);
        Motor_Set(0, 0);
        Delay_ms(3000);
    }
}

/* 7. 速度闭环：两轮同一目标 rpm，看实测是否跟得住、左右是否一致 */
static void speed_loop_phase(float rpm, uint32_t ms)
{
    uint32_t t;
    float rl, rr, tl, tr;
    int pl, pr;

    Speed_SetTarget(rpm, rpm);
    UART_Printf("target %.0f rpm\r\n", rpm);

    for (t = 0; t < ms; t += 10) {
        Speed_Update(0.01f);

        if ((t % 500) == 0) {
            Speed_Get(&rl, &rr, &pl, &pr, &tl, &tr);
            UART_Printf("  t=%4lu  rpm L=%5.1f R=%5.1f  err %+5.1f/%+5.1f  pwm=%4d,%4d\r\n",
                        (unsigned long)t, rl, rr, tl - rl, tr - rr, pl, pr);
        }
        Delay_ms(10);
    }
}

static void test_speed_loop(void)
{
    int i;

    dbg_led_init();
    Motor_Init();
    Encoder_Init();
    Speed_Init();
    UART_Init();
    UART_Printf("\r\n[TEST 7] closed-loop wheel speed\r\n");
    UART_Printf("KP=%.0f KI=%.0f FF=%.1f pwm/rpm\r\n",
                SPEED_KP, SPEED_KI, SPEED_FF_PWM_PER_RPM);
    UART_Printf("put the car on the track after the 2s countdown\r\n");

    for (i = 0; i < 4; i++) {
        GPIO_WriteBit(GPIOC, GPIO_Pin_13,
                      (BitAction)(1 - GPIO_ReadOutputDataBit(GPIOC, GPIO_Pin_13)));
        Delay_ms(500);
    }
    GPIO_SetBits(GPIOC, GPIO_Pin_13);

    while (1) {
        speed_loop_phase(80.0f, 6000);
        Speed_Stop();
        Delay_ms(1500);
        speed_loop_phase(150.0f, 6000);
        Speed_Stop();
        Delay_ms(2500);
    }
}

/* 8. 直线定距：闭环跑约 2m 自停，用来在地面上量偏移（不用接串口） */
#define STRAIGHT_RPM        80.0f
#define STRAIGHT_COUNTS     12930L   /* 2.00 m：2.0/(pi*0.065)*1320 ≈ 12930 */
#define STRAIGHT_TRIM_R     1.000f   /* 右轮目标系数，补轮径/机械差 */

static void test_straight(void)
{
    int i;
    uint32_t t;
    int32_t cl = 0, cr = 0;

    dbg_led_init();
    Motor_Init();
    Encoder_Init();
    Speed_Init();
    UART_Init();
    UART_Printf("\r\n[TEST 8] straight 2m, auto stop\r\n");
    UART_Printf("put the car on the line after the 2s countdown\r\n");

    for (i = 0; i < 4; i++) {
        GPIO_WriteBit(GPIOC, GPIO_Pin_13,
                      (BitAction)(1 - GPIO_ReadOutputDataBit(GPIOC, GPIO_Pin_13)));
        Delay_ms(500);
    }
    GPIO_SetBits(GPIOC, GPIO_Pin_13);

    Speed_ResetCounts();
    Speed_SetTarget(STRAIGHT_RPM, STRAIGHT_RPM * STRAIGHT_TRIM_R);

    /* 25 秒保险，防止卡死一直跑 */
    for (t = 0; t < 2500; t++) {
        Speed_Update(0.01f);
        Speed_GetCounts(&cl, &cr);
        if (((cl + cr) / 2) >= STRAIGHT_COUNTS) break;
        Delay_ms(10);
    }

    Speed_Stop();
    UART_Printf("done  counts L=%ld R=%ld  diff=%ld\r\n",
                (long)cl, (long)cr, (long)(cl - cr));

    /* 停稳后闪 3 下，提示可以量了 */
    for (;;) {
        for (i = 0; i < 6; i++) {
            GPIO_WriteBit(GPIOC, GPIO_Pin_13,
                          (BitAction)(1 - GPIO_ReadOutputDataBit(GPIOC, GPIO_Pin_13)));
            Delay_ms(300);
        }
        Delay_ms(1200);
    }
}

/* 5. 灰度归一化：不动电机，只看 8 路归一化值和偏差方向 */
static void test_sensor(void)
{
    uint16_t raw[GRAY_COUNT];
    float v[GRAY_COUNT];
    float err, str;
    uint8_t i;

    UART_Init();
    Sensor_Init();
    Sensor_LoadDefaultCalib();
    UART_Printf("\r\n[TEST 5] GRAY raw + normalized (motors off)\r\n");
    UART_Printf("white=0 black=1, err<0 = line on left\r\n");

    while (1) {
        Sensor_ReadRaw(raw);
        Sensor_ReadNormalized(v);
        err = Sensor_GetError(&str);

        UART_Printf("raw:");
        for (i = 0; i < GRAY_COUNT; i++) {
            UART_Printf(" %4u", raw[i]);
        }
        UART_Printf("\r\n  v:");
        for (i = 0; i < GRAY_COUNT; i++) {
            UART_Printf("%5.2f", v[i]);
        }
        UART_Printf("  err=%6.2f str=%5.2f\r\n", err, str);
        Delay_ms(200);
    }
}

void Test_Run(uint8_t mode)
{
    switch (mode) {
    case 1: test_uart();    break;
    case 2: test_adc();     break;
    case 5: test_sensor();  break;
    case 6: test_speed();   break;
    case 3: test_motor();   break;
    case 4: test_encoder(); break;
    case 7: test_speed_loop(); break;
    case 8: test_straight(); break;
    default: break;
    }
}
