#include "button.h"

#define DEBOUNCE_MS   20U
#define LONG_MS       1000U

static uint8_t  s_stable = 1;    /* 上拉，未按为 1 */
static uint8_t  s_count  = 0;
static uint16_t s_hold   = 0;
static uint8_t  s_long_sent = 0;

void Button_Init(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    gpio.GPIO_Pin   = GPIO_Pin_5;
    gpio.GPIO_Mode  = GPIO_Mode_IPU;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &gpio);

    s_stable = 1;
    s_count = 0;
    s_hold = 0;
    s_long_sent = 0;
}

uint8_t Button_GetEvent(void)
{
    uint8_t raw = GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_5);
    uint8_t event = 0;

    if (raw != s_stable) {
        if (++s_count >= DEBOUNCE_MS) {
            s_stable = raw;
            s_count = 0;

            if (s_stable == 0) {
                s_hold = 0;
                s_long_sent = 0;
            } else {
                /* 松开：如果没触发过长按，算一次短按 */
                if (!s_long_sent && s_hold < LONG_MS) event = 1;
                s_hold = 0;
            }
        }
    } else {
        s_count = 0;
    }

    if (s_stable == 0) {
        if (s_hold < 0xFFFF) s_hold++;
        if (s_hold >= LONG_MS && !s_long_sent) {
            s_long_sent = 1;
            event = 2;
        }
    }

    return event;
}
