#ifndef BUTTON_H
#define BUTTON_H

#include "stm32f10x.h"

void Button_Init(void);

/*
 * 每 1ms 调用一次。
 * 返回：
 *   0 = 无事件
 *   1 = 短按（松开时触发，按住 < 1s）
 *   2 = 长按（按住满 1s 时触发一次）
 */
uint8_t Button_GetEvent(void);

#endif /* BUTTON_H */
