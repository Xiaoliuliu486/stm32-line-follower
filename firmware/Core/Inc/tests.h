#ifndef TESTS_H
#define TESTS_H

#include "stm32f10x.h"

/*
 * 分项测试入口。
 * mode:
 *   1 = 串口打印
 *   2 = 8 路 ADC 原始值
 *   3 = 电机正反转/差速
 *   4 = 编码器计数
 */
void Test_Run(uint8_t mode);

#endif /* TESTS_H */
