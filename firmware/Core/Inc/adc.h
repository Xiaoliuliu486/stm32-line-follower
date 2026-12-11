#ifndef ADC_H
#define ADC_H

#include "stm32f10x.h"

#define GRAY_COUNT 8

/* 8 路灰度：A0~A5 走 PA2~PA7（ADC_IN2~7），A6/A7 走 PB0/PB1（ADC_IN8/9） */
void     ADC8_Init(void);
uint16_t ADC8_ReadChannel(uint8_t channel);
void     ADC8_ReadAll(uint16_t raw[GRAY_COUNT]);

#endif /* ADC_H */
