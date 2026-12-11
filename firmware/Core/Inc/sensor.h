#ifndef SENSOR_H
#define SENSOR_H

#include "stm32f10x.h"
#include "adc.h"

#define GRAY_CALIB_MAGIC   0x43414C31UL   /* "CAL1" */

/* 8 路灰度的白/黑标定值，保存在 Flash 最后一页 */
typedef struct {
    uint16_t white[GRAY_COUNT];
    uint16_t black[GRAY_COUNT];
} SensorCalib;

void  Sensor_Init(void);
void  Sensor_ReadRaw(uint16_t raw[GRAY_COUNT]);
void  Sensor_ReadNormalized(float v[GRAY_COUNT]);

/* 标定：把传感器分别放在白底/黑线上调用，内部会多次采样取平均 */
void  Sensor_CalibrateWhite(void);
void  Sensor_CalibrateBlack(void);

/* Flash 存取，返回 1 成功 / 0 失败 */
uint8_t Sensor_SaveCalib(void);
uint8_t Sensor_LoadCalib(void);
uint8_t Sensor_IsCalibrated(void);

/* 没有按键、Flash 里也没有标定记录时，用代码里的台架实测值兜底 */
void  Sensor_LoadDefaultCalib(void);

/*
 * 加权质心求偏差。
 * v[i] 是归一化后的“压线程度”（0~1）。
 * 传感器位置映射为 -3.5 ~ +3.5，居中为 0。
 * strength 返回总权重；小于阈值说明全白/丢线。
 */
float Sensor_GetError(float *strength);

/* 左右两侧是否都有黑——十字路口特征（转角只有一侧黑） */
uint8_t Sensor_BothSidesBlack(void);

const SensorCalib *Sensor_GetCalib(void);

#endif /* SENSOR_H */
