#include "sensor.h"
#include <math.h>
#include <string.h>

#define CALIB_ADDR      0x0800FC00UL   /* C8T6 64KB Flash 的最后一页（1KB） */
#define CALIB_VERSION   1U
#define CALIB_SAMPLES   16U            /* 每次标定调用 ReadRaw 16 次，每次内部再平均 4 次 */

/* Flash 中的记录。字段按 4 字节对齐，整体大小 44 字节。 */
typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t size;
    uint16_t white[GRAY_COUNT];
    uint16_t black[GRAY_COUNT];
    uint32_t crc;
} CalibRec;

static SensorCalib s_calib;
static uint8_t     s_calibrated = 0;

static float clamp01(float x)
{
    if (x < 0.0f) return 0.0f;
    if (x > 1.0f) return 1.0f;
    return x;
}

static uint32_t crc32(const void *data, uint32_t len)
{
    const uint8_t *p = (const uint8_t *)data;
    uint32_t crc = 0xFFFFFFFFUL;
    uint32_t i;
    uint8_t  b;

    for (i = 0; i < len; i++) {
        crc ^= p[i];
        for (b = 0; b < 8; b++) {
            if (crc & 1U) crc = (crc >> 1) ^ 0xEDB88320UL;
            else          crc >>= 1;
        }
    }
    return ~crc;
}

static uint8_t calib_valid(const CalibRec *r)
{
    uint8_t i;

    if (r->magic != GRAY_CALIB_MAGIC) return 0;
    if (r->version != CALIB_VERSION)  return 0;
    if (r->size != sizeof(CalibRec))  return 0;
    if (r->crc != crc32(r, sizeof(CalibRec) - sizeof(uint32_t))) return 0;

    for (i = 0; i < GRAY_COUNT; i++) {
        int diff;
        if (r->white[i] > 4095 || r->black[i] > 4095) return 0;
        /* 白黑差异太小说明那一路没装好/坏了 */
        diff = (int)r->white[i] - (int)r->black[i];
        if (diff < 0) diff = -diff;
        if (diff < 150) return 0;
    }
    return 1;
}

/* 台架实测（车头安装高度、白纸/黑电工胶带），没有按键时的兜底标定 */
static const uint16_t kDefWhite[GRAY_COUNT] = {154, 142, 253, 125, 162, 140, 210, 111};
static const uint16_t kDefBlack[GRAY_COUNT] = {4041, 4042, 4041, 4042, 4041, 4042, 4041, 4042};

void Sensor_LoadDefaultCalib(void)
{
    memcpy(s_calib.white, kDefWhite, sizeof(s_calib.white));
    memcpy(s_calib.black, kDefBlack, sizeof(s_calib.black));
    s_calibrated = 1;
}

void Sensor_Init(void)
{
    uint8_t i;

    ADC8_Init();

    /* 未标定时的安全默认值：白 4095、黑 0 */
    for (i = 0; i < GRAY_COUNT; i++) {
        s_calib.white[i] = 4095;
        s_calib.black[i] = 0;
    }
    s_calibrated = 0;
}

void Sensor_ReadRaw(uint16_t raw[GRAY_COUNT])
{
    uint16_t tmp[GRAY_COUNT];
    uint32_t acc[GRAY_COUNT] = {0};
    uint8_t  k, i;

    /* 每路读 4 次取平均，压一压电源和光线的随机噪声 */
    for (k = 0; k < 4; k++) {
        ADC8_ReadAll(tmp);
        for (i = 0; i < GRAY_COUNT; i++) acc[i] += tmp[i];
    }
    for (i = 0; i < GRAY_COUNT; i++) raw[i] = (uint16_t)(acc[i] / 4);
}

void Sensor_ReadNormalized(float v[GRAY_COUNT])
{
    uint16_t raw[GRAY_COUNT];
    uint8_t  i;

    Sensor_ReadRaw(raw);

    for (i = 0; i < GRAY_COUNT; i++) {
        float diff = (float)s_calib.white[i] - (float)s_calib.black[i];

        if (fabsf(diff) < 150.0f) {
            v[i] = 0.0f;
        } else {
            /* 公式对“黑值更大”或“白值更大”两种模块都成立 */
            v[i] = clamp01(((float)s_calib.white[i] - (float)raw[i]) / diff);
        }
    }
}

static void read_average(uint16_t out[GRAY_COUNT])
{
    uint32_t acc[GRAY_COUNT] = {0};
    uint16_t raw[GRAY_COUNT];
    uint8_t  k, i;

    for (k = 0; k < CALIB_SAMPLES; k++) {
        Sensor_ReadRaw(raw);
        for (i = 0; i < GRAY_COUNT; i++) acc[i] += raw[i];
    }
    for (i = 0; i < GRAY_COUNT; i++) {
        out[i] = (uint16_t)(acc[i] / CALIB_SAMPLES);
    }
}

void Sensor_CalibrateWhite(void)
{
    read_average(s_calib.white);
}

void Sensor_CalibrateBlack(void)
{
    read_average(s_calib.black);
    s_calibrated = 1;
}

float Sensor_GetError(float *strength)
{
    float v[GRAY_COUNT];
    float sum = 0.0f;
    float weighted = 0.0f;
    uint8_t i;

    if (!s_calibrated) {
        if (strength) *strength = 0.0f;
        return 0.0f;
    }

    Sensor_ReadNormalized(v);

    for (i = 0; i < GRAY_COUNT; i++) {
        float pos = (float)i - 3.5f;   /* 0..7 -> -3.5..+3.5 */
        sum += v[i];
        weighted += v[i] * pos;
    }

    if (strength) *strength = sum;

    if (sum < 0.15f) {
        return 0.0f;   /* 全白才清零；线卡在传感器缝里也给修正量 */
    }
    return weighted / sum;
}

uint8_t Sensor_BothSidesBlack(void)
{
    uint16_t raw[GRAY_COUNT];
    uint8_t  i, left = 0, right = 0;

    if (!s_calibrated) return 0;

    ADC8_ReadAll(raw);

    for (i = 0; i < GRAY_COUNT; i++) {
        float diff = (float)s_calib.white[i] - (float)s_calib.black[i];
        float v;

        if (fabsf(diff) < 150.0f) continue;
        v = clamp01(((float)s_calib.white[i] - (float)raw[i]) / diff);
        if (v > 0.55f) {
            if (i < 4) left++;
            else       right++;
        }
    }

    /* 左右两侧都有黑：十字路口（对称）；转角只会有一侧 */
    return (left > 0 && right > 0) ? 1U : 0U;
}

uint8_t Sensor_IsCalibrated(void)
{
    return s_calibrated;
}

const SensorCalib *Sensor_GetCalib(void)
{
    return &s_calib;
}

uint8_t Sensor_SaveCalib(void)
{
    CalibRec rec;
    uint32_t *p = (uint32_t *)&rec;
    uint32_t i;
    uint8_t  ok = 1;

    memset(&rec, 0, sizeof(rec));
    rec.magic   = GRAY_CALIB_MAGIC;
    rec.version = CALIB_VERSION;
    rec.size    = (uint16_t)sizeof(CalibRec);
    memcpy(rec.white, s_calib.white, sizeof(rec.white));
    memcpy(rec.black, s_calib.black, sizeof(rec.black));
    rec.crc = crc32(&rec, sizeof(CalibRec) - sizeof(uint32_t));

    if (!calib_valid(&rec)) return 0;

    FLASH_Unlock();
    FLASH_ClearFlag(FLASH_FLAG_EOP | FLASH_FLAG_PGERR | FLASH_FLAG_WRPRTERR);

    if (FLASH_ErasePage(CALIB_ADDR) != FLASH_COMPLETE) ok = 0;

    if (ok) {
        for (i = 0; i < sizeof(CalibRec) / 4; i++) {
            if (FLASH_ProgramWord(CALIB_ADDR + i * 4, p[i]) != FLASH_COMPLETE) {
                ok = 0;
                break;
            }
        }
    }
    FLASH_Lock();

    if (!ok) return 0;

    /* 回读校验 */
    memcpy(&rec, (const void *)CALIB_ADDR, sizeof(rec));
    return calib_valid(&rec) ? 1 : 0;
}

uint8_t Sensor_LoadCalib(void)
{
    CalibRec rec;

    memcpy(&rec, (const void *)CALIB_ADDR, sizeof(rec));
    if (!calib_valid(&rec)) {
        s_calibrated = 0;
        return 0;
    }

    memcpy(s_calib.white, rec.white, sizeof(s_calib.white));
    memcpy(s_calib.black, rec.black, sizeof(s_calib.black));
    s_calibrated = 1;
    return 1;
}
