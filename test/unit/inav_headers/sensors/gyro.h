#pragma once
#include "common/axis.h"
#include "common/filter.h"
#include "common/utils.h"
#include "flight/dynamic_gyro_notch.h"
#include "flight/secondary_dynamic_gyro_notch.h"
enum { GYRO_FILTER_MODE_OFF, GYRO_FILTER_MODE_STATIC, GYRO_FILTER_MODE_DYNAMIC, GYRO_FILTER_MODE_ADAPTIVE };
enum { DYNAMIC_NOTCH_MODE_2D, DYNAMIC_NOTCH_MODE_3D };
typedef struct {
    uint16_t gyro_anti_aliasing_lpf_hz, gyro_main_lpf_hz, dynamicGyroNotchQ, dynamicGyroNotchMinHz, dynamicGyroNotch3dQ;
    uint8_t gyroFilterMode, gyroLuluSampleCount, dynamicGyroNotchEnabled, dynamicGyroNotchMode;
    bool gyroLuluEnabled;
    uint16_t kalman_q; uint8_t kalmanEnabled;
} gyroConfig_t;
const gyroConfig_t *gyroConfig(void);
uint32_t getLooptime(void);
uint32_t getGyroLooptime(void);
