#pragma once
#include "rtt.h"
#include "iwdg.h"
#include "imu.hpp"

int Device_Init(void);

extern const struct device *iwdg_dev;  /* 外部只读，初始化后在 device.cpp 中赋值 */

extern app::sensors::Imu imu_dev;
