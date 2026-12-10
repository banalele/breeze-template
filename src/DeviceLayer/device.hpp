#pragma once
#include "rtt.h"
#include "iwdg.h"
#include "device_motor.hpp"
#include "rc.hpp"
#include <breeze/models/device.hpp>
#include <breeze/sensors/imu.hpp>
#include <drivers/remote.h>

int Device_Init(void);

/* 板级 DTS 中的 BMI088 两个子设备。 */
extern breeze::sensors::Imu headImu;

/* 供周期 FrameProvider 连接的 IMU 更新入口。 */
extern ramen::Pushable<> imu_tick;

/* 调试用: 最近一次 IMU 姿态, 每个传感器帧刷新, 可在调试器/Live Watch 中直接观察。 */
extern breeze::models::ImuAngularReport imu_report;

/* VT13 遥控器输入，由 rcFrame 周期驱动。 */
extern breeze::device::Rc rc;

extern const struct device *iwdg_dev;  /* 外部只读，初始化后在 device.cpp 中赋值 */
extern const struct device *remote_dev; /* VT13 遥控器设备 */
