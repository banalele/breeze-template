#pragma once
#include "rtt.h"
#include "iwdg.h"
#include "device_motor.hpp"
#include <breeze/models/device.hpp>
#include <breeze/sensors/imu.hpp>
#include <drivers/remote.h>

int Device_Init(void);

/* 板级 DTS 中的 BMI088 两个子设备。 */
extern breeze::sensors::Imu imu;

/* 供周期 FrameProvider 连接的 IMU 更新入口。 */
extern ramen::Pushable<> imu_tick;

/* IMU 的周期更新和姿态读取入口。实现内部串行化，避免更新任务和监视任务
 * 同时访问 Imu 的解算状态。 */
void Device_ImuTick(void);
breeze::models::ImuAngularReport Device_ImuReadAngular(void);

extern const struct device *iwdg_dev;  /* 外部只读，初始化后在 device.cpp 中赋值 */
extern const struct device *remote_dev; /* VT13 遥控器设备 */
