#pragma once
#include "rtt.h"
#include "iwdg.h"
#include "device_motor.hpp"
#include "rc.hpp"
#include <breeze/models/device.hpp>
#include "atom_imu.hpp"
#include <breeze/sensors/imu.hpp>
#include <drivers/remote.h>

int Device_Init(void);

/* 板级 DTS 中的 BMI088 两个子设备。 */
extern breeze::sensors::Imu bodyImu;

/* 头部 IMU: 板级 DTS 的 usart10 上的 ATOM-IMU, 串口中断收数并解包。 */
extern breeze::sensors::AtomImu headImu;

/* 供周期 FrameProvider 连接的 IMU 更新入口。 */
extern ramen::Pushable<> imu_tick;

/* VT13 遥控器输入，由 rcFrame 周期驱动。 */
extern breeze::device::Rc rc;

extern const struct device *iwdg_dev;  /* 外部只读，初始化后在 device.cpp 中赋值 */
extern const struct device *remote_dev; /* VT13 遥控器设备 */
