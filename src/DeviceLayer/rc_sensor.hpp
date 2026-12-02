#pragma once

#include <drivers/remote/rc_common.h>
#include <zephyr/device.h>

namespace breeze::device
{

/**
 * @brief 全局遥控器 device（驱动交出的 sensor）
 * @note RcSensor_Init() 之前为 nullptr；is_online 由驱动心跳维护
 */
extern rc_sensor_t *rc_sensor;

/**
 * @brief 初始化遥控器：取驱动 sensor，并挂上组帧 / 解析线程
 * @note 只供 Device_Init() 调用
 */
int RcSensor_Init();

} // namespace breeze::device
