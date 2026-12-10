#pragma once

#include "motor.hpp"

/**
 * @brief 初始化设备树中声明的全部 CAN 电机。
 *
 * 电机的 CAN 总线、收发 ID、编码器和减速比由设备树提供；协议相关的
 * 统一换算参数在 device_motor.cpp 中按电机类型补齐。
 */
int Motor_Init(void);

namespace breeze::device
{

enum MotorIndex
{
	CHASSIS_LF,
	CHASSIS_LB,
	CHASSIS_RB,
	CHASSIS_RF,
	YAW_BIG,
	DIAL_MOTOR,
	SHOOT_L,
	SHOOT_R,
	PITCH_BIG,
	PITCH_SMALL,
	YAW_SMALL,
	MOTOR_COUNT,
};

extern Motor motor[MOTOR_COUNT];

} // namespace breeze::device
