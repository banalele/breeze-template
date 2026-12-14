#pragma once

#include "motor.hpp"

/**
 * @brief 电机索引.
 * @note 模板只声明实例, 具体实例由应用按自己的设备树与配置定义.
 */
namespace breeze::device
{

enum class MotorIndex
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
int Motor_Init(void);

extern Motor motor[static_cast<int>(MotorIndex::MOTOR_COUNT)];

} // namespace breeze::device
