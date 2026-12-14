#include "device_motor.hpp"

#include <zephyr/devicetree.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(device_motor, LOG_LEVEL_INF);

namespace breeze::device
{

namespace
{

/*
 * DM 的 tq-max 在设备树中按 1000 倍定点数保存，例如 10000 表示 10 N·m。
 * 这样满量程和设备树保持一致，Motor::Init() 也能得到正确的堵转阈值。
 */
#define DM_MAX_OUTPUT(node_id) (static_cast<float>(DT_PROP(node_id, tq_max)) / 1000.0f)

} // namespace

Motor motor[static_cast<int>(MotorIndex::MOTOR_COUNT)] = {
	Motor{MotorConfig{
		BREEZE_MOTOR_DT(DT_NODELABEL(chassis_lf)),
		.Conversion = {.MaxOutput = 16384.0f, .Direction = -1.0f},
	}},
	Motor{MotorConfig{
		BREEZE_MOTOR_DT(DT_NODELABEL(chassis_lb)),
		.Conversion = {.MaxOutput = 16384.0f, .Direction = -1.0f},
	}},
	Motor{MotorConfig{
		BREEZE_MOTOR_DT(DT_NODELABEL(chassis_rb)),
		.Conversion = {.MaxOutput = 16384.0f, .Direction = 1.0f},
	}},
	Motor{MotorConfig{
		BREEZE_MOTOR_DT(DT_NODELABEL(chassis_rf)),
		.Conversion = {.MaxOutput = 16384.0f, .Direction = 1.0f},
	}},
	Motor{MotorConfig{
		BREEZE_MOTOR_DT(DT_NODELABEL(yaw_big)),
		.Conversion = {.MaxOutput = DM_MAX_OUTPUT(DT_NODELABEL(yaw_big)), .Direction = -1.0f},
	}},
	Motor{MotorConfig{
		BREEZE_MOTOR_DT(DT_NODELABEL(dial_motor)),
		.LkMode = LkControlMode::Single,
		.Conversion = {.MaxOutput = 2048.0f, .Direction = 1.0f},
	}},
	Motor{MotorConfig{
		BREEZE_MOTOR_DT(DT_NODELABEL(shoot_l)),
		.Conversion = {.MaxOutput = 16384.0f, .Direction = 1.0f},
	}},
	Motor{MotorConfig{
		BREEZE_MOTOR_DT(DT_NODELABEL(shoot_r)),
		.Conversion = {.MaxOutput = 16384.0f, .Direction = -1.0f},
	}},
	Motor{MotorConfig{
		BREEZE_MOTOR_DT(DT_NODELABEL(pitch_big)),
		.Conversion = {.MaxOutput = DM_MAX_OUTPUT(DT_NODELABEL(pitch_big)), .Direction = -1.0f},
	}},
	Motor{MotorConfig{
		BREEZE_MOTOR_DT(DT_NODELABEL(pitch_small)),
		.Conversion = {.MaxOutput = DM_MAX_OUTPUT(DT_NODELABEL(pitch_small)), .Direction = 1.0f},
	}},
	Motor{MotorConfig{
		BREEZE_MOTOR_DT(DT_NODELABEL(yaw_small)),
		.Conversion = {.MaxOutput = DM_MAX_OUTPUT(DT_NODELABEL(yaw_small)), .Direction = 1.0f},
	}},
};

int Motor_Init(void)
{
	static const char *const motor_names[static_cast<int>(
		MotorIndex::MOTOR_COUNT)] = {
		"chassis_lf", "chassis_lb", "chassis_rb", "chassis_rf", "yaw_big",
		"dial_motor", "shoot_l", "shoot_r", "pitch_big", "pitch_small", "yaw_small",
	};

	int first_error = 0;
	for (int i = 0; i < static_cast<int>(MotorIndex::MOTOR_COUNT); ++i)
	{
		const int ret = motor[i].Init();
		if ((ret != 0) && (ret != -EALREADY))
		{
			LOG_ERR("motor %s initialization failed: %d", motor_names[i], ret);
			if (first_error == 0)
			{
				first_error = ret;
			}
		}
	}

	return first_error;
}

} // namespace breeze::device

#undef DM_MAX_OUTPUT
