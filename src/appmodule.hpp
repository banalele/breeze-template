#pragma once

#include <breeze/gimbal/yaw2_pitch2_pid.hpp>
#include <breeze/models/device.hpp>
#include <cstdint>
#include <ramen.hpp>

#include "device.hpp"

namespace app
{
using breeze::device::MotorIndex;
using breeze::device::motor;
using breeze::models::MotorReport;

inline MotorReport MotorReportFrom(const breeze::device::MotorFeedback& feedback)
{
	return {
	    .Encoder = {.Encode = feedback.Encoder},
	    .Angle = {.Value = feedback.Position},
	    .Speed = {.Value = feedback.Speed / 6.0F},
	    .Temperature = {.Value = static_cast<std::int16_t>(feedback.Temperature)},
	};
}

inline ramen::Pullable<MotorReport> headYawFeedback{[](MotorReport& output) {
	breeze::device::MotorFeedback feedback{};
	motor[static_cast<int>(MotorIndex::YAW_SMALL)].Feedback(feedback);
	output = MotorReportFrom(feedback);
}};

inline ramen::Pullable<MotorReport> bodyYawFeedback{[](MotorReport& output) {
	breeze::device::MotorFeedback feedback{};
	motor[static_cast<int>(MotorIndex::YAW_BIG)].Feedback(feedback);
	output = MotorReportFrom(feedback);
}};

inline ramen::Pullable<MotorReport> headPitchFeedback{[](MotorReport& output) {
	breeze::device::MotorFeedback feedback{};
	motor[static_cast<int>(MotorIndex::PITCH_SMALL)].Feedback(feedback);
	output = MotorReportFrom(feedback);
}};

inline ramen::Pullable<MotorReport> bodyPitchFeedback{[](MotorReport& output) {
	breeze::device::MotorFeedback feedback{};
	motor[static_cast<int>(MotorIndex::PITCH_BIG)].Feedback(feedback);
	output = MotorReportFrom(feedback);
}};

inline breeze::gimbal::Yaw2Pitch2PidModule gimbal({
	.HeadYaw = {
		.Gyro = {
			.Angle = {
				.Kp = 20.0F, .Ki = 0.0F, .Kd = 0.0F, .LimitI = 0.0F,
				.InteralSeperation = 0.0F, .MaxOutput = 0.0F, .InputDeadband = 0.0F,
			},
			.Speed = {
				.Kp = 0.025F, .Ki = 0.0F, .Kd = 0.0F, .LimitI = 10.0F,
				.InteralSeperation = 0.0F, .MaxOutput = 10.0F, .InputDeadband = 0.0F,
			},
		},
		.Mechanical = {
			.Angle = {
				.Kp = 15.0F, .Ki = 0.0F, .Kd = 0.0F, .LimitI = 0.0F,
				.InteralSeperation = 0.0F, .MaxOutput = 0.0F, .InputDeadband = 0.0F,
			},
			.Speed = {
				.Kp = 0.015F, .Ki = 0.0F, .Kd = 0.0F, .LimitI = 10.0F,
				.InteralSeperation = 0.0F, .MaxOutput = 10.0F, .InputDeadband = 0.0F,
			},
		},
		.Hole = {
			.Angle = {
				.Kp = 15.0F, .Ki = 0.0F, .Kd = 0.0F, .LimitI = 0.0F,
				.InteralSeperation = 0.0F, .MaxOutput = 0.0F, .InputDeadband = 0.0F,
			},
			.Speed = {
				.Kp = 0.015F, .Ki = 0.0F, .Kd = 0.0F, .LimitI = 10.0F,
				.InteralSeperation = 0.0F, .MaxOutput = 10.0F, .InputDeadband = 0.0F,
			},
		},
	},
	.BodyYaw = {
		.Gyro = {
			.Angle = {
				.Kp = -10.F, .Ki = 0.0F, .Kd = 0.0F, .LimitI = 0.0F,
				.InteralSeperation = 0.0F, .MaxOutput = 0.0F, .InputDeadband = 0.0F,
			},
			.Speed = {
				.Kp = 0.03F, .Ki = 0.0F, .Kd = 0.0F, .LimitI = 10.0F,
				.InteralSeperation = 0.0F, .MaxOutput = 10.0F, .InputDeadband = 0.0F,
			},
		},
		.Mechanical = {
			.Angle = {
				.Kp = 20.F, .Ki = 0.0F, .Kd = 0.0F, .LimitI = 0.0F,
				.InteralSeperation = 0.0F, .MaxOutput = 0.0F, .InputDeadband = 0.0F,
			},
			.Speed = {
				.Kp = 0.02F, .Ki = 0.0F, .Kd = 0.0F, .LimitI = 10.0F,
				.InteralSeperation = 0.0F, .MaxOutput = 10.0F, .InputDeadband = 0.0F,
			},
		},
		.Hole = {
			.Angle = {
				.Kp = 20.F, .Ki = 0.0F, .Kd = 0.0F, .LimitI = 0.0F,
				.InteralSeperation = 0.0F, .MaxOutput = 0.0F, .InputDeadband = 0.0F,
			},
			.Speed = {
				.Kp = 0.03F, .Ki = 0.0F, .Kd = 0.0F, .LimitI = 10.0F,
				.InteralSeperation = 0.0F, .MaxOutput = 10.0F, .InputDeadband = 0.0F,
			},
		},
	},
	.HeadPitch = {
		.Gyro = {
			.Angle = {
				.Kp = 22.F, .Ki = 7.0F, .Kd = 0.0F, .LimitI = 50.0F,
				.InteralSeperation = 0.0F, .MaxOutput = 100.0F, .InputDeadband = 0.0F,
			},
			.Speed = {
				.Kp = 0.015F, .Ki = 0.00F, .Kd = 0.0F, .LimitI = 5.0F,
				.InteralSeperation = 0.0F, .MaxOutput = 10.0F, .InputDeadband = 0.0F,
			},
		},
		.Mechanical = {
			.Angle = {
				.Kp = 20.0F, .Ki = 5.0F, .Kd = 0.0F, .LimitI = 5.0F,
				.InteralSeperation = 0.0F, .MaxOutput = 0.0F, .InputDeadband = 0.0F,
			},
			.Speed = {
				.Kp = 0.015F, .Ki = 0.0F, .Kd = 0.0F, .LimitI = 10.0F,
				.InteralSeperation = 0.0F, .MaxOutput = 10.0F, .InputDeadband = 0.0F,
			},
		},
		.Hole = {
			.Angle = {
				.Kp = 20.F, .Ki = 0.0F, .Kd = 0.0F, .LimitI = 0.0F,
				.InteralSeperation = 0.0F, .MaxOutput = 100.0F, .InputDeadband = 0.0F,
			},
			.Speed = {
				.Kp = 0.01F, .Ki = 0.0F, .Kd = 0.0F, .LimitI = 10.0F,
				.InteralSeperation = 0.0F, .MaxOutput = 10.0F, .InputDeadband = 0.0F,
			},
		},
	},
	.BodyPitch = {
		.Mechanical = {
			.Angle = {
				.Kp = 15.0F, .Ki = 2.0F, .Kd = 0.0F, .LimitI = 100.0F,
				.InteralSeperation = 0.0F, .MaxOutput = 500.0F, .InputDeadband = 0.0F,
			},
			.Speed = {
				.Kp = 0.005F, .Ki = 0.0F, .Kd = 0.0F, .LimitI = 10.0F,
				.InteralSeperation = 0.0F, .MaxOutput = 10.0F, .InputDeadband = 0.0F,
			},
		},
	},
	.YawZero = {.HeadZero = {147.0F}, .BodyZero = {165.0F}},
	.BodyPitchZero = {.DownPitch = {-120.0F}, .UpPitch = {18.0F}},
});

inline void ConnectGimbal(ramen::Pusher<>& moduleTick)
{
	moduleTick >> gimbal.InTick;

	gimbal.InHeadImu >> headImu.OutAngular;
	gimbal.InBodyImu >> bodyImu.OutAngular;

	gimbal.InHeadYawMotor >> headYawFeedback;
	gimbal.InBodyYawMotor >> bodyYawFeedback;
	gimbal.InHeadPitchMotor >> headPitchFeedback;
	gimbal.InBodyPitchMotor >> bodyPitchFeedback;

	gimbal.OutHeadYawMotor >> motor[static_cast<int>(MotorIndex::YAW_SMALL)].Control;
	gimbal.OutBodyYawMotor >> motor[static_cast<int>(MotorIndex::YAW_BIG)].Control;
	gimbal.OutHeadPitchMotor >> motor[static_cast<int>(MotorIndex::PITCH_SMALL)].Control;
	gimbal.OutBodyPitchMotor >> motor[static_cast<int>(MotorIndex::PITCH_BIG)].Control;

	rc.OutGimbalTarget >> gimbal.InMachTarget;
}

} // namespace app
