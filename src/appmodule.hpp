#pragma once

#include <breeze/models/device.hpp>
#include <cstddef>
#include <cstdint>
#include <ramen.hpp>

#include "device.hpp"

namespace app
{
using breeze::device::MotorIndex;
using breeze::device::MotorReportFrom;
using breeze::device::motor;
using breeze::models::MotorReport;

/* 调试用: 最近一次拉取的拨盘反馈, 可在调试器/Live Watch 中直接观察. */
inline MotorReport shooter_feed_feedback_debug{};
} // namespace app

#pragma region Gimbal

#include <breeze/gimbal/yaw2_pitch2_pid.hpp>

namespace app
{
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

// 头部 Yaw (YAW_SMALL)
inline breeze::gimbal::PidParam headYawGyroAngle{
    .Kp = 20.0F, .Ki = 0.0F, .Kd = 0.0F, .LimitI = 0.0F,
    .InteralSeperation = 0.0F, .MaxOutput = 0.0F, .InputDeadband = 0.0F};
inline breeze::gimbal::PidParam headYawGyroSpeed{
    .Kp = 0.025F, .Ki = 0.0F, .Kd = 0.0F, .LimitI = 10.0F,
    .InteralSeperation = 0.0F, .MaxOutput = 10.0F, .InputDeadband = 0.0F};
inline breeze::gimbal::PidParam headYawMechanicalAngle{
    .Kp = 15.0F, .Ki = 0.0F, .Kd = 0.0F, .LimitI = 0.0F,
    .InteralSeperation = 0.0F, .MaxOutput = 0.0F, .InputDeadband = 0.0F};
inline breeze::gimbal::PidParam headYawMechanicalSpeed{
    .Kp = 0.015F, .Ki = 0.0F, .Kd = 0.0F, .LimitI = 10.0F,
    .InteralSeperation = 0.0F, .MaxOutput = 10.0F, .InputDeadband = 0.0F};
inline breeze::gimbal::PidParam headYawHoleAngle{
    .Kp = 15.0F, .Ki = 0.0F, .Kd = 0.0F, .LimitI = 0.0F,
    .InteralSeperation = 0.0F, .MaxOutput = 0.0F, .InputDeadband = 0.0F};
inline breeze::gimbal::PidParam headYawHoleSpeed{
    .Kp = 0.015F, .Ki = 0.0F, .Kd = 0.0F, .LimitI = 10.0F,
    .InteralSeperation = 0.0F, .MaxOutput = 10.0F, .InputDeadband = 0.0F};


// 机身 Yaw (YAW_BIG)
inline breeze::gimbal::PidParam bodyYawGyroAngle{
    .Kp = -20.F, .Ki = 0.0F, .Kd = 0.0F, .LimitI = 0.0F,
    .InteralSeperation = 0.0F, .MaxOutput = 0.0F, .InputDeadband = 0.0F};
inline breeze::gimbal::PidParam bodyYawGyroSpeed{
    .Kp = 0.03F, .Ki = 0.0F, .Kd = 0.0F, .LimitI = 10.0F,
    .InteralSeperation = 0.0F, .MaxOutput = 10.0F, .InputDeadband = 0.0F};
inline breeze::gimbal::PidParam bodyYawMechanicalAngle{
    .Kp = 20.F, .Ki = 0.0F, .Kd = 0.0F, .LimitI = 0.0F,
    .InteralSeperation = 0.0F, .MaxOutput = 0.0F, .InputDeadband = 0.0F};
inline breeze::gimbal::PidParam bodyYawMechanicalSpeed{
    .Kp = 0.02F, .Ki = 0.0F, .Kd = 0.0F, .LimitI = 10.0F,
    .InteralSeperation = 0.0F, .MaxOutput = 10.0F, .InputDeadband = 0.0F};
inline breeze::gimbal::PidParam bodyYawHoleAngle{
    .Kp = 20.F, .Ki = 0.0F, .Kd = 0.0F, .LimitI = 0.0F,
    .InteralSeperation = 0.0F, .MaxOutput = 0.0F, .InputDeadband = 0.0F};
inline breeze::gimbal::PidParam bodyYawHoleSpeed{
    .Kp = 0.03F, .Ki = 0.0F, .Kd = 0.0F, .LimitI = 10.0F,
    .InteralSeperation = 0.0F, .MaxOutput = 10.0F, .InputDeadband = 0.0F};

// 头部 Pitch (PITCH_SMALL)
inline breeze::gimbal::PidParam headPitchGyroAngle{
    .Kp = 22.F, .Ki = 7.0F, .Kd = 0.0F, .LimitI = 50.0F,
    .InteralSeperation = 0.0F, .MaxOutput = 100.0F, .InputDeadband = 0.0F};
inline breeze::gimbal::PidParam headPitchGyroSpeed{
    .Kp = 0.015F, .Ki = 0.00F, .Kd = 0.0F, .LimitI = 5.0F,
    .InteralSeperation = 0.0F, .MaxOutput = 10.0F, .InputDeadband = 0.0F};
inline breeze::gimbal::PidParam headPitchMechanicalAngle{
    .Kp = 20.0F, .Ki = 5.0F, .Kd = 0.0F, .LimitI = 5.0F,
    .InteralSeperation = 0.0F, .MaxOutput = 0.0F, .InputDeadband = 0.0F};
inline breeze::gimbal::PidParam headPitchMechanicalSpeed{
    .Kp = 0.015F, .Ki = 0.0F, .Kd = 0.0F, .LimitI = 10.0F,
    .InteralSeperation = 0.0F, .MaxOutput = 10.0F, .InputDeadband = 0.0F};
inline breeze::gimbal::PidParam headPitchHoleAngle{
    .Kp = 20.F, .Ki = 0.0F, .Kd = 0.0F, .LimitI = 0.0F,
    .InteralSeperation = 0.0F, .MaxOutput = 100.0F, .InputDeadband = 0.0F};
inline breeze::gimbal::PidParam headPitchHoleSpeed{
    .Kp = 0.01F, .Ki = 0.0F, .Kd = 0.0F, .LimitI = 10.0F,
    .InteralSeperation = 0.0F, .MaxOutput = 10.0F, .InputDeadband = 0.0F};

// 机身 Pitch (PITCH_BIG)
inline breeze::gimbal::PidParam bodyPitchMechanicalAngle{
    .Kp = 15.0F, .Ki = 2.0F, .Kd = 0.0F, .LimitI = 100.0F,
    .InteralSeperation = 0.0F, .MaxOutput = 500.0F, .InputDeadband = 0.0F};
inline breeze::gimbal::PidParam bodyPitchMechanicalSpeed{
    .Kp = 0.005F, .Ki = 0.0F, .Kd = 0.0F, .LimitI = 10.0F,
    .InteralSeperation = 0.0F, .MaxOutput = 10.0F, .InputDeadband = 0.0F};

inline breeze::gimbal::Yaw2Pitch2PidModule::Param gimbalParam{
	.HeadYaw = {{headYawGyroAngle, headYawGyroSpeed}, {headYawMechanicalAngle, headYawMechanicalSpeed}, {headYawHoleAngle, headYawHoleSpeed}},
	.BodyYaw = {{bodyYawGyroAngle, bodyYawGyroSpeed}, {bodyYawMechanicalAngle, bodyYawMechanicalSpeed}, {bodyYawHoleAngle, bodyYawHoleSpeed}},
	.HeadPitch = {{headPitchGyroAngle, headPitchGyroSpeed}, {headPitchMechanicalAngle, headPitchMechanicalSpeed}, {headPitchHoleAngle, headPitchHoleSpeed}},
	.BodyPitch = {.Mechanical = {bodyPitchMechanicalAngle, bodyPitchMechanicalSpeed}},
	.YawZero = {.HeadZero = {147.0F}, .BodyZero = {165.0F}},
	.BodyPitchZero = {.DownPitch = {-120.0F}, .UpPitch = {18.0F}},
};

inline breeze::gimbal::Yaw2Pitch2PidModule gimbal(gimbalParam);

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

#pragma endregion

#pragma region Shooter

#include <breeze/shooter/config.hpp>
#include <breeze/shooter/module.hpp>
#include <cstddef>

namespace app
{
inline const breeze::shooter::FricConfig ShooterFricConfig{
    .Direction = breeze::shooter::MotorDirection::Forward,
    .Pid =
        {
            .Kp = 6.0f,
            .Ki = 0.0f,
            .Kd = 0.0f,
            .InputDeadband = 0.0f,
            .MaxOutput = 16384.0f,
            .MaxIntegral = 200.0f,
            .InputIntegralSeparation = 0.0f,
        },
    .ReadyConfig =
        {
            .SpeedRatio = 0.10f,
            .MinTolerance = 5.0f,
            .MinTarget = 1.0f,
        },
};

/* Feed 配置保持原有版本。 */
inline const breeze::shooter::FeedConfig ShooterFeedConfig{
    .Direction = breeze::shooter::MotorDirection::Forward,
    .PositionPid =
        {
            .Kp = 15.0f,
            .Ki = 1.0f,
            .Kd = 0.0f,
            .InputDeadband = 0.0f,
            .MaxOutput = 1000.0f,
            .MaxIntegral = 5.0f,
            .InputIntegralSeparation = 0.0f,
        },
    .PositionSpeedPid =
        {
            .Kp = 1.2f,
            .Ki = 0.1f,
            .Kd = 0.0f,
            .InputDeadband = 0.0f,
            .MaxOutput = 2048.0f,
            .MaxIntegral = 200.0f,
            .InputIntegralSeparation = 0.0f,
        },
    .SpeedPid =
        {
            .Kp = 1.2f,
            .Ki = 0.1f,
            .Kd = 0.0f,
            .InputDeadband = 0.0f,
            .MaxOutput = 2048.0f,
            .MaxIntegral = 200.0f,
            .InputIntegralSeparation = 0.0f,
        },
    .Position = breeze::shooter::RelativeFeedPosition{
        .Step = 36.0f,
        .Reset =
            {
                .ResetSpeed = -200.0f,
                .ResetTimeOut = 1000,
            },
    },
    .Shoot =
        {
            .ShootTimeOut = 400,
            .HandleStuckReverseTimeout = 400,
            .HandleStuckReloadTimeout = 400,
            .PositionTolerance = 0.5f,
            .RetryMaxCount = 1,
        },
};
inline const breeze::shooter::ShooterConfig<2> ShooterConfig{
    .FricConf = {ShooterFricConfig, ShooterFricConfig},
    .FricReverseSpeed = 200.0f,
    .FeedConf = ShooterFeedConfig,
};

inline ramen::Pullable<MotorReport> shooterLeftFeedback{[](MotorReport& output) {
	breeze::device::MotorFeedback feedback{};
	motor[static_cast<int>(MotorIndex::SHOOT_L)].Feedback(feedback);
	output = MotorReportFrom(feedback);
}};

inline ramen::Pullable<MotorReport> shooterRightFeedback{[](MotorReport& output) {
	breeze::device::MotorFeedback feedback{};
	motor[static_cast<int>(MotorIndex::SHOOT_R)].Feedback(feedback);
	output = MotorReportFrom(feedback);
}};

inline ramen::Pullable<MotorReport> shooterFeedFeedback{[](MotorReport& output) {
	breeze::device::MotorFeedback feedback{};
	auto& dialMotor = motor[static_cast<int>(MotorIndex::DIAL_MOTOR)];
	dialMotor.Feedback(feedback);
	output = MotorReportFrom(feedback);
	const auto* lkFeedback = dialMotor.Lk()->get_single_data(dialMotor.Device());
	output.Angle.Value = static_cast<float>(lkFeedback->motorAngle) * 0.01f /
	                     dialMotor.GearRatio() * dialMotor.Config.Conversion.Direction;
	shooter_feed_feedback_debug = output;
}};

inline ramen::Pullable<bool> shooterLeftStuck{[](bool& output) {
	breeze::device::MotorFeedback feedback{};
	motor[static_cast<int>(MotorIndex::SHOOT_L)].Feedback(feedback);
	output = feedback.Stuck;
}};

inline ramen::Pullable<bool> shooterRightStuck{[](bool& output) {
	breeze::device::MotorFeedback feedback{};
	motor[static_cast<int>(MotorIndex::SHOOT_R)].Feedback(feedback);
	output = feedback.Stuck;
}};

inline ramen::Pullable<bool> shooterFeedStuck{[](bool& output) {
	breeze::device::MotorFeedback feedback{};
	motor[static_cast<int>(MotorIndex::DIAL_MOTOR)].Feedback(feedback);
	output = feedback.Stuck;
}};

inline breeze::shooter::Module<2> shooter{ShooterConfig};

inline void ConnectShoot(ramen::Pusher<>& moduleTick)
{
	moduleTick >> shooter.In.Tick;

	rc.OutShootTarget >> shooter.In.Command;
	for (std::size_t index = 0; index < rc.FricSpeedsTarget.size(); ++index)
	{
		rc.FricSpeedsTarget[index] >> shooter.In.FricTargetSpeeds[index];
	}
	rc.FeedSpeedTarget >> shooter.In.FeedTargetSpeed;

	shooter.In.FricFeedback[0] >> shooterLeftFeedback;
	shooter.In.FricFeedback[1] >> shooterRightFeedback;
	shooter.In.FeedFeedback >> shooterFeedFeedback;

	shooter.In.FricStuck[0] >> shooterLeftStuck;
	shooter.In.FricStuck[1] >> shooterRightStuck;
	shooter.In.FeedStuck >> shooterFeedStuck;

	shooter.Out.FricOutput[0] >> motor[static_cast<int>(MotorIndex::SHOOT_L)].Torque;
	shooter.Out.FricOutput[1] >> motor[static_cast<int>(MotorIndex::SHOOT_R)].Torque;
	shooter.Out.FeedOutput >> motor[static_cast<int>(MotorIndex::DIAL_MOTOR)].Torque;
}

} // namespace app

#pragma endregion

#pragma region gimbal2chassis

#include "gimbal2chassis.hpp"

namespace app
{
// 底盘跟随云台的角度环。误差单位为度，输出单位为度每秒，增益待实车整定。
inline const breeze::gimbal2chassis::Gimbal2Chassis::Param gimbal2ChassisParam{
    .ChassisGyroPid = breeze::gimbal2chassis::CyclePid{{
        .Kp = 10.0F,
        .Ki = 0.0F,
        .Kd = 0.0F,
        .LimitI = 0.0F,
        .InteralSeperation = 0.0F,
        .MaxOutput = 600.0F,
        .InputDeadband = 0.0F,
    }},
};

inline breeze::gimbal2chassis::Gimbal2Chassis appGimbal2Chassis{gimbal2ChassisParam};

inline void ConnectGimbal2Chassis(ramen::Pusher<>& moduleTick)
{
    rc.OutChassisTarget >> appGimbal2Chassis.InMachTarget;
    appGimbal2Chassis.Theta >> rc.MotorTheta;
    moduleTick >> appGimbal2Chassis.InTick;
}

} // namespace app

#pragma endregion

#pragma region Chassis

#include <breeze/chassis/chassis_omni.hpp>

namespace app
{
namespace chassis = breeze::chassis;
namespace device = breeze::device;
namespace models = breeze::models;

/* 底盘几何参数, 单位: m; 需按实车标定. */
inline constexpr chassis::Config appChassisCfg{
    .WheelRadius = {0.076F},   // 轮半径
    .ChassisRadius = {0.260F}, // 旋转半径
};

/*
 * 轮速环参数. 当前设备层 DJI 电机直接按电流码下发, 所以满量程取 ±16384;
 * Kp / Ki / Kd 与死区按实车整定.
 */
inline constexpr chassis::PidConfig appPidCfg{
    .Kp = 350.0F,
    .Ki = 0.0F,
    .Kd = 0.0F,
    .InputDeadband = 5.0F,   // <= 0 表示不启用
    .MaxIntegral = 8000.0F,     // <= 0 表示不限幅
    .IntegralSeparation = 0.0F,
    .MaxOutput = 16384.0F,   // <= 0 表示不限幅
};

/*
 * 默认全向轮组合: 车体向前时四个轮子转速都为正, 模块层不需要再翻转符号.
 * DirectionScale() 只对 Clockwise 返回 -1, 所以这里的"不取反"值是 CounterClockwise.
 * 单个电机的安装/接线反相已在设备层 Motor::Conversion.Direction 统一, 不要两边同时取反.
 */
inline constexpr chassis::WheelConfig appWheelCfg{
    .Direction = chassis::PositiveDirection::CounterClockwise,
    .SpeedPid = appPidCfg,
};

inline constexpr chassis::omni::MotorConfig appMotorCfg{
    .LeftFront = appWheelCfg,
    .LeftBehind = appWheelCfg,
    .RightFront = appWheelCfg,
    .RightBehind = appWheelCfg,
};

/* 底盘模块实例. */
inline chassis::omni::Module appChassis(appChassisCfg, appMotorCfg);

/* 设备层反馈 -> 模块 MotorReport: 输出轴 度/秒 换算成 rpm. */
inline models::MotorReport toMotorReport(const device::MotorFeedback& feedback)
{
    return models::MotorReport{
        .Angle = {feedback.Position},
        .Speed = {feedback.Speed / 6.0F},
        .Torque = {0.0F}, // 设备层给的是电流码, 无法还原成 N·m
        .Temperature = {static_cast<std::int16_t>(feedback.Temperature)},
    };
}

inline ramen::PullUnary<models::MotorReport, device::MotorFeedback> appLfReport{
    [](const device::MotorFeedback& feedback) { return toMotorReport(feedback); }};
inline ramen::PullUnary<models::MotorReport, device::MotorFeedback> appLbReport{
    [](const device::MotorFeedback& feedback) { return toMotorReport(feedback); }};
inline ramen::PullUnary<models::MotorReport, device::MotorFeedback> appRfReport{
    [](const device::MotorFeedback& feedback) { return toMotorReport(feedback); }};
inline ramen::PullUnary<models::MotorReport, device::MotorFeedback> appRbReport{
    [](const device::MotorFeedback& feedback) { return toMotorReport(feedback); }};

/**
 * @brief 装配模块间连接; 在 Device_Init() 之后调用一次.
 * @note 周期驱动由 传入的 moduleTick 负责, 这里不启动线程.
 */
inline void ConnectChassis(ramen::Pusher<>& moduleTick)
{
    moduleTick >> appChassis.InTick;
    appGimbal2Chassis.OutChassisTarget >> appChassis.Target;

    /* 电机反馈 -> 底盘. */
    appLfReport.in >> device::motor[static_cast<int>(MotorIndex::CHASSIS_LF)].Feedback;
    appLbReport.in >> device::motor[static_cast<int>(MotorIndex::CHASSIS_LB)].Feedback;
    appRfReport.in >> device::motor[static_cast<int>(MotorIndex::CHASSIS_RF)].Feedback;
    appRbReport.in >> device::motor[static_cast<int>(MotorIndex::CHASSIS_RB)].Feedback;

    appChassis.LeftFrontReport >> appLfReport.out;
    appChassis.LeftBehindReport >> appLbReport.out;
    appChassis.RightFrontReport >> appRfReport.out;
    appChassis.RightBehindReport >> appRbReport.out;

    /* 底盘力矩 -> 电机. */
    appChassis.LeftFrontTorque >> device::motor[static_cast<int>(MotorIndex::CHASSIS_LF)].Control;
    appChassis.LeftBehindTorque >> device::motor[static_cast<int>(MotorIndex::CHASSIS_LB)].Control;
    appChassis.RightFrontTorque >> device::motor[static_cast<int>(MotorIndex::CHASSIS_RF)].Control;
    appChassis.RightBehindTorque >> device::motor[static_cast<int>(MotorIndex::CHASSIS_RB)].Control;
}

} // namespace app

#pragma endregion
