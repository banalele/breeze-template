/**
 * @file appModule.hpp
 * @brief 应用层模块装配: 遥控器目标 -> 底盘 -> 电机.
 *
 * @copyright Copyright (c) 2026 RobotPilots-SZU.
 * @license SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <cstdint>


#include <chassis_omni.hpp>

#include "device.hpp"
#include "device_motor.hpp"

namespace breeze
{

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
 * @note 周期驱动由 TaskLayer 的 appFrame 负责, 这里不启动线程.
 */
inline void appModuleInit()
{
    /* rc 每 14 ms 推一次目标; 两次推送之间底盘沿用上一次的目标值. */
    rc.OutChassisTarget >> appChassis.Target;

    /* 电机反馈 -> 底盘. */
    appLfReport.in >> device::motor[device::CHASSIS_LF].Feedback;
    appLbReport.in >> device::motor[device::CHASSIS_LB].Feedback;
    appRfReport.in >> device::motor[device::CHASSIS_RF].Feedback;
    appRbReport.in >> device::motor[device::CHASSIS_RB].Feedback;

    appChassis.LeftFrontReport >> appLfReport.out;
    appChassis.LeftBehindReport >> appLbReport.out;
    appChassis.RightFrontReport >> appRfReport.out;
    appChassis.RightBehindReport >> appRbReport.out;

    /* 底盘力矩 -> 电机. */
    appChassis.LeftFrontTorque >> device::motor[device::CHASSIS_LF].Control;
    appChassis.LeftBehindTorque >> device::motor[device::CHASSIS_LB].Control;
    appChassis.RightFrontTorque >> device::motor[device::CHASSIS_RF].Control;
    appChassis.RightBehindTorque >> device::motor[device::CHASSIS_RB].Control;
}

} // namespace breeze
