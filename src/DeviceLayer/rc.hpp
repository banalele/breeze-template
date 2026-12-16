/**
 * @file rc.hpp
 * @brief 遥控器输入封装.
 *
 * @copyright Copyright (c) 2026 RobotPilots-SZU.
 * @license SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <breeze/models/control.hpp>
#include <breeze/models/device.hpp>

#include <cstddef>
#include <etl/array.h>
#include <ramen.hpp>
#include <zephyr/device.h>

#include "device_motor.hpp"

namespace breeze::device
{

constexpr float CHANNEL_LIMIT = 660.0F;
// 云台模块暂未启用，先注释保证编译
// /* 云台 Gyro 模式每周期最大步进, 单位: 度. */
// constexpr float YAW_STEP = 1.0F;
// constexpr float PITCH_STEP = 0.2F;
// /* 云台水平时陀螺仪安全 Pitch 范围 */
// constexpr float SAFE_IMU_PITCH_MIN = -20.0F;
// constexpr float SAFE_IMU_PITCH_MAX = 50.0F;
/**
 * @brief 遥控器输入.
 *
 * InTick 由外部周期驱动, 每次调用 remote_read() 收集一份快照并发布目标.
 * InTick、OutChassisTarget 要求串行访问; OutOnline 可跨线程读取.
 */
class Rc
{
public:

	struct Param
	{
		/// 摇杆满量程 (±660) 对应的线速度, 单位 m/s.
		float ChassisMaxLinearSpeed = 3.0F;
		/// 右摇杆满量程 (±660) 对应的自转速度, 单位 deg/s.
		float ChassisMaxCycleSpeed = 540.0F;
		/// 摩擦轮目标转速, 单位 rpm.
		models::Rpm<float> FirSpeed{.Value = 1000.0F};
		/// 拨盘连发目标角速度, 单位 °/s.
		float FeedSpeed = 360.0F;
		// 云台模块暂未启用，先注释保证编译
		// float BodyYawZero = 165.0F;
		// float HeadYawZero = 147.0F;
		// float UpPitch = 18.0F;
		// float DownPitch = -122.0F;
		// float HeadPitchDownZero = -53.0F;
		// float HeadPitchUpZero = 17.0F;
		// /// 头部 Pitch 机械上限, 单位 deg.
		// float HeadPitchUpLimit =  66.0F;
		// /// 头部 Pitch 机械下限, 单位 deg.
		// float HeadPitchDownLimit = -4.0F;
	};

	/**
	 * @brief 周期更新入口.
	 */
	ramen::Pushable<> InTick;
	/**
	 * @brief 遥控器当前是否在线且数据有效.
	 */
	ramen::Pullable<bool> OutOnline;
	/**
	 * @brief 底盘速度目标.
	 * @note 离线或数据无效时发布全零目标.
	 */
	// ramen::Pusher<models::ChassisCmd，models::Workstate> OutChassisTarget;

	// 云台模块暂未启用，先注释保证编译
	// ramen::Pusher<models::GimbalCmd> OutGimbalTarget;

	ramen::Pusher<breeze::models::FiringIntent> OutShootTarget{};                        ///< 发射意图(无单位), 由应用层决定唤醒、待命或发射
	etl::array<ramen::Pusher<breeze::models::Rpm<float>>, 2> FricSpeedsTarget{}; ///< 摩擦轮逐轮目标转速, 单位 rpm, 非负
	ramen::Pusher<float> FeedSpeedTarget{};                                              ///< 拨盘连发目标角速度, 单位 °/s, 非负; 0 表示暂停连发
	/**
	 * @brief 电机反馈输入, 按 MotorIndex 数值索引, 在 InTick 中拉取.
	 */
	ramen::Puller<MotorFeedback> InMotorFeedback[static_cast<int>(MotorIndex::MOTOR_COUNT)];
	// 云台模块暂未启用，先注释保证编译
	// /**
	//  * @brief 头部 IMU 姿态输入, 在 InTick 中拉取.
	//  */
	// ramen::Puller<models::ImuAngularReport> InHeadImu;
	// /**
	//  * @brief 机身 IMU 姿态输入, 在 InTick 中拉取.
	//  */
	// ramen::Puller<models::ImuAngularReport> InBodyImu;
	/**
	 * @brief 构造遥控器输入.
	 * @param remote 遥控器设备, 可为空; 未就绪时按离线处理.
	 * @param param 映射参数.
	 */
	explicit Rc(const struct device* remote);
	Rc(const struct device* remote, const Param& param);
	~Rc();
	Rc(const Rc&) = delete;
	Rc& operator=(const Rc&) = delete;
	Rc(Rc&&) = delete;
	Rc& operator=(Rc&&) = delete;

private:
	static constexpr std::size_t IMPL_SIZE = 640;

	alignas(std::max_align_t) std::byte _storage[IMPL_SIZE];
	struct Impl;
	Impl& _impl;
};

} // namespace breeze::device
