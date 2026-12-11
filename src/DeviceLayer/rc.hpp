/**
 * @file rc.hpp
 * @brief 遥控器输入封装.
 *
 * @copyright Copyright (c) 2026 RobotPilots-SZU.
 * @license SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <breeze/models/control.hpp>

#include <cstddef>
#include <ramen.hpp>
#include <zephyr/device.h>

namespace breeze::device
{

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
		float MaxLinearSpeed = 3.0F;
		/// 右摇杆满量程 (±660) 对应的自转速度, 单位 deg/s.
		float MaxCycleSpeed = 540.0F;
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
	 * @brief 底盘速度目标, 附带遥控器在线状态.
	 * @note 离线或数据无效时发布全零目标与 Workstate::Offline.
	 */
	ramen::Pusher<models::ChassisCmd, models::Workstate> OutChassisTarget;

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
	static constexpr std::size_t IMPL_SIZE = 512;

	alignas(std::max_align_t) std::byte _storage[IMPL_SIZE];
	struct Impl;
	Impl& _impl;
};

} // namespace breeze::device
