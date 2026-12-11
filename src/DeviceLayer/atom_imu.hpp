/**
 * @file atom_imu.hpp
 * @brief ATOM-IMU (串口 2 Mbit/s, 64 字节帧) 设备封装.
 *
 * @copyright Copyright (c) 2026 RobotPilots-SZU
 * @license SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <breeze/models/device.hpp>
#include <cstddef>
#include <cstdint>
#include <ramen.hpp>
#include <zephyr/device.h>

namespace breeze::sensors
{

/**
 * @brief ATOM-IMU 成品陀螺仪.
 *
 * 串口中断只负责搬运数据: UART 异步回调把 DMA 收到的字节写入内部管道,
 * Start() 启动的解析线程阻塞取出并解包. 姿态直接来自模块内部解算,
 * 欧拉角由弧度转为度, 角速度由 rad/s 转为 °/s. Yaw 为模块原始航向, 不做启动归零.
 *
 * Start 由调用方在线程上下文调用一次; OutAngular 可跨线程拉取,
 * 内部用自旋锁拷贝快照, 不触发采样.
 */
class AtomImu
{
public:
	struct Param
	{
		/// 解析线程优先级, 应用侧通常传 proc_UpdateTaskPriority.
		std::int32_t ThreadPriority = 2;
	};

	/**
	 * @brief 最近一帧姿态快照.
	 * 读取时只拷贝缓存, 不触发采样; 尚未收到有效帧时字段保持 0.
	 */
	ramen::Pullable<breeze::models::ImuAngularReport> OutAngular;

	/**
	 * @brief 构造 ATOM-IMU, 使用默认参数.
	 * @param uart 已配置好波特率的串口设备 (需 CONFIG_UART_ASYNC_API).
	 */
	explicit AtomImu(const struct device* uart);

	/**
	 * @brief 构造 ATOM-IMU.
	 * @param uart 已配置好波特率的串口设备 (需 CONFIG_UART_ASYNC_API).
	 * @param param 参数.
	 */
	AtomImu(const struct device* uart, const Param& param);
	~AtomImu();
	AtomImu(const AtomImu&) = delete;
	AtomImu& operator=(const AtomImu&) = delete;
	AtomImu(AtomImu&&) = delete;
	AtomImu& operator=(AtomImu&&) = delete;

	/**
	 * @brief 注册串口回调、启动 DMA 接收与解析线程.
	 * @note 调用前须确保串口已就绪, 由设备层在初始化阶段检查.
	 * @return 0 成功; 负值为注册回调/启动接收失败.
	 */
	int Start();

private:
	static constexpr std::size_t IMPL_SIZE = 8192;
	/* 线程栈对象要求 MPU 区域对齐 (ARM 上 128 字节). */
	static constexpr std::size_t IMPL_ALIGN = 128;

	alignas(IMPL_ALIGN) std::byte _storage[IMPL_SIZE];
	struct Impl;
	Impl& _impl;
};

} // namespace breeze::sensors
