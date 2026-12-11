/**
 * @file atom_imu.cpp
 * @brief ATOM-IMU 设备封装: UART 中断收数, 解析线程解包, 自旋锁保护快照.
 *
 * @copyright Copyright (c) 2026 RobotPilots-SZU
 * @license SPDX-License-Identifier: Apache-2.0
 */

#include "atom_imu.hpp"
#include "atom_imu_protocol.hpp"

#include <new>
#include <numbers>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(atom_imu, LOG_LEVEL_INF);

namespace breeze::sensors
{
namespace
{
/* 2000000 baud 下约 16 ms 的数据量, 中断写、解析线程读. */
constexpr std::size_t PIPE_SIZE = 4096;
constexpr std::size_t DMA_BUFFER_SIZE = 256;
constexpr std::size_t PARSER_STACK_SIZE = 2048;
constexpr std::size_t READ_CHUNK_SIZE = 128;
constexpr float RAD_TO_DEG = 180.0F / std::numbers::pi_v<float>;
} // namespace

// NOLINTNEXTLINE(cppcoreguidelines-pro-type-member-init)
struct AtomImu::Impl
{
	const device* Uart{};
	Param Config;
	detail::AtomImuStream Stream;
	k_spinlock Lock{};
	breeze::models::ImuAngularReport Latest{};

	k_pipe Pipe{};
	std::uint8_t PipeBuffer[PIPE_SIZE]{};
	alignas(32) std::uint8_t DmaBufferA[DMA_BUFFER_SIZE]{};
	alignas(32) std::uint8_t DmaBufferB[DMA_BUFFER_SIZE]{};
	std::uint8_t* SpareDmaBuffer = nullptr;

	bool Running = false;
	k_thread Thread{};
	K_KERNEL_STACK_MEMBER(Stack, PARSER_STACK_SIZE);

	/**
	 * @brief UART 异步事件回调（中断上下文）.
	 * @note 只搬运字节, 不解包; 解包在解析线程完成.
	 */
	static void uart_callback(const device* dev, uart_event* event, void* userData)
	{
		auto& self = *static_cast<Impl*>(userData);
		switch (event->type)
		{
		case UART_RX_RDY:
		{
			std::size_t written = 0;
			// k_pipe_write 可能部分写入; 中断内不能阻塞, 管道满就丢弃本块剩余字节.
			while (written < event->data.rx.len)
			{
				const int count = k_pipe_write(
				    &self.Pipe,
				    &event->data.rx.buf[event->data.rx.offset + written],
				    event->data.rx.len - written,
				    K_NO_WAIT);
				if (count < 0)
				{
					break;
				}
				written += static_cast<std::size_t>(count);
			}
			break;
		}
		case UART_RX_BUF_REQUEST:
			if (self.SpareDmaBuffer != nullptr)
			{
				std::uint8_t* buffer = self.SpareDmaBuffer;
				self.SpareDmaBuffer = nullptr;
				(void)uart_rx_buf_rsp(dev, buffer, DMA_BUFFER_SIZE);
			}
			break;
		case UART_RX_BUF_RELEASED:
			self.SpareDmaBuffer = event->data.rx_buf.buf;
			break;
		case UART_RX_DISABLED:
			/* 重新开始: A 交给驱动, B 留作备用. */
			self.SpareDmaBuffer = self.DmaBufferB;
			(void)uart_rx_enable(dev, self.DmaBufferA, DMA_BUFFER_SIZE, 0);
			break;
		default:
			break;
		}
	}

	static void encode_thread(void* arg1, void* arg2, void* arg3)
	{
		ARG_UNUSED(arg2);
		ARG_UNUSED(arg3);
		static_cast<Impl*>(arg1)->Run();
	}

	void Run()
	{
		std::uint8_t chunk[READ_CHUNK_SIZE];
		while (true)
		{
			// 有 1 字节即唤醒, 避免空转.
			const int count = k_pipe_read(&Pipe, chunk, sizeof(chunk), K_FOREVER);
			if (count <= 0)
			{
				continue;
			}
			detail::AtomImuFrame frame{};
			if (Stream.Push(chunk, static_cast<std::size_t>(count), frame) > 0)
			{
				Publish(frame);
			}
		}
	}

	void Publish(const detail::AtomImuFrame& frame)
	{
		const breeze::models::ImuAngularReport report{
		    .Yaw = {frame.Euler[2] * RAD_TO_DEG},
		    .Roll = {frame.Euler[0] * RAD_TO_DEG},
		    .Pitch = {frame.Euler[1] * RAD_TO_DEG},
		    .YawRate = {frame.Gyro[2] * RAD_TO_DEG},
		    .RollRate = {frame.Gyro[0] * RAD_TO_DEG},
		    .PitchRate = {frame.Gyro[1] * RAD_TO_DEG},
		};
		const k_spinlock_key_t key = k_spin_lock(&Lock);
		Latest = report;
		k_spin_unlock(&Lock, key);
	}

	breeze::models::ImuAngularReport Report()
	{
		const k_spinlock_key_t key = k_spin_lock(&Lock);
		const auto snapshot = Latest;
		k_spin_unlock(&Lock, key);
		return snapshot;
	}

	int Start()
	{
		if (Running)
		{
			return 0;
		}

		Stream.Reset();
		{
			const k_spinlock_key_t key = k_spin_lock(&Lock);
			Latest = {};
			k_spin_unlock(&Lock, key);
		}

		k_pipe_init(&Pipe, PipeBuffer, sizeof(PipeBuffer));
		SpareDmaBuffer = DmaBufferB;

		int ret = uart_callback_set(Uart, &uart_callback, this);
		if (ret < 0)
		{
			LOG_ERR("ATOM-IMU: uart_callback_set failed (%d)", ret);
			return ret;
		}

		// 先起解析线程, 再开接收, 保证中断写入的字节一定有人取走.
		k_thread_create(&Thread, Stack, K_KERNEL_STACK_SIZEOF(Stack), &encode_thread, this, nullptr,
		                nullptr, Config.ThreadPriority, 0, K_NO_WAIT);
		(void)k_thread_name_set(&Thread, "atom_imu");

		ret = uart_rx_enable(Uart, DmaBufferA, DMA_BUFFER_SIZE, 0);
		if (ret < 0)
		{
			LOG_ERR("ATOM-IMU: uart_rx_enable failed (%d)", ret);
			return ret;
		}

		Running = true;
		LOG_INF("ATOM-IMU started on %s", Uart->name);
		return 0;
	}

	void Stop()
	{
		if (!Running)
		{
			return;
		}
		(void)uart_rx_disable(Uart);
		k_thread_abort(&Thread);
	}
};

AtomImu::AtomImu(const device* uart) : AtomImu(uart, Param{}) {}

// NOLINTNEXTLINE(cppcoreguidelines-pro-type-member-init)
AtomImu::AtomImu(const device* uart, const Param& param)
    : OutAngular([this](auto& out) { out = _impl.Report(); }),
      _impl(*new (_storage) Impl{.Uart = uart, .Config = param})
{
	static_assert(sizeof(Impl) <= IMPL_SIZE);
	static_assert(alignof(Impl) <= IMPL_ALIGN);
}

int AtomImu::Start() { return _impl.Start(); }

AtomImu::~AtomImu()
{
	_impl.Stop();
	_impl.~Impl();
}

} // namespace breeze::sensors
