/**
 * @file atom_imu_protocol.hpp
 * @brief ATOM-IMU 串口协议解包, 移植自 imu_ekf_test/src2/imu_xrobot.c.
 *
 * 与 Zephyr 无关
 *
 * ==== 数据帧格式（共 64 字节，小端）====
 *
 * | 偏移 | 字段   | 大小    | 说明                               |
 * |------|--------|---------|------------------------------------|
 * | 0    | 帧头   | 1 字节  | 固定 0xA5                          |
 * | 1    | 时间戳 | 5 字节  | 微秒时间戳 (40-bit)                |
 * | 6    | 同步   | 5 字节  | 同步时间戳 (40-bit)                |
 * | 11   | 四元数 | 16 字节 | 4 * float                          |
 * | 27   | 角速度 | 12 字节 | 3 * float, rad/s                   |
 * | 39   | 加速度 | 12 字节 | 3 * float, m/s^2                   |
 * | 51   | 欧拉角 | 12 字节 | 3 * float, 弧度, 顺序 roll/pitch/yaw |
 * | 63   | CRC8   | 1 字节  | 多项式 0x31 (反射), 初值 0xFF        |
 */

#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace breeze::sensors::detail
{

inline constexpr std::size_t AtomImuFrameSize = 64;
inline constexpr std::uint8_t AtomImuFrameHead = 0xA5;
inline constexpr std::uint8_t AtomImuCrcInit = 0xFF;

/** @brief 线上原始帧, 字段布局与 64 字节报文一致. */
struct __attribute__((packed)) AtomImuFrame
{
	std::uint8_t Prefix;
	std::uint8_t Time[5];
	std::uint8_t Sync[5];
	float Quaternion[4];
	float Gyro[3];
	float Accel[3];
	float Euler[3];
	std::uint8_t Crc8;
};
static_assert(sizeof(AtomImuFrame) == AtomImuFrameSize);

inline constexpr auto AtomImuCrc8Table = [] {
	std::array<std::uint8_t, 256> table{};
	for (std::size_t index = 0; index < table.size(); ++index)
	{
		auto crc = static_cast<std::uint8_t>(index);
		for (int bit = 0; bit < 8; ++bit)
		{
			crc = (crc & 0x01U) != 0U
			          ? static_cast<std::uint8_t>(crc >> 1) ^ std::uint8_t{0x8C}
			          : static_cast<std::uint8_t>(crc >> 1);
		}
		table[index] = crc;
	}
	return table;
}();

/** @brief CRC8 查表法, 多项式 0x31 (反射), 初值 0xFF. */
inline std::uint8_t AtomImuCrc8(const std::uint8_t* data, std::size_t length)
{
	std::uint8_t crc = AtomImuCrcInit;
	for (std::size_t index = 0; index < length; ++index)
	{
		crc = AtomImuCrc8Table[crc ^ data[index]];
	}
	return crc;
}

/**
 * @brief 流式解包: 任意分块的字节流进, 完整且校验通过的帧出.
 *
 * 对齐语义与 imu_xrobot.c 的 imu_encode() 一致: 跳过帧头前的杂字节,
 * 从帧头起凑满 64 字节才校验; 校验失败时同样前进整帧重新同步.
 */
class AtomImuStream
{
public:
	/** @brief 暂存区上限. 单次 Push 的残帧不足 64 字节, 512 足够容纳任一分块. */
	static constexpr std::size_t StageSize = 512;

	void Reset() { _size = 0; }

	/**
	 * @brief 追加一段原始字节.
	 * @param latest 本次解出有效帧时, 写入其中最新的一帧; 否则保持不变.
	 * @return 本次解出的有效帧数.
	 */
	std::size_t Push(const std::uint8_t* data, std::size_t length, AtomImuFrame& latest)
	{
		std::size_t frames = 0;
		while (length > 0)
		{
			const std::size_t chunk = std::min(_stage.size() - _size, length);
			std::memcpy(&_stage[_size], data, chunk);
			_size += chunk;
			data += chunk;
			length -= chunk;
			frames += Consume(latest);
			// 暂存区已满却凑不出一帧: 丢弃旧数据重新同步, 防止永久卡死.
			if (_size == _stage.size())
			{
				_size = 0;
			}
		}
		return frames;
	}

private:
	std::size_t Consume(AtomImuFrame& latest)
	{
		std::size_t index = 0;
		std::size_t frames = 0;
		while (index < _size)
		{
			while (index < _size && _stage[index] != AtomImuFrameHead)
			{
				++index;
			}
			if (_size - index < AtomImuFrameSize)
			{
				break;
			}
			AtomImuFrame frame{};
			std::memcpy(&frame, &_stage[index], AtomImuFrameSize);
			if (AtomImuCrc8(&_stage[index], AtomImuFrameSize - 1) == frame.Crc8)
			{
				latest = frame;
				++frames;
			}
			index += AtomImuFrameSize;
		}
		if (index > 0)
		{
			std::memmove(_stage.data(), &_stage[index], _size - index);
			_size -= index;
		}
		return frames;
	}

	std::array<std::uint8_t, StageSize> _stage{};
	std::size_t _size{};
};

} // namespace breeze::sensors::detail
