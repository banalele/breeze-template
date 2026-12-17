#pragma once

#include <breeze/models/control.hpp>
#include <breeze/models/device.hpp>
#include <breeze/models/unit.hpp>
#include <cstddef>
#include <ramen.hpp>

#include <algorithm>
#include <cassert>
#include <limits>
#include <robotpilots/algorithm/math.hpp>
#include <robotpilots/algorithm/pid.hpp>

namespace breeze::gimbal2chassis
{
    enum class ChassisMode : std::uint8_t
    {
        Sleep,      ///< 失能模式
        Gyro,       ///< 陀螺仪模式
        Mechanical, ///< 机械模式
        Spin,   ///< 小陀螺模式
    };
#pragma region Pid
struct PidParam
{
    float Kp = 0.0F;
    float Ki = 0.0F;
    float Kd = 0.0F;
    float LimitI = 0.0F;             ///< 积分累积值限幅，<= 0 表示不限幅。
    float InteralSeperation = 0.0F; ///< 积分分离阈值，<= 0 表示不启用。
    float MaxOutput = 0.0F;          ///< 输出限幅，<= 0 表示不限幅。
    float InputDeadband = 0.0F;      ///< 角度误差死区，单位为度。
};

/** @brief 角度单环 PID，按 360 度周期选择最短转动方向。 */
class CyclePid
{
public:
    explicit CyclePid(const PidParam &param)
        : _param(param),
          _pid({
              .Kp = param.Kp,
              .Ki = param.Ki,
              .Kd = param.Kd,
              .IntegralLimit = param.LimitI > 0.0F
                                   ? param.LimitI
                                   : std::numeric_limits<float>::max(),
              .IntegralSeparation = param.InteralSeperation,
          })
    {}

    /**
     * @param error 角度误差（目标角度减去当前角度），单位为度。
     * @param dt 更新间隔，单位为秒，必须 > 0。
     * @note 输入需为有限值。输出单位由 PID 参数决定。
     */
    float Update(float error, float dt)
    {
        _error = robotpilots::algorithm::WrapError(error, 360.0F);
        _error = robotpilots::algorithm::Deadband(_error, _param.InputDeadband);
        const float output = _pid.Update(_error, dt);
        return _param.MaxOutput > 0.0F
            ? std::clamp(output, -_param.MaxOutput, _param.MaxOutput)
            : output;
    }

    void Reset()
    {
        _pid.Reset();
        _error = 0.0F;
    }


private:
    PidParam _param;
    robotpilots::algorithm::Pid<float> _pid;
    float _error = 0.0F;
};
#pragma endregion

/**
 * @brief Pid实现的云台姿态双Yaw, 双Pitch控制模块
 * @note 用于英雄机器人的头部控制
 *
 */
class Gimbal2Chassis
{
public:
	/**
	 * @brief 底盘控制命令 (控制模式 + 目标姿态底盘模块命令)
	 * @note 仅更新内部缓存, 解算在 InTick 中执行
	 *
	 */
    ramen::Pushable<ChassisMode,models::ChassisCmd > InMachTarget;

    /**
	 * @brief 周期性更新接口, 使用缓存的命令执行解算并推送电机输出
	 *
	 */
	ramen::Pushable<> InTick;
	/**
	 * @brief 输出到底盘控制
	 *
	 */
    ramen::Pusher<models::ChassisCmd, models::Workstate> OutChassisTarget;
    /**
     * @brief 云台和底盘相对角度，以后可以引入虚拟角用于云台巡逻，底盘小陀螺
	 *
	 */
    ramen::Puller<models::Degree<float>> Theta;

    
	struct Param
	{
        CyclePid ChassisGyroPid;
    };
    Gimbal2Chassis(Param param);
    ~Gimbal2Chassis();

    /** @brief 初始化控制周期计时 */
	void Start();
	/** @brief 清除两轴所有PID状态 */
	void Reset();

private:
	struct Impl;
	static constexpr int IMPL_SIZE = 1792;
	alignas(std::max_align_t) std::byte _storage[IMPL_SIZE];
	Impl& _impl;
};

} // namespace breeze::gimbal2chassis
