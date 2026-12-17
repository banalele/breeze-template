#include "gimbal2chassis.hpp"
#include <zephyr/kernel.h>

#include <cmath>
#include <numbers>

namespace breeze::gimbal2chassis
{

#pragma region config

    // 度与弧度换算
    constexpr float RAD2DEG = std::numbers::pi_v<float> / 180.0f;

#pragma endregion

#pragma region control

    struct Gimbal2Chassis::Impl
    {
        Gimbal2Chassis &gimbalChassis;        // 外层底盘模块的引用，用于拉取反馈和推送控制输出
        CyclePid chassisGyroPid;
        std::int64_t LastPidTime{-1}; // 上一次 pid 调用时间，-1 表示尚未建立计时基准（ms）
        models::ChassisCmd target{};  // 底盘目标值缓存
        ChassisMode mode{ChassisMode::Sleep};
        k_mutex targetMutex{};                                   // 保护目标值缓存读写

        Impl(Gimbal2Chassis &module, const CyclePid &pid);
        void SetTarget(ChassisMode chassis_mode, const models::ChassisCmd &cmd);
        void Update();
        void Reset();

        void OutputUpdate(ChassisMode chassis_mode, const models::ChassisCmd &cmd);
    };

    Gimbal2Chassis::Impl::Impl(Gimbal2Chassis &module, const CyclePid &pid)
        : gimbalChassis(module),
          chassisGyroPid(pid)
    {
        k_mutex_init(&targetMutex);
    }

    void Gimbal2Chassis::Impl::SetTarget(ChassisMode chassis_mode, const models::ChassisCmd &chassis_target)
    {
        k_mutex_lock(&targetMutex, K_FOREVER);
        mode = chassis_mode;
        target = chassis_target;
        k_mutex_unlock(&targetMutex);
    }

    void Gimbal2Chassis::Impl::Update()
    {
        k_mutex_lock(&targetMutex, K_FOREVER);
        const auto chassis_mode = mode;
        const auto cmd = target;
        k_mutex_unlock(&targetMutex);

        std::int64_t elapsed_ms = 0;
        if (LastPidTime < 0)
        {
            LastPidTime = k_uptime_get();
        }
        else
        {
            elapsed_ms = k_uptime_delta(&LastPidTime);
        }

        const auto theta = *gimbalChassis.Theta;

        models::ChassisCmd out_chassis_cmd{};
        models::Workstate out_state = models::Workstate::Offline;

        const float angle = theta.Value * RAD2DEG;
        out_chassis_cmd.Speed.X.Value = cmd.Speed.X.Value * std::cos(angle) - cmd.Speed.Y.Value * std::sin(angle);
        out_chassis_cmd.Speed.Y.Value = cmd.Speed.X.Value * std::sin(angle) + cmd.Speed.Y.Value * std::cos(angle);
        using enum ChassisMode;
        switch (chassis_mode)
        {
        case Sleep: // 失能模式
        default:
            chassisGyroPid.Reset();
            out_chassis_cmd = {};
            break;
        case Gyro: // 陀螺仪模式
            if (elapsed_ms > 0)
            {
                // 底盘正向和反向均可对齐，选用转角更小的一侧。
                float error = std::remainder(theta.Value, 360.0F);
                if (error > 90.0F)
                {
                    error -= 180.0F;
                }
                else if (error < -90.0F)
                {
                    error += 180.0F;
                }
                out_chassis_cmd.Cycle.Value = chassisGyroPid.Update(error, static_cast<float>(elapsed_ms) / 1000.0F);
            }
            else
            {
                out_chassis_cmd.Cycle.Value = 0.0F;
            }
            out_state = models::Workstate::Online;
            break;
        case Mechanical: // 机械模式
            chassisGyroPid.Reset();
            out_chassis_cmd.Cycle.Value = cmd.Cycle.Value;
            out_state = models::Workstate::Online;
            break;
        case Spin: // 小陀螺模式
            chassisGyroPid.Reset();
            out_chassis_cmd.Cycle.Value = cmd.Cycle.Value;
            out_state = models::Workstate::Online;
            break;
        }
        gimbalChassis.OutChassisTarget(out_chassis_cmd, out_state);
    }

    /**
     * @brief 初始化底盘陀螺仪 PID 和控制输入
     *
     * @param param 底盘陀螺仪 PID 配置
     */
    // NOLINTNEXTLINE(cppcoreguidelines-pro-type-member-init)
    Gimbal2Chassis::Gimbal2Chassis(Param param)
        : InMachTarget([this](ChassisMode chassis_mode, const models::ChassisCmd &cmd)
                       { _impl.SetTarget(chassis_mode, cmd); }),
          InTick([this]()
                 { _impl.Update(); }),
          _impl(*new (_storage) Impl{*this, param.ChassisGyroPid})
    {
        static_assert(sizeof(Impl) <= IMPL_SIZE);
        static_assert(alignof(Impl) <= alignof(std::max_align_t));
    }

    Gimbal2Chassis::~Gimbal2Chassis() { _impl.~Impl(); }

    void Gimbal2Chassis::Reset() { _impl.Reset(); }

    /**
     * @brief 重置底盘Pid
     *
     */
    void Gimbal2Chassis::Impl::Reset()
    {
        chassisGyroPid.Reset();
        LastPidTime = -1;
    }
}
