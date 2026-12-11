#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <ramenx/time.hpp>
#include "appModule.hpp"		// 模块装配
#include "conf_task.hpp"
#include "device.hpp"				// 设备

LOG_MODULE_REGISTER(all_task, LOG_LEVEL_INF);

namespace breeze
{

    // debug的全局都chassis_target用下划线加小写
    rc_sensor_t remote_report{};
    /* 调试用: 最近一次遥控器下达的底盘目标, 可在调试器中直接观察。 */
    breeze::models::ChassisCmd chassis_target_debug{};
    device::MotorFeedback motor_feedback[device::MOTOR_COUNT]{};
    ramen::Pushable<breeze::models::ChassisCmd, breeze::models::Workstate> chassis_target =
        [](const breeze::models::ChassisCmd &target, const breeze::models::Workstate &)
    {
        chassis_target_debug = target;
    };

    namespace
    {
    /* 2 ms 周期驱动底盘控制; 控制在 moduleFrame 的 workqueue 上下文执行。 */
    ramen::FrameProvider<2048> moduleFrame{
        {.period = K_MSEC(2), .priority = proc_UpdateTaskPriority, .name = "module_tick"}};

    /* 每个控制周期执行一次更新; 控制间隔由底盘模块内部用 k_uptime_delta() 计算。 */
    ramen::Pushable<> moduleTick = []()
    {
        /* 拉取反馈快照, 供调试器观察。 */
        for (int i = 0; i < device::MOTOR_COUNT; ++i)
        {
            device::motor[i].Feedback(motor_feedback[i]);
        }

        appChassis.InTick();

        /* 关控时清零放在控制之后, 否则会被本轮推出的力矩覆盖。 */
        bool rcOnline = false;
        rc.OutOnline(rcOnline);
        if (!rcOnline)
        {
            for (int i = 0; i < device::MOTOR_COUNT; ++i)
            {
                device::motor[i].SetOutput(0.0F);
            }
        }
    };
    } // namespace

    void StartSystemUpdateTask(void *arg1, void *arg2, void *arg3)
    {
        rc.OutChassisTarget >> chassis_target;

        /* 电机反馈、底盘控制与关控清零都在 moduleFrame 线程内串行执行。 */
        moduleFrame.out >> moduleTick;
        moduleFrame.start();

        while (true)
        {
            k_sleep(K_MSEC(1));
        }
}

void StartUpdateTask(void *arg1, void *arg2, void *arg3)
{
    while (true)
    {
        /* 电机反馈、底盘控制与关控清零都在 moduleFrame(module_tick) 线程内串行执行, 这里只保留 1 ms 节拍。 */
        k_sleep(K_MSEC(1));
    }
}

void StartHeartbeatTask(void *arg1, void *arg2, void *arg3)
{
    while (true)
    {

        /* 喂狗 */
        IWDG_Feed(iwdg_dev, IWDG_Channel_ID);
        
        k_sleep(K_MSEC(100));
    }
}

// VOFA+ JustFloat模式 帧尾
static const uint8_t vofa_tail[4] = {0x00, 0x00, 0x80, 0x7F};

void StartMonitorTask(void *arg1, void *arg2, void *arg3)
{
    while (true)
    {
        remote_read(remote_dev, &remote_report);
        // 发送数据
        float vofa_data[] = {
            (float)k_uptime_get_32() / 1000.0f,
        };
        SEGGER_RTT_Write(RTT_CH_VOFA_1, vofa_data, sizeof(vofa_data));
        SEGGER_RTT_Write(RTT_CH_VOFA_1, vofa_tail, sizeof(vofa_tail));

        k_sleep(K_MSEC(10));
    }
}

} // namespace breeze
