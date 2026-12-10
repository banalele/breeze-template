#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include "conf_task.hpp"
#include "device.hpp"				// 设备

LOG_MODULE_REGISTER(all_task, LOG_LEVEL_INF);

namespace breeze
{


/* 调试用全局反馈，可在调试器中直接观察；索引对应 device::MotorIndex。 */
breeze::device::MotorFeedback motor_feedback[breeze::device::MOTOR_COUNT]{};
rc_sensor_t remote_report{};
/* 调试用: 最近一次遥控器下达的底盘目标, 可在调试器中直接观察。 */
breeze::device::ChassisTarget chassis_target{};
ramen::Pushable<breeze::device::ChassisTarget> chassis_target_pusher = [](const breeze::device::ChassisTarget& target) {
    chassis_target = target;
};

void StartSystemUpdateTask(void *arg1, void *arg2, void *arg3)
{
    rc.OutChassisTarget >> chassis_target_pusher;
    while (true)
    {
        k_sleep(K_MSEC(1));
    }
}

void StartUpdateTask(void *arg1, void *arg2, void *arg3)
{


    while (true)
    {
        /* 逐个拉取全局电机反馈，供调试器和 VOFA+ 使用。 */
        for (int i = 0; i < breeze::device::MOTOR_COUNT; ++i)
        {
            breeze::device::motor[i].Feedback(motor_feedback[i]);
        }
        for (int i = 0; i < breeze::device::MOTOR_COUNT; ++i)
        {
            breeze::device::motor[i].SetOutput(0);
        }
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
