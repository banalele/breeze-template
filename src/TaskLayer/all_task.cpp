#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include "conf_task.hpp"
#include "device.hpp"				// 设备

LOG_MODULE_REGISTER(all_task, LOG_LEVEL_INF);

namespace breeze
{

/* 调试用全局反馈，可在调试器中直接观察；索引对应 device::MotorIndex。 */
breeze::device::MotorFeedback motor_feedback[breeze::device::MOTOR_COUNT]{};

void StartSystemUpdateTask(void *arg1, void *arg2, void *arg3)
{
    LOG_INF("System Task started");
    while (true)
    {
        k_sleep(K_MSEC(1));
    }
}

void StartUpdateTask(void *arg1, void *arg2, void *arg3)
{
    LOG_INF("Update Task started");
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

void StartMonitorTask(void *arg1, void *arg2, void *arg3)
{
    LOG_INF("Monitor Task started");
    while (true)
    {
		

        k_sleep(K_MSEC(10));
    }
}

} // namespace breeze
