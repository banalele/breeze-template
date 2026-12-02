#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
//下面用于输出电机情况
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/uart.h>

#include <cstdio>

#include <robotpilots/algorithm/math.hpp>

#include "conf_task.hpp"
#include "device.hpp"				// 设备
#include "app_module.hpp"				// 功能模块
#include "feed.hpp"				// 拨盘 Feed
#include "motor.hpp"		// 统一电机

LOG_MODULE_REGISTER(all_task, LOG_LEVEL_INF);

namespace breeze
{
    static breeze::shooter::FeedCmd cmd = {.Command = breeze::shooter::FeedCommand::Hold, .TargetSpeed = 360.0f};
    breeze::shooter::FeedFeedback fb{}; // 调试用全局量, watch 时可展开查看

    void StartSystemUpdateTask(void *arg1, void *arg2, void *arg3)
    {
        LOG_INF("System Task started");
        while (true)
        {
            rc_sensor_t *sensor = breeze::device::rc_sensor;
            if (sensor != nullptr && sensor->is_online)
            {
                rc_keyboard_update(sensor->info);
            }
            k_sleep(K_MSEC(10));
            if (sensor != nullptr && sensor->is_online)
            {
                if (sensor->info->s2 == RC_SW_UP)
                {
                    if (sensor->info->s1 == RC_SW_UP)
                    {
                        cmd.TargetSpeed = 900.0f; // 25hz
                    }
                    else if (sensor->info->s1 == RC_SW_MID)
                    {
                        cmd.TargetSpeed = 1080.0f; // 30hz
                    }
                    if (sensor->info->thumbwheel.step[0] == 1)
                    {
                        cmd.Command = breeze::shooter::FeedCommand::Repeat;
                    }else
                    {
                        cmd.Command = breeze::shooter::FeedCommand::Hold;
                    }
    
                }
                else if (sensor->info->s2 == RC_SW_MID)
                {
                    
                    cmd.Command = breeze::shooter::FeedCommand::Single;
                
                        
                }
                else
                {
                    cmd.Command = breeze::shooter::FeedCommand::Hold;
                    
                }
            }
            else
            {
                cmd.Command = breeze::shooter::FeedCommand::Hold;
            }
        }
}
float torque = 0.0f;breeze::device::MotorFeedback mfb{};
void StartUpdateTask(void *arg1, void *arg2, void *arg3)
{
    LOG_INF("Update Task started");

    breeze::device::Motor *dial = &breeze::device::dial_motor;

    while (true)
    {
        dial->Feedback(mfb); // 被 pull 时直接从驱动取数

        const motor_lk_single_data_t *lk_raw =
            dial->Lk()->get_single_data(dial->Device());

        fb.Speed = mfb.Speed;
        /* LK 多圈角度单位 0.001°/LSB, 先换成度再用算法库 Wrap 归一化到 [0, 360) */
        fb.Angle = robotpilots::algorithm::Wrap(static_cast<float>(lk_raw->motorAngle) / 1000.0f, 0.0f, 360.0f);
        fb.Stuck = mfb.Stuck;

        if (fb.Stuck)
        {
            LOG_WRN("dial stuck: angle=%.1f deg, speed=%.1f deg/s, current=%.0f",
                    static_cast<double>(fb.Angle), static_cast<double>(fb.Speed), static_cast<double>(mfb.Current));
        }

        breeze::shooter::ShootState shoot_state = breeze::shooter::ShootState::Sleep;
        const rc_sensor_t *sensor = breeze::device::rc_sensor;
        if (sensor->is_online && (sensor->info->s2 == RC_SW_UP || sensor->info->s2 == RC_SW_MID))
        {
            shoot_state = breeze::shooter::ShootState::Running;
        }

        AppModule_Feed().Update(shoot_state, cmd, fb, 2.0f);
        torque = AppModule_Feed().GetOutput();
        (void)dial->SetOutput(torque);

        k_sleep(K_MSEC(2));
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

/* 串口1: MC-02 是 usart1, RM 板是 usart6, 由各板 overlay 的 dbg-uart 别名统一 */
static const struct device *const dbg_uart = DEVICE_DT_GET(DT_ALIAS(dbg_uart));

void StartMonitorTask(void *arg1, void *arg2, void *arg3)
{
    LOG_INF("Monitor Task started");
    while (true)
    {

        
		// 发送数据
        float vofa_data[] = {
            (float)k_uptime_get_32() / 1000.0f,
        };
        SEGGER_RTT_Write(RTT_CH_VOFA_1, vofa_data, sizeof(vofa_data));
        SEGGER_RTT_Write(RTT_CH_VOFA_1, vofa_tail, sizeof(vofa_tail));

        /* 串口1输出拨盘电机温度与转速 */
        char line[64];
        const int n = snprintf(line, sizeof(line), "temp=%.1fC, speed=%.1fdeg/s\r\n",
                               static_cast<double>(mfb.Temperature), static_cast<double>(mfb.Speed));
        for (int i = 0; i < n && i < static_cast<int>(sizeof(line)); ++i)
        {
            uart_poll_out(dbg_uart, static_cast<unsigned char>(line[i]));
        }

        k_sleep(K_MSEC(10));
    }
}

} // namespace breeze
