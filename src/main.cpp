/**
 * @file main.cpp
 * @brief 应用入口：初始化设备、连接模块输入输出，并启动传感器、遥控器、模块、看门狗和监控周期任务。
 *
 * 命名规范：
 * - config 结构体的配置变量使用大驼峰（PascalCase）。
 * - 声明为 private 的成员变量及函数内部的 static 变量使用下划线前缀加蛇形，如 _gimbal_cmd、_last_stop。
 * - 临时变量使用蛇形（snake_case）。
 * - 其余变量使用小驼峰（camelCase）。
 * - 调试变量统一使用蛇形命名并以 _debug 结尾，如 gimbal_cmd_debug。
 *
 * @copyright Copyright (c) 2026 RobotPilots-SZU.
 * @license SPDX-License-Identifier: Apache-2.0
 */

#include <cstdint>
#include <SEGGER_RTT.h>
#include <drivers/remote.h>
#include <ramenx/time.hpp>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include "conf_task.hpp"
#include "device.hpp"
#include "appmodule.hpp"

LOG_MODULE_REGISTER(sentry_main, LOG_LEVEL_INF);

namespace app
{
ramen::FrameProvider<2048> rcFrame{
    {.period = K_MSEC(7), .priority = proc_SystemTaskPriority, .name = "rc_tick"}};
ramen::FrameProvider<2048> sensorFrame{
    {.period = K_MSEC(1), .priority = proc_SystemTaskPriority, .name = "sensor"}};
ramen::FrameProvider<4096> moduleFrame{
    {.period = K_MSEC(2), .priority = proc_ModuleTaskPriority, .name = "module"}};
ramen::FrameProvider<512> iwdgFrame{
    {.period = K_MSEC(100), .priority = proc_HeartbeatTaskPriority, .name = "iwdg"}};
ramen::FrameProvider<512> monitorFrame{
    {.period = K_MSEC(10), .priority = proc_MonitorTaskPriority, .name = "monitor"}};

ramen::Pushable<> moduleTick = [] {};
ramen::Pushable<> iwdgTick = [] {
    IWDG_Feed(iwdg_dev, IWDG_Channel_ID);
};

ramen::Pushable<> monitorTick = [] {
    const float vofa_data[] = {
        static_cast<float>(k_uptime_get_32()) / 1000.0F,
    };
    SEGGER_RTT_Write(RTT_CH_VOFA_1, vofa_data, sizeof(vofa_data));
    static constexpr std::uint8_t vofa_tail[4] = {0x00, 0x00, 0x80, 0x7F};
    SEGGER_RTT_Write(RTT_CH_VOFA_1, vofa_tail, sizeof(vofa_tail));
};

static void Connect()
{
    sensorFrame.out >> imu_tick;
    rcFrame.out >> rc.InTick;
    for (int index = 0; index < breeze::device::MOTOR_COUNT; ++index)
    {
        rc.InMotorFeedback[index] >> breeze::device::motor[index].Feedback;
    }
    rc.InHeadImu >> headImu.OutAngular;
    rc.InBodyImu >> bodyImu.OutAngular;
    moduleFrame.out >> moduleTick;
    app::ConnectGimbal(moduleFrame.out);
    app::ConnectShoot(moduleFrame.out);
    app::ConnectGimbal2Chassis(moduleFrame.out);
    app::ConnectChassis(moduleFrame.out);
    iwdgFrame.out >> iwdgTick;
    monitorFrame.out >> monitorTick;
}

static void Start()
{
    sensorFrame.start();
    rcFrame.start();
    gimbal.Start();
	moduleFrame.start();
    iwdgFrame.start();
    monitorFrame.start();
}

} // namespace app

int main()
{
    if (Device_Init() != 0)
    {
        LOG_ERR("Device initialization failed, halting system.");
        k_panic();
    }

    app::Connect();
    app::Start();
}
