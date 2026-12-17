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
    for (int index = 0; index < static_cast<int>(breeze::device::MotorIndex::MOTOR_COUNT); ++index)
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
