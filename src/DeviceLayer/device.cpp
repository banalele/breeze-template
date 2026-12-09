#include <zephyr/logging/log.h>
#include <zephyr/devicetree.h>
#include <zephyr/kernel.h>
#include "device.hpp"
#include "conf_task.hpp"
#include "device_motor.hpp"
#include <breeze/sensors/imu.hpp>
#include <drivers/remote.h>
#include <ramenx/time.hpp>
LOG_MODULE_REGISTER(device, LOG_LEVEL_INF);

//------------------------------获取设备节点---------------------------------------
/* 看门狗 */
const struct device *iwdg_dev = DEVICE_DT_GET(DT_ALIAS(watchdog0));
const struct device *remote_dev = DEVICE_DT_GET(DT_NODELABEL(remote_vt13));

namespace
{
const struct device *const imu_accel_dev =
    DEVICE_DT_GET(DT_NODELABEL(bmi08x_accel));
const struct device *const imu_gyro_dev =
    DEVICE_DT_GET(DT_NODELABEL(bmi08x_gyro));
} // namespace

breeze::sensors::Imu headImu(DEVICE_DT_GET(DT_NODELABEL(bmi08x_accel)),
                             DEVICE_DT_GET(DT_NODELABEL(bmi08x_gyro)),
                             // 默认参数
                             {});
/* 调试用: 最近一次 IMU 姿态, 每个传感器帧刷新. */
breeze::models::ImuAngularReport imu_report{};
ramen::Pushable<> imu_tick = []() {
    headImu.InTick();
    headImu.OutAngular(imu_report);
};
breeze::device::Rc rc{remote_dev};

namespace
{
/* 设备周期更新帧: 与它们驱动的设备放在一起, 在 Device_Init() 末尾统一启动. */
ramen::FrameProvider<2048> sensorFrame{
    {.period = K_MSEC(1), .priority = proc_UpdateTaskPriority, .name = "sensor_tick"}};
ramen::FrameProvider<512> rcFrame{
    {.period = K_MSEC(14), .priority = proc_SystemTaskPriority, .name = "rc_tick"}};
} // namespace

//-------------------------------------------------------------------------------

int Device_Init(void)
{
    int ret = 0;

    if (!device_is_ready(imu_accel_dev) || !device_is_ready(imu_gyro_dev))
    {
        LOG_ERR("BMI088 devices are not ready (accel=%s, gyro=%s)",
                imu_accel_dev->name, imu_gyro_dev->name);
        return -ENODEV;
    }

    if (!device_is_ready(remote_dev))
    {
        LOG_ERR("VT13 remote device is not ready");
        return -ENODEV;
    }
    /* 上电后保持设备静止1s，估计陀螺零偏并建立初始重力方向。 */
    headImu.Start();
    ret = IWDG_Init(iwdg_dev);
    if (ret != 0)
    {
        LOG_ERR("IWDG_Init failed with error code: %d", ret);
        return ret;
    }

    ret = Motor_Init();
    if (ret != 0)
    {
        LOG_ERR("Motor_Init failed with error code: %d", ret);
        return ret;
    }

    vofa_rtt_init();

    /* 放在 IMU 零偏标定之后启动, 避免标定期间被 1 ms 采样打断. */
    sensorFrame.out >> imu_tick;
    sensorFrame.start();

    rcFrame.out >> rc.InTick;
    rcFrame.start();

    return 0;
}
