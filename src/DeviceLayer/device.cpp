#include <zephyr/logging/log.h>
#include <zephyr/devicetree.h>
#include <zephyr/kernel.h>
#include "device.hpp"
#include "device_motor.hpp"
#include <breeze/sensors/imu.hpp>
#include <drivers/remote.h>
LOG_MODULE_REGISTER(device, LOG_LEVEL_INF);

//------------------------------获取设备节点---------------------------------------
/* 看门狗 */
const struct device *iwdg_dev = DEVICE_DT_GET(DT_ALIAS(watchdog0));
const struct device *remote_dev = DEVICE_DT_GET(DT_NODELABEL(remote_vt13));

/* BMI088 的加速度计和陀螺仪由板级 DTS 提供。damiao_mc02 和 rm_typec
 * 均使用这两个 node label，因此应用层不需要重复描述 SPI 连接。 */
namespace
{
const struct device *const imu_accel_dev =
    DEVICE_DT_GET(DT_NODELABEL(bmi08x_accel));
const struct device *const imu_gyro_dev =
    DEVICE_DT_GET(DT_NODELABEL(bmi08x_gyro));
K_MUTEX_DEFINE(imu_mutex);
breeze::models::ImuAngularReport imu_report{};
} // namespace

breeze::sensors::Imu imu(imu_accel_dev, imu_gyro_dev, {});
ramen::Pushable<> imu_tick = []() { Device_ImuTick(); };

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
    /* 上电后保持设备静止，估计陀螺零偏并建立初始重力方向。 */
    imu.Start();
    imu.OutAngular(imu_report);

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
    return 0;
}

void Device_ImuTick(void)
{
    k_mutex_lock(&imu_mutex, K_FOREVER);
    imu.InTick();
    imu.OutAngular(imu_report);
    k_mutex_unlock(&imu_mutex);
}

breeze::models::ImuAngularReport Device_ImuReadAngular(void)
{
    breeze::models::ImuAngularReport report;
    k_mutex_lock(&imu_mutex, K_FOREVER);
    report = imu_report;
    k_mutex_unlock(&imu_mutex);
    return report;
}
