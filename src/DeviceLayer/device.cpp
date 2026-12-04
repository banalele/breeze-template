#include <zephyr/logging/log.h>
#include "device.hpp"
LOG_MODULE_REGISTER(device, LOG_LEVEL_INF);

//------------------------------获取设备节点---------------------------------------
/* 看门狗 */
const struct device *iwdg_dev = DEVICE_DT_GET(DT_ALIAS(watchdog0));

namespace {
const struct device *const accel_dev = DEVICE_DT_GET(DT_ALIAS(accel0));
const struct device *const gyro_dev = DEVICE_DT_GET(DT_ALIAS(gyro0));
}

app::sensors::Imu imu_dev{accel_dev, gyro_dev, {}};

//-------------------------------------------------------------------------------

int Device_Init(void)
{
    int ret = 0;

    if (!device_is_ready(accel_dev) || !device_is_ready(gyro_dev))
    {
        LOG_ERR("BMI088 devices are not ready");
        return -ENODEV;
    }

    ret = IWDG_Init(iwdg_dev);
    if (ret != 0)
    {
        LOG_ERR("IWDG_Init failed with error code: %d", ret);
        return ret;
    }

    LOG_INF("Calibrating BMI088 IMU");
    imu_dev.Start();
    LOG_INF("BMI088 IMU ready");

    vofa_rtt_init();
    return 0;
}
