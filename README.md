# Breeze Template

## IMU 更新

板级 DTS 提供 BMI088 的加速度计节点 `bmi08x_accel` 和陀螺仪节点 `bmi08x_gyro`。设备层在 `Device_Init()` 中创建 IMU，并在启动时完成零偏校准。校准期间需要保持设备静止。

更新任务使用 `ramen::FrameProvider` 产生 1 ms 周期事件，并连接到设备层的 `imu_tick` 输入。

```cpp
ramen::FrameProvider<2048> sensorFrame{
    {.period = K_MSEC(1), .priority = proc_UpdateTaskPriority, .name = "sensor_tick"}
};

sensorFrame.out >> imu_tick;
sensorFrame.start();
```

`imu_tick` 内部依次调用 `imu.InTick()` 和 `imu.OutAngular()`，将最新姿态缓存下来。读取姿态数据时使用设备层的读取接口。

```cpp
const auto report = Device_ImuReadAngular();
const float yaw = report.Yaw.Value;
const float rollRate = report.RollRate.Value;
```

如果调用方已经保证 `Start`、`InTick` 和 `OutAngular` 串行访问，也可以直接读取 IMU 输出。

```cpp
breeze::models::ImuAngularReport report;
imu.OutAngular(report);

const float yaw = report.Yaw.Value;
const float rollRate = report.RollRate.Value;
```

输出类型是 `breeze::models::ImuAngularReport`。

```cpp
struct ImuAngularReport
{
    Degree<float> Yaw;
    Degree<float> Roll;
    Degree<float> Pitch;

    Degree<float> YawRate;
    Degree<float> RollRate;
    Degree<float> PitchRate;
};
```

`Yaw`、`Roll`、`Pitch` 的单位是度。`YawRate`、`RollRate`、`PitchRate` 的单位是度每秒。每个 `Degree<float>` 的数值通过 `.Value` 读取。

## 遥控器

当前板级配置使用 VT13 遥控器。设备节点是 `remote_vt13`，绑定到 `uart8`，串口参数为 921600 波特率、8 数据位、无校验、1 停止位。应用配置启用了以下选项。

```ini
CONFIG_REMOTE=y
CONFIG_REMOTE_PROTOCOL_VT13=y
CONFIG_UART_ASYNC_API=y
```

`Device_Init()` 会先检查遥控器设备是否就绪。读取遥控器状态时使用 `remote_read()` 获取独立快照。

```cpp
#include <drivers/remote.h>

rc_sensor_t remote_report{};
const int ret = remote_read(remote_dev, &remote_report);

if (ret == 0 && remote_report.is_online && remote_report.err == NORMAL) {
    const int16_t right_x = remote_report.info.ch0;
    const int16_t right_y = remote_report.info.ch1;
    const int16_t left_x = remote_report.info.ch2;
    const int16_t left_y = remote_report.info.ch3;
}
```

VT13 摇杆通道的正常范围是 `-660` 到 `660`。`ch0` 和 `ch1` 是右摇杆左右、上下，`ch2` 和 `ch3` 是左摇杆左右、上下。`mode_switch` 的原始值为 `0=C`、`1=N`、`2=S`。VT13 的 `s1` 和 `s2` 是占位字段，不能用来读取 VT13 挡位。

使用遥控器数据前需要同时检查 `is_online` 和 `err`。`is_online` 为 `false` 时，驱动会保留上一帧数据，业务层不能继续把这些数据用于控制。`err` 可能为 `NORMAL`、`DEV_INIT_ERR`、`DEV_DATA_ERR` 或 `DEV_RX_ERR`。

驱动自动接收和解析数据，并以 1 ms 周期维护按键状态。应用不需要另外创建解析线程。按键边沿状态只保持一个 1 ms 周期，低频读取可能错过边沿。
