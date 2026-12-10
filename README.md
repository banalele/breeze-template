# Breeze Template

## IMU 更新

板级 DTS 提供 BMI088 的加速度计节点 `bmi08x_accel` 和陀螺仪节点 `bmi08x_gyro`。设备层在 `Device_Init()` 中创建 IMU，并在启动时完成零偏校准。校准期间需要保持设备静止。

更新帧在设备层创建，并在 `Device_Init()` 末尾启动：`sensorFrame` 以 1 ms 周期产生事件，连接到 `imu_tick`。

```cpp
ramen::FrameProvider<2048> sensorFrame{
    {.period = K_MSEC(1), .priority = proc_UpdateTaskPriority, .name = "sensor_tick"}
};

sensorFrame.out >> imu_tick;
sensorFrame.start();
```

启动代码放在 IMU 零偏标定之后，避免标定期间被 1 ms 采样打断。应用不需要再自行创建或启动这个帧。

`imu_tick` 内部调用 `headImu.InTick()`，负责采样与姿态解算。需要姿态数据时，直接拉取 `headImu.OutAngular`；它不触发采样，只按最近一次 tick 的结果计算角度。

```cpp
breeze::models::ImuAngularReport report;
headImu.OutAngular(report);

const float yaw = report.Yaw.Value;
const float rollRate = report.RollRate.Value;
```

`OutAngular` 与 `InTick` 需要串行访问。在另一条线程中读取时，应自行加锁，或者改为把 `headImu.OutAngular` 连接到一个 `Pusher` 由更新帧统一推送。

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

## 遥控器控制目标

`Rc` 在设备层每 14 ms 调用一次 `remote_read()` 获取快照，并通过 `OutChassisTarget` 发布底盘速度目标。驱动它的帧在 `Device_Init()` 末尾与 `sensorFrame` 一起启动，应用不需要自己创建。

```cpp
ramen::FrameProvider<512> rcFrame{
    {.period = K_MSEC(14), .priority = proc_SystemTaskPriority, .name = "rc_tick"}
};

rcFrame.out >> rc.InTick;
rcFrame.start();
```

`OutChassisTarget` 发布 `breeze::models::ChassisCmd`（定义在 modules 的 `control.hpp`），字段使用物理量：`Speed` 是 `Vec2<Meter<float>>`，`Cycle` 是 `Degree<float>`。

| 字段 | 含义 | 来源 | 正方向 |
| --- | --- | --- | --- |
| `Speed.X` | 右移速度，m/s | 左摇杆左右 `ch2` | 右 |
| `Speed.Y` | 前进速度，m/s | 左摇杆上下 `ch3` | 前 |
| `Cycle` | 自转速度，deg/s | 右摇杆左右 `ch0` | 逆时针 |

摇杆满量程 `±660` 线性映射到 `Param::MaxLinearSpeed` 和 `Param::MaxCycleSpeed`，默认分别为 10 m/s 和 360 deg/s。`Cycle` 按 `ChassisCmd` 的约定取逆时针为正，与摇杆右推（顺时针）相反，因此发布时取了相反数。`remote_read()` 失败、`is_online` 为 `false` 或 `err` 不是 `NORMAL` 时，`OutChassisTarget` 发布全零目标，底盘应保持停止。

连接目标的示例：

```cpp
ramen::Pushable<breeze::models::ChassisCmd> onChassisTarget =
    [](const breeze::models::ChassisCmd& target) {
        // target.Speed.X.Value / target.Speed.Y.Value / target.Cycle.Value
    };
rc.OutChassisTarget >> onChassisTarget;
```

`OutOnline` 是 `ramen::Pullable<bool>`，可在其他任务中读取遥控器在线状态。
