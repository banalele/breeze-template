# Breeze Template

基于 Zephyr 的应用模板，默认开发板为 `damiao_mc02`。

## 编译和烧录

先按 [Breeze 快速开始](../../breeze/README.md#快速开始) 配好工作区和工具链。在工作区根目录执行：

```bash
source env.sh
cd breeze-app/breeze-template
west build -b damiao_mc02 -d build .
west flash -d build
```

烧录前连接开发板和调试器，默认使用 OpenOCD。修改代码后，在应用目录执行 `west build -d build` 重新编译，再烧录。

## 启动和使用

- 上电后保持设备静止约 1 秒，等待机身 BMI088 完成校准。
- 头部使用 ATOM-IMU，连接 `usart10`；遥控器使用 VT13。
- 遥控器上线后，云台先进入机械模式回零，到位且低速后自动进入 Gyro。
- 右摇杆控制云台，左摇杆控制底盘平移；具体按键和挡位功能在 `rc.cpp` 中调整。
- 遥控器离线或数据无效时，云台、底盘和发射控制进入 Sleep。

## 常用修改位置

| 要修改的内容 | 文件 |
| --- | --- |
| 启动流程、周期任务和模块接线 | [src/main.cpp](src/main.cpp) |
| 遥控器按键、挡位和模式切换 | [src/DeviceLayer/rc.cpp](src/DeviceLayer/rc.cpp) |
| 遥控器默认参数、云台零点和限位 | [src/DeviceLayer/rc.hpp](src/DeviceLayer/rc.hpp) 中的 `Rc::Param` |
| 模块参数、PID 和输入输出连接 | [src/appmodule.hpp](src/appmodule.hpp) |
| 电机方向和输出换算 | [src/DeviceLayer/device_motor.cpp](src/DeviceLayer/device_motor.cpp) |
| 任务优先级 | [src/ConfigLayer/conf_task.hpp](src/ConfigLayer/conf_task.hpp) |
| 驱动和功能开关 | [prj.conf](prj.conf) |

周期在 `main.cpp` 中设置：传感器 1 ms、遥控器 7 ms、模块 2 ms、看门狗 100 ms、监控 10 ms。启动和连接已由入口处理，新增功能时接入对应周期即可。

## 调试

- 日志通过 RTT 通道 0 输出。
- 在 `main.cpp` 的 `monitorTick` 中向 `vofa_data` 添加浮点数据，通过 RTT 通道 1 输出。
- 使用应用目录的 `openocd.cfg` 调试时，VOFA+ 选择 TCP 客户端，连接 `127.0.0.1:9091`，协议选择 JustFloat。

## 文件头和命名规范

源文件头注明 `@file`、`@brief`、版权和许可证，格式参考 `main.cpp`、`rc.cpp`。

| 变量类型 | 命名规则 | 示例 |
| --- | --- | --- |
| config 结构体配置变量 | 大驼峰 `PascalCase` | `HeadPitchUpZero` |
| 声明为 `private` 的成员变量及函数内部的 `static` 变量 | 下划线前缀加蛇形 | `_gimbal_cmd`、`_last_stop` |
| 临时变量 | 蛇形 `snake_case` | `pitch_target` |
| 其余变量 | 小驼峰 `camelCase` | `gyroYawTarget` |
| 调试变量 | 蛇形加 `_debug` 后缀 | `gimbal_cmd_debug` |

调试变量按专门规则命名；`Impl` 中未声明为 `private` 的成员使用小驼峰。
