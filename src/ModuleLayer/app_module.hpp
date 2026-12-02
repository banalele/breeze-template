#pragma once

namespace breeze::shooter
{
class Feed;
}

/**
 * @brief 初始化各功能模块
 * @note 由 main() 在 Device_Init() 之后、启动任务之前调用
 */
void AppModule_Init(void);

/**
 * @brief 取拨盘模块实例
 * @note 生命周期为整个程序; 在 AppModule_Init() 之前也可安全取用(静态构造)
 */
breeze::shooter::Feed& AppModule_Feed(void);
