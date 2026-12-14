#pragma once

/* 周期帧优先级，数值越小优先级越高。 */
#define proc_SystemTaskPriority 1    // 系统更新任务（最高）
#define proc_UpdateTaskPriority 2    // 主更新任务
#define proc_HeartbeatTaskPriority 5 // 心跳任务
#define proc_ModuleTaskPriority 3    // 模块任务
#define proc_MonitorTaskPriority 7   // 监控任务（最低）

