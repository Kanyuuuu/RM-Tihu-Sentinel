#pragma once

#ifdef __cplusplus
#include "User/Module/safety_monitor.hpp"

// 在调度器启动前（appSetup）初始化静态 FreeRTOS 安全命令队列。
[[nodiscard]] bool initSafetyCommandQueue();

// 非阻塞投递安全控制命令至 Safety_Monitor_Task（支持任意任务安全调用）。
bool postSafetyCommand(const SafetyCommand& cmd);

// 只读获取最近一拍安全监控输出快照，供调试/监控查询。
bool peekSafetyMonitorOutput(SafetyMonitorOutput& out);

extern "C" {
#endif

void Safety_Monitor_Task(void* argument);

#ifdef __cplusplus
}
#endif
