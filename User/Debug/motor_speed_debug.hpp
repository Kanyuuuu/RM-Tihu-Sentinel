#pragma once

#include <cstdint>

class SwerveModule;

namespace motor_speed_debug
{
// setup() 注册本次构建使用的命令。
void registerCommands();

// 只由底盘任务调用。
// 结合遥控器许可，返回最终调试使能。
// 遥控器许可撤销时清除运行请求。
bool readEnabled(bool remote_allowed);

// 只由底盘任务调用。
// 只使用配置里选定的来源，返回有符号转子 RPM。
float readTargetRpm(bool enabled, float stick);

// 只由底盘任务调用。
// 消费速度环参数命令，通过模块接口提交修改。
void updateSpeedGains(SwerveModule& module);

// 只由底盘任务调用。
// 将当前控制结果写入 VOFA 显示通道。
void publish(
    const SwerveModule& module, uint32_t now_ms,
    float target_rpm,
    int16_t command_raw);

}
