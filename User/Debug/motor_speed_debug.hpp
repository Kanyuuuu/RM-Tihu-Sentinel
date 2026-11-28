#pragma once

#include <cstdint>

class SwerveModule;

namespace motor_speed_debug
{
// setup() 注册本次构建使用的命令。
void registerCommands();

struct SpeedRequest
{
    bool enabled;
    float rpm;
};

// 同一控制周期内选源、清除过期请求、得到实际速度给定。
SpeedRequest readTarget(bool permitted, float stick);

// 消费速度环参数命令，通过模块接口提交修改。
void updateSpeedGains(SwerveModule& module);

// 只由底盘任务调用。
// 将当前控制结果写入 VOFA 显示通道。
void publish(
    const SwerveModule& module, uint32_t now_ms,
    float target_rpm,
    int16_t command_raw);

}
