#pragma once

#include <cstdint>
#include "User/Module/chassis_command.hpp"

// 先预留接口，具体控制字段后续再确定。
struct GimbalCommand
{
    uint32_t received_at_ms = 0;
    bool enabled = false;
};

struct ShooterCommand
{
    uint32_t received_at_ms = 0;
    bool enabled = false;
};

// 底盘任务独占消费。没有新命令时返回 false，保留上次读到的内容。
bool takeChassisCommand(ChassisCommand& command);
bool peekGimbalCommand(GimbalCommand& command);
bool peekShooterCommand(ShooterCommand& command);
