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

// 仅在任务中调用。邮箱尚未初始化时返回 false。
bool peekChassisCommand(ChassisCommand& command);
bool peekGimbalCommand(GimbalCommand& command);
bool peekShooterCommand(ShooterCommand& command);
