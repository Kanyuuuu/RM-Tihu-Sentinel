#pragma once

#include <cstdint>
#include "User/Algorithm/swerve_kinematics.hpp"

struct ChassisCommand
{
    ChassisVelocity velocity{};

    // 有效输入帧的接收时刻；重复发布不能刷新。
    uint32_t received_at_ms = 0;
    bool enabled = false;
};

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

// 初始工程值，后续根据实际情况调整。
inline constexpr uint32_t CHASSIS_COMMAND_TIMEOUT_MS = 100;

// 仅在任务中调用。邮箱尚未初始化时返回 false。
bool peekChassisCommand(ChassisCommand& command);
bool peekGimbalCommand(GimbalCommand& command);
bool peekShooterCommand(ShooterCommand& command);
