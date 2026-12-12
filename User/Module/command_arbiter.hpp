#pragma once

#include <cstdint>

#include "User/Module/chassis_command.hpp"

// 当前实际获得底盘控制权的命令来源。
enum class CommandSource : uint8_t
{
    None = 0,
    Remote,   // DR16 遥控器手操
    AutoNav   // 上位机导航 / 决策命令
};

// 多源底盘命令仲裁器的单拍只读输入。
struct ArbiterInput
{
    ChassisCommand remote_cmd{};
    bool remote_fresh = false;
    bool remote_estop = false;              // 遥控在线且处于安全急停档（s2 != SW_MID）
    bool remote_handover_auto = false;      // 遥控是否显式移交控制权给上位机（默认 false）

    ChassisCommand auto_cmd{};
    bool auto_fresh = false;
    bool allow_auto_without_remote = false; // 赛场无遥控全自动许可（默认 false，保守安全）
};

// 多源命令仲裁结果：保留胜出命令的原始接收时间戳，不人为刷新超时计时。
struct ArbiterResult
{
    ChassisCommand command{};
    CommandSource active_source = CommandSource::None;
    bool command_fresh = false;
};

// 仲裁优先级：遥控急停一票否决 > 遥控手操接管 > 显式授权的上位机自动导航 > 安全回退 NoForce。
ArbiterResult arbitrateChassisCommand(const ArbiterInput& in);
