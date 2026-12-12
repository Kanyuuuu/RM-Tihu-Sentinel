#pragma once

#include <cstdint>

#include "User/Module/chassis_command.hpp"
#include "User/Module/command_arbiter.hpp"
#include "User/Module/gimbal_yaw_sample.hpp"
#include "User/Module/safety_monitor.hpp"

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

// 供外部通信链路（上位机导航 / 云台板 CAN）写入自动底盘命令与云台相对偏航角样本。
void publishAutoChassisCommand(const ChassisCommand& command);
void publishGimbalYaw(const GimbalYawSample& sample);

// 底盘任务独占消费仲裁结果。没有新发布时返回 false，保留上次读到的内容。
bool takeChassisCommand(ArbiterResult& result);
GimbalYawSample readGimbalYaw();
CommandSource readActiveCommandSource();

bool peekGimbalCommand(GimbalCommand& command);
bool peekShooterCommand(ShooterCommand& command);

// 供安全监控读取通信任务心跳与遥控器在线状态。
TaskHeartbeat readCommHeartbeat();
bool isRemoteOnline(uint32_t now_ms);
