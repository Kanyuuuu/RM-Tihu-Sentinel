#pragma once

#include <cstdint>

#include "User/Module/chassis_command.hpp"
#include "User/Module/command_arbiter.hpp"
#include "User/Module/gimbal_yaw_sample.hpp"
#include "User/Module/safety_monitor.hpp"
#include "User/Protocol/host_contract.hpp"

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

// 供外部通信链路（上位机导航 / 云台板 CAN）写入自动底盘命令、云台相对偏航角与功率约束样本。
void publishAutoChassisCommand(const ChassisCommand& command);
void publishGimbalYaw(const GimbalYawSample& sample);
void publishHostPowerInput(const protocol::HostPowerSample& sample);

// 供上位机通信链路显式请求/撤销“无遥控自动导航许可”（开机默认沿用 chassis_config::arbiter::ALLOW_AUTO_WITHOUT_REMOTE）。
// 只要遥控在线，仍严格遵守 遥控急停一票否决 > 遥控手操优先；运行中遥控断流时亦不会绕过安全锁存。
void setAutoWithoutRemoteAllowed(bool allowed);

// 底盘任务独占消费仲裁结果。没有新发布时返回 false，保留上次读到的内容。
bool takeChassisCommand(ArbiterResult& result);
GimbalYawSample readGimbalYaw();
protocol::HostPowerSample readHostPowerInput();
CommandSource readActiveCommandSource();

bool peekGimbalCommand(GimbalCommand& command);
bool peekShooterCommand(ShooterCommand& command);

// 供 VOFA 诊断目标读取的 26Navigation USB VCP 解析状态快照。
struct Nav26DebugSnapshot
{
    float parsed_vx = 0.0f;
    float parsed_vy = 0.0f;
    float parsed_wz = 0.0f;
    uint32_t last_valid_ms = 0U;
    uint32_t rx_frames = 0U;
    uint32_t crc_errors = 0U;
    uint32_t frame_errors = 0U;
    uint32_t rx_bytes = 0U;
    uint32_t rx_overflow = 0U;
    CommandSource active_source = CommandSource::None;
    bool cmd_seen = false;
    bool cmd_valid = false;
    bool rx_error_active = false;
};

// 供安全监控读取通信任务心跳、遥控器在线状态、CH4 锁存与上位机解析异常状态。
TaskHeartbeat readCommHeartbeat();
bool isRemoteOnline(uint32_t now_ms);
bool isAutoHandoverLatched();
bool isAutoNavRxErrorActive();
Nav26DebugSnapshot readNav26DebugSnapshot();
