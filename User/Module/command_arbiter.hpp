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

// DT7 左上角滚轮 CH4 锁存移交配置（纯逻辑，零 HAL/RTOS 依赖）。
struct RemoteAutoHandoverConfig
{
    float wheel_engage_threshold = 0.7f;
    float wheel_release_threshold = -0.5f;
    float wheel_neutral_threshold = 0.2f;
    uint32_t engage_hold_ms = 100U;
    float stick_center_threshold = 0.15f;
};

struct RemoteAutoHandoverInput
{
    bool remote_fresh = false;
    bool remote_estop = false;
    bool s1_mid = false;
    float wheel = 0.0f;
    float left_x = 0.0f;
    float left_y = 0.0f;
    float right_x = 0.0f;
    uint32_t now_ms = 0U;
};

// 遥控在线联调时的自动控制移交锁存器：
// 1. 仅在 s2 中档（非急停）、s1 中档、滚轮曾回中且摇杆居中的前提下，正拨滚轮持续保持指定时长后锁存。
// 2. 锁存期间完全忽略摇杆防误碰；仅断联、s2 急停、s1 离中、反拨滚轮或非有限滚轮值撤销锁存并要求滚轮重新回中。
class RemoteAutoHandover
{
public:
    RemoteAutoHandover() = default;
    explicit RemoteAutoHandover(const RemoteAutoHandoverConfig& config);

    void reset();
    bool update(const RemoteAutoHandoverInput& in);
    bool isLatched() const { return latched_; }

private:
    RemoteAutoHandoverConfig config_{};
    bool latched_ = false;
    bool holding_engage_ = false;
    uint32_t hold_start_ms_ = 0U;
    bool require_wheel_neutral_ = true;
};
