#pragma once

#include <cstdint>

#include "User/Algorithm/swerve_kinematics.hpp"

// 通信侧、任务和底盘共同使用的模式定义。
enum class ChassisMode : uint8_t
{
    NoForce,            // 无力：输出零电流
    Independent,        // 独立控制：车体系目标速度直接逆解（可选直行 IMU 航向保持）
    Spin,               // 小陀螺：保留参考系平移目标，使用指定自转速度（支持匀速/变速）
    XLock,              // 驻车锁死：高速先减速停稳，随后四舵轮锁至 45° X 型、驱动锁 0 RPM
    VelocityClosedLoop, // 预留：整车速度闭环

    FollowGimbal,       // 底盘跟随云台：云台系平移 + PD 航向跟随（支持偏置角）
    AutoCalibrate       // 预留：底盘与云台朝向对齐
};

// 小陀螺平移参考系选择。
enum class SpinReference : uint8_t
{
    EntryYaw,  // 进入小陀螺瞬间的车头朝向（默认）
    WorldYaw   // IMU 固定世界航向（默认开机 0 rad，可按需重锚）
};

// 通信侧按有效输入帧发布；底盘任务取走新请求，并保留最后一条。
struct ChassisCommand
{
    ChassisMode mode = ChassisMode::NoForce;

    // Independent 的平移量在车体系，Spin 按 spin_reference（进入车头系或固定世界系），FollowGimbal 在云台坐标系。
    // vx 向前、vy 向左，单位 m/s；
    // wz 逆时针为正，单位 rad/s。
    ChassisVelocity velocity{};

    // Spin 模式使用；基准自转角速度，单位 rad/s，逆时针为正。
    float spin_speed_rad_s = 0.0f;

    // FollowGimbal 模式使用：底盘跟随的目标偏置角（0 为正面跟随，±π/4 为 45° 侧身迎敌），单位 rad。
    float follow_offset_rad = 0.0f;

    // 原始有效输入帧的接收时刻，单位 ms。
    // 重复发布、选择和提交命令时，不能刷新这个时间。
    uint32_t received_at_ms = 0;

    // 外部运行请求；是否实际执行由底盘决定。
    bool enabled = false;

    // Spin 模式使用：是否开启正弦变速小陀螺（默认 false 匀速，由命令抽象层按需开启）。
    bool variable_spin = false;

    // Independent 模式使用：是否在直行（wz == 0）时启用 IMU 航向保持闭环（默认 false 关闭）。
    bool heading_hold = false;

    // Spin 模式使用：平移指令参考系（默认 EntryYaw，保持兼容）。
    SpinReference spin_reference = SpinReference::EntryYaw;
};
