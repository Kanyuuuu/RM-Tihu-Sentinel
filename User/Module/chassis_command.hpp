#pragma once

#include <cstdint>

#include "User/Algorithm/swerve_kinematics.hpp"

// 通信侧、任务和底盘共同使用的模式定义。
enum class ChassisMode : uint8_t
{
    NoForce,            // 无力：输出零电流
    Independent,        // 独立控制：车体系目标速度直接逆解
    Spin,               // 小陀螺：保留平移目标，使用指定自转速度
    VelocityClosedLoop, // 预留：整车速度闭环

    FollowGimbal,       // 预留：底盘跟随云台
    AutoCalibrate       // 预留：底盘与云台朝向对齐
};

// 当前遥控器底盘请求的有效期。
// VOFA 调试参数不使用这个时限。
inline constexpr uint32_t CHASSIS_COMMAND_TIMEOUT_MS = 100;

// 通信侧按有效遥控帧发布；底盘任务取走新请求，并保留最后一条。
struct ChassisCommand
{
    ChassisMode mode = ChassisMode::NoForce;

    // 车体系：vx 向前、vy 向左，单位 m/s；
    // wz 逆时针为正，单位 rad/s。
    ChassisVelocity velocity{};

    // Spin 模式使用；单位 rad/s，逆时针为正。
    float spin_speed_rad_s = 0.0f;

    // 原始有效输入帧的接收时刻，单位 ms。
    // 重复发布、选择和提交命令时，不能刷新这个时间。
    uint32_t received_at_ms = 0;

    // 外部运行请求；是否实际执行由底盘决定。
    bool enabled = false;

    // 与本帧遥控许可和接收时间一起发布，范围 [-1, 1]。
    float debug_speed_stick = 0.0f;
};
