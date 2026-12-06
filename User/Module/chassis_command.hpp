#pragma once

#include <cstdint>

#include "User/Algorithm/swerve_kinematics.hpp"
#include "User/Config/chassis_build.hpp"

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

// 通信侧按有效遥控帧发布；底盘任务取走新请求，并保留最后一条。
struct ChassisCommand
{
    ChassisMode mode = ChassisMode::NoForce;

    // Independent 的平移量在车体系，Spin 在进入时的车头坐标系。
    // vx 向前、vy 向左，单位 m/s；
    // wz 逆时针为正，单位 rad/s。
    ChassisVelocity velocity{};

    // Spin 模式使用；单位 rad/s，逆时针为正。
    float spin_speed_rad_s = 0.0f;

    // 原始有效输入帧的接收时刻，单位 ms。
    // 重复发布、选择和提交命令时，不能刷新这个时间。
    uint32_t received_at_ms = 0;

    // 外部运行请求；是否实际执行由底盘决定。
    bool enabled = false;

#if CHASSIS_SPEED_TUNING
    float debug_speed_stick = 0.0f;  // 右杆纵轴，范围 [-1, 1]。
#elif CHASSIS_ANGLE_TUNING
    float debug_clock_deg = 0.0f;    // 左杆钟面方向，单位为度。
#endif
};
