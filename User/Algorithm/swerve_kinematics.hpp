#pragma once
#include <array>
#include <optional>

struct ChassisVelocity
{
    float vx = 0.0f;  // 向前，m/s
    float vy = 0.0f;  // 向左，m/s
    float wz = 0.0f;  // 逆时针，rad/s
};

struct WheelPosition
{
    float x_m = 0.0f;
    float y_m = 0.0f;
};

struct SwerveWheelTarget
{
    float speed_mps = 0.0f;
    float angle_rad = 0.0f;
};

SwerveWheelTarget solveSwerveWheel(
    const ChassisVelocity& velocity,
    const WheelPosition& position
);

// 将角度归一化到 [-π, π)，单位 rad。
float wrapAngleRad(float angle_rad);

// 舵轮目标优化：零速保持方向，转向超过 90° 时反转驱动速度。
//
// target：本周期逆解目标。
// current_angle_rad：经过零位和方向修正后的实际舵向。
// previous_target_angle_rad：上一周期优化后的目标舵向。
// stop_speed_mps：停车死区，单位 m/s，要求 >= 0。
//
// 所有角度均以车头方向为零、逆时针为正，单位 rad。
// 输入应为有限数值；反馈有效性由调用者检查。
SwerveWheelTarget optimizeSwerveTarget(
    SwerveWheelTarget target,
    float current_angle_rad,
    float previous_target_angle_rad,
    float stop_speed_mps
);

// 将参考系中的平移给定旋转到车体系。wz 单独由模式给定，单位 rad/s。
ChassisVelocity referenceToBody(ChassisVelocity input, float reference_in_body_rad, float wz);

struct WheelMotion
{
    WheelPosition position;
    float speed_mps;
    float angle_rad;
};

// 用四轮的实测滚动速度和舵角反算车体速度。轮位重合或数据无效时返回空值。
std::optional<ChassisVelocity> estimateBodyVelocity(const std::array<WheelMotion, 4>& wheels);
