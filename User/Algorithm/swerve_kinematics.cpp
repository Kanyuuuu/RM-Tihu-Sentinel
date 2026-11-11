#include "swerve_kinematics.hpp"

#include <cmath>

SwerveWheelTarget solveSwerveWheel(
    const ChassisVelocity& velocity,
    const WheelPosition& position)
{
    const float wheel_vx = velocity.vx - velocity.wz * position.y_m;
    const float wheel_vy = velocity.vy + velocity.wz * position.x_m;

    const float speed_mps = std::hypot(wheel_vx, wheel_vy);
    if (speed_mps == 0.0f)
    {
        return {};
    }

    return {speed_mps, std::atan2(wheel_vy, wheel_vx)};
}

namespace
{
constexpr float PI = 3.14159265358979323846f;
constexpr float TWO_PI = 2.0f * PI;
}

float wrapAngleRad(float angle_rad)
{
    float angle = std::fmod(angle_rad, TWO_PI);

    if (angle >= PI)
    {
        angle -= TWO_PI;
    }
    else if (angle < -PI)
    {
        angle += TWO_PI;
    }

    return angle;
}

SwerveWheelTarget optimizeSwerveTarget(
    SwerveWheelTarget target,
    float current_angle_rad,
    float previous_target_angle_rad,
    float stop_speed_mps)
{
    // 停车时驱动速度归零，保持上一周期的目标舵向。
    if (std::fabs(target.speed_mps) <= stop_speed_mps)
    {
        return {
            0.0f,
            wrapAngleRad(previous_target_angle_rad)
        };
    }

    // 使用实际舵向计算最近的转动距离。
    const float angle_error =
        wrapAngleRad(target.angle_rad - current_angle_rad);

    // 转动距离超过 90°，改用反向驱动。
    // 舵向翻转 180° 与速度反号必须同时进行。
    if (std::fabs(angle_error) > PI * 0.5f)
    {
        target.angle_rad += PI;
        target.speed_mps = -target.speed_mps;
    }

    target.angle_rad = wrapAngleRad(target.angle_rad);

    return target;
}
