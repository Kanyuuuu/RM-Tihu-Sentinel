#include "swerve_kinematics.hpp"

#include <cmath>
#include <numbers>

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
constexpr float PI = std::numbers::pi_v<float>;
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

ChassisVelocity referenceToBody(ChassisVelocity input, float reference_in_body_rad, float wz)
{
    const float c = std::cos(reference_in_body_rad);
    const float s = std::sin(reference_in_body_rad);
    return {c * input.vx - s * input.vy, s * input.vx + c * input.vy, wz};
}

std::optional<ChassisVelocity> estimateBodyVelocity(const std::array<WheelMotion, 4>& wheels)
{
    WheelPosition center{};
    for (const auto& wheel : wheels)
    {
        center.x_m += wheel.position.x_m / wheels.size();
        center.y_m += wheel.position.y_m / wheels.size();
    }

    // 轮位减去中心后，平移项在角速度的最小二乘方程中抵消。
    float mean_vx = 0.0f;
    float mean_vy = 0.0f;
    float moment = 0.0f;
    float radius_squared_sum = 0.0f;
    for (const auto& wheel : wheels)
    {
        const float x = wheel.position.x_m - center.x_m;
        const float y = wheel.position.y_m - center.y_m;
        const float wheel_vx = wheel.speed_mps * std::cos(wheel.angle_rad);
        const float wheel_vy = wheel.speed_mps * std::sin(wheel.angle_rad);
        mean_vx += wheel_vx / wheels.size();
        mean_vy += wheel_vy / wheels.size();
        moment += x * wheel_vy - y * wheel_vx;
        radius_squared_sum += x * x + y * y;
    }
    if (!(radius_squared_sum > 0.0f))
        return std::nullopt;
    const float wz = moment / radius_squared_sum;
    const ChassisVelocity velocity{mean_vx + wz * center.y_m, mean_vy - wz * center.x_m, wz};
    if (!std::isfinite(velocity.vx) || !std::isfinite(velocity.vy) || !std::isfinite(wz))
        return std::nullopt;
    return velocity;
}
