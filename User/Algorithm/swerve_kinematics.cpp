#include "swerve_kinematics.hpp"

#include <algorithm>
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

float desaturateWheelTargets(
    std::array<SwerveWheelTarget, 4>& targets,
    float max_wheel_speed_mps)
{
    if (!std::isfinite(max_wheel_speed_mps) || max_wheel_speed_mps <= 0.0f)
    {
        return 1.0f;
    }

    float max_speed = 0.0f;
    for (const auto& target : targets)
    {
        if (std::isfinite(target.speed_mps))
        {
            max_speed = std::max(max_speed, std::fabs(target.speed_mps));
        }
    }

    if (max_speed > max_wheel_speed_mps)
    {
        const float scale = max_wheel_speed_mps / max_speed;
        for (auto& target : targets)
        {
            target.speed_mps *= scale;
        }
        return scale;
    }

    return 1.0f;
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
    float stop_speed_mps,
    float flip_hysteresis_rad)
{
    // 停车时驱动速度归零，保持上一周期的目标舵向。
    if (std::fabs(target.speed_mps) <= stop_speed_mps)
    {
        return {
            0.0f,
            wrapAngleRad(previous_target_angle_rad)
        };
    }

    const float hysteresis = std::isfinite(flip_hysteresis_rad)
        ? std::clamp(flip_hysteresis_rad, 0.0f, PI * 0.25f)
        : 0.0f;

    const float normal_angle = wrapAngleRad(target.angle_rad);
    const float err_normal = std::fabs(wrapAngleRad(normal_angle - current_angle_rad));
    const float prev_normal = std::fabs(wrapAngleRad(normal_angle - previous_target_angle_rad));

    // 优先沿用与上一拍优化目标同侧的分支，仅当该侧距实际舵角超过 90° + hysteresis 时才翻转 180°。
    const bool prefer_flipped_by_prev = prev_normal > PI * 0.5f;
    const float flip_threshold = prefer_flipped_by_prev
        ? (PI * 0.5f - hysteresis)
        : (PI * 0.5f + hysteresis);

    if (err_normal > flip_threshold)
    {
        target.angle_rad = wrapAngleRad(normal_angle + PI);
        target.speed_mps = -target.speed_mps;
    }
    else
    {
        target.angle_rad = normal_angle;
    }

    return target;
}

ChassisVelocity referenceToBody(ChassisVelocity input, float reference_in_body_rad, float wz)
{
    const float c = std::cos(reference_in_body_rad);
    const float s = std::sin(reference_in_body_rad);
    return {c * input.vx - s * input.vy, s * input.vx + c * input.vy, wz};
}

std::optional<BodyVelocityEstimate> estimateBodyVelocityWithResidual(
    const std::array<WheelMotion, 4>& wheels)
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
    float mean_wheel_speed = 0.0f;
    std::array<float, 4> wheel_vx{};
    std::array<float, 4> wheel_vy{};
    for (std::size_t i = 0; i < wheels.size(); ++i)
    {
        const auto& wheel = wheels[i];
        const float x = wheel.position.x_m - center.x_m;
        const float y = wheel.position.y_m - center.y_m;
        wheel_vx[i] = wheel.speed_mps * std::cos(wheel.angle_rad);
        wheel_vy[i] = wheel.speed_mps * std::sin(wheel.angle_rad);
        mean_vx += wheel_vx[i] / wheels.size();
        mean_vy += wheel_vy[i] / wheels.size();
        moment += x * wheel_vy[i] - y * wheel_vx[i];
        radius_squared_sum += x * x + y * y;
        mean_wheel_speed += std::fabs(wheel.speed_mps) / wheels.size();
    }
    if (!(radius_squared_sum > 0.0f))
        return std::nullopt;
    const float wz = moment / radius_squared_sum;
    const ChassisVelocity velocity{mean_vx + wz * center.y_m, mean_vy - wz * center.x_m, wz};
    if (!std::isfinite(velocity.vx) || !std::isfinite(velocity.vy) ||
        !std::isfinite(wz) || !std::isfinite(mean_wheel_speed))
        return std::nullopt;

    // 反代刚体速度到四轮位，计算四轮实测矢量与理想刚体矢量的 RMS 残差。
    float sq_err_sum = 0.0f;
    for (std::size_t i = 0; i < wheels.size(); ++i)
    {
        const float rigid_vx = velocity.vx - velocity.wz * wheels[i].position.y_m;
        const float rigid_vy = velocity.vy + velocity.wz * wheels[i].position.x_m;
        const float dvx = wheel_vx[i] - rigid_vx;
        const float dvy = wheel_vy[i] - rigid_vy;
        sq_err_sum += dvx * dvx + dvy * dvy;
    }
    const float residual_mps = std::sqrt(sq_err_sum / static_cast<float>(wheels.size()));
    if (!std::isfinite(residual_mps))
        return std::nullopt;

    return BodyVelocityEstimate{velocity, residual_mps, mean_wheel_speed};
}

std::optional<ChassisVelocity> estimateBodyVelocity(const std::array<WheelMotion, 4>& wheels)
{
    const auto estimate = estimateBodyVelocityWithResidual(wheels);
    return estimate ? std::optional<ChassisVelocity>{estimate->velocity} : std::nullopt;
}
