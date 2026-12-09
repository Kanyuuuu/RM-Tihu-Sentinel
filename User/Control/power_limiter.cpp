#include "User/Control/power_limiter.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace power_limiter
{
namespace
{
constexpr float MAX_CURRENT_RAW = 16384.0f;
constexpr float RPM_TO_RAD_S = 2.0f * std::numbers::pi_v<float> / 60.0f;
constexpr float QUADRATIC_A_EPS = 1.0e-6f;
constexpr float LINEAR_B_EPS = 1.0e-6f;

struct QuadraticCoeffs
{
    float a = 0.0f;  // Σ k2 * I² (>= 0)
    float b = 0.0f;  // Σ kt * I * ω（加速为正，反接制动为负）
    float c = 0.0f;  // Σ k1 * ω² (>= 0)
    bool has_nonzero_current = false;
};

float sanitizeNonNegative(float value, float fallback)
{
    return (std::isfinite(value) && value >= 0.0f) ? value : fallback;
}

float sanitizePositive(float value, float fallback)
{
    return (std::isfinite(value) && value > 0.0f) ? value : fallback;
}

QuadraticCoeffs computeQuadraticCoeffs(
    const std::array<DriveMotorSample, 4>& motors,
    const MotorPowerModel& model)
{
    QuadraticCoeffs q{};
    const float raw_to_amp = sanitizePositive(model.max_current_a, 0.0f) / MAX_CURRENT_RAW;
    const float kt = sanitizeNonNegative(model.kt_nm_per_a, 0.0f);
    const float k1 = sanitizeNonNegative(model.k1_viscous, 0.0f);
    const float k2 = sanitizeNonNegative(model.k2_copper_ohm, 0.0f);

    for (const auto& motor : motors)
    {
        if (motor.desired_current_raw != 0)
        {
            q.has_nonzero_current = true;
        }
        const float current_a =
            std::clamp(static_cast<float>(motor.desired_current_raw),
                       -MAX_CURRENT_RAW, MAX_CURRENT_RAW) * raw_to_amp;
        const float omega_rad_s = static_cast<float>(motor.speed_rpm) * RPM_TO_RAD_S;

        q.a += k2 * current_a * current_a;
        q.b += kt * current_a * omega_rad_s;
        q.c += k1 * omega_rad_s * omega_rad_s;
    }

    return q;
}

float evaluatePowerW(const QuadraticCoeffs& q, float static_power_w, float scale)
{
    return static_power_w + q.a * scale * scale + q.b * scale + q.c;
}

// 在 k ∈ [0, 1] 内求最大可行缩减系数，使 A*k² + B*k + C <= budget_w；
// 若整条抛物线均高于 budget_w，则取抛物线在 [0, 1] 内的功率最小点。
float solveScaleFactor(const QuadraticCoeffs& q, float budget_w)
{
    if (!q.has_nonzero_current)
    {
        return 1.0f;
    }

    const float raw_motor_power = q.a + q.b + q.c;
    if (raw_motor_power <= budget_w)
    {
        return 1.0f;
    }

    const float d = q.c - budget_w;

    if (q.a > QUADRATIC_A_EPS)
    {
        const float disc = q.b * q.b - 4.0f * q.a * d;
        if (disc >= 0.0f)
        {
            const float root = (-q.b + std::sqrt(disc)) / (2.0f * q.a);
            return std::clamp(root, 0.0f, 1.0f);
        }
        // 无实根：取开口向上抛物线顶点 -B / (2A) 并钳位到 [0, 1]，
        // 加速时归 0，反接制动时自动保留最优回馈制动电流。
        const float vertex = -q.b / (2.0f * q.a);
        return std::clamp(vertex, 0.0f, 1.0f);
    }

    // 退化情形（k2 == 0）：线性不等式 B*k + D <= 0。
    if (q.b > LINEAR_B_EPS)
    {
        return std::clamp(-d / q.b, 0.0f, 1.0f);
    }
    return 0.0f;
}
}  // namespace

float computeAvailablePowerW(const PowerInput& input, const DrivePowerConfig& config)
{
    const float default_limit = sanitizePositive(config.default_power_limit_w, 100.0f);
    const float base_limit =
        (std::isfinite(input.power_limit_w) && input.power_limit_w > 0.0f)
            ? input.power_limit_w
            : default_limit;
    const float min_power =
        std::min(base_limit, sanitizeNonNegative(config.min_available_power_w, 0.0f));
    const float extra_power = sanitizeNonNegative(input.extra_power_w, 0.0f);

    if (!input.buffer_valid || !std::isfinite(input.buffer_energy_j))
    {
        const float fallback_scale = std::clamp(
            sanitizePositive(config.fallback_limit_scale, 0.90f), 0.1f, 1.0f);
        return std::max(min_power, base_limit * fallback_scale + extra_power);
    }

    const float buffer_j = std::max(0.0f, input.buffer_energy_j);
    const float target_buffer_j = sanitizeNonNegative(config.target_buffer_j, 35.0f);
    const float kp = sanitizeNonNegative(config.buffer_kp_w_per_j, 0.0f);
    const float max_boost = sanitizeNonNegative(config.max_surplus_boost_w, 0.0f);

    const float delta_p = std::min(kp * (buffer_j - target_buffer_j), max_boost);
    return std::max(min_power, base_limit + delta_p + extra_power);
}

float predictDriveTotalPowerW(
    const std::array<DriveMotorSample, 4>& motors,
    const DrivePowerConfig& config,
    float scale)
{
    const float static_w = sanitizeNonNegative(config.static_power_w, 0.0f);
    const QuadraticCoeffs q = computeQuadraticCoeffs(motors, config.drive_model);
    const float clamped_scale = std::isfinite(scale) ? std::clamp(scale, 0.0f, 1.0f) : 0.0f;
    return evaluatePowerW(q, static_w, clamped_scale);
}

PowerLimitResult limitDrivePower(
    const PowerInput& input,
    const std::array<DriveMotorSample, 4>& motors,
    const DrivePowerConfig& config)
{
    PowerLimitResult result{};
    const float static_w = sanitizeNonNegative(config.static_power_w, 0.0f);
    const QuadraticCoeffs q = computeQuadraticCoeffs(motors, config.drive_model);

    result.available_power_w = computeAvailablePowerW(input, config);
    result.predicted_raw_power_w = evaluatePowerW(q, static_w, 1.0f);

    if (!input.enabled)
    {
        for (std::size_t i = 0; i < motors.size(); ++i)
        {
            result.drive_currents[i] = static_cast<int16_t>(
                std::clamp(static_cast<float>(motors[i].desired_current_raw),
                           -MAX_CURRENT_RAW, MAX_CURRENT_RAW));
        }
        result.drive_scale = 1.0f;
        result.predicted_limited_power_w = result.predicted_raw_power_w;
        result.limited = false;
        return result;
    }

    const float motor_budget_w = std::max(0.0f, result.available_power_w - static_w);
    const float scale = solveScaleFactor(q, motor_budget_w);

    result.drive_scale = scale;
    result.limited = q.has_nonzero_current && (scale < 1.0f);
    result.predicted_limited_power_w = evaluatePowerW(q, static_w, scale);

    for (std::size_t i = 0; i < motors.size(); ++i)
    {
        // 向零截断确保量化后的电流幅值绝不超过连续功率边界。
        const float scaled = std::clamp(
            static_cast<float>(motors[i].desired_current_raw) * scale,
            -MAX_CURRENT_RAW, MAX_CURRENT_RAW);
        result.drive_currents[i] = static_cast<int16_t>(scaled);
    }

    return result;
}
}  // namespace power_limiter
