#include "pid.hpp"


float PID::update(float target, float feedback, float dt)
{
    if (!std::isfinite(target) || !std::isfinite(feedback) || !std::isfinite(dt) || dt <= 0.0f) {
        reset();
        return 0.0f;
    }
    const float d = initialized_ && kd != 0.0f
        ? -kd * (feedback - last_feedback_) / dt
        : 0.0f;
    last_feedback_ = feedback;
    initialized_ = true;
    return applyTerms(target - feedback, d, dt);
}

float PID::updateWithFeedbackRate(float error, float feedback_rate, float dt)
{
    initialized_ = false;  // 下次切回差分接口时重新采集首个反馈。
    return applyTerms(error, -kd * feedback_rate, dt);
}

float PID::applyTerms(float error, float d, float dt)
{
    if (!std::isfinite(dt) || dt <= 0.0f ||
        !std::isfinite(kp) || !std::isfinite(ki) || !std::isfinite(kd) ||
        !std::isfinite(output_min) || !std::isfinite(output_max) ||
        output_min >= output_max) {
        reset();
        return 0.0f;
    }
    const float p = kp * error;
    const float integral_limit = std::max(std::fabs(output_min), std::fabs(output_max));
    const float old_integral = std::clamp(integral_, -integral_limit, integral_limit);
    const float integral_step = ki * error * dt;
    const float next_integral = old_integral + integral_step;
    const float old_output = p + old_integral + d;

    if (!std::isfinite(error) || !std::isfinite(p) || !std::isfinite(d) ||
        !std::isfinite(integral_step) || !std::isfinite(next_integral) ||
        !std::isfinite(old_output)) {
        reset();
        return 0.0f;
    }

    float candidate = std::clamp(next_integral, -integral_limit, integral_limit);
    const float proposed = p + candidate + d;
    if (!std::isfinite(proposed)) {
        reset();
        return 0.0f;
    }

    // 只接受到输出边界为止的积分；已饱和时允许积分向内恢复。
    if (candidate > old_integral && proposed > output_max) {
        candidate = old_output >= output_max
            ? old_integral
            : std::min(candidate, old_integral + (output_max - old_output));
    } else if (candidate < old_integral && proposed < output_min) {
        candidate = old_output <= output_min
            ? old_integral
            : std::max(candidate, old_integral + (output_min - old_output));
    }
    integral_ = candidate;

    return std::clamp(p + integral_ + d, output_min, output_max);
}

void PID::clampIntegral(float max_abs_integral)
{
    if (!std::isfinite(max_abs_integral) || max_abs_integral <= 0.0f) {
        integral_ = 0.0f;
        return;
    }
    integral_ = std::clamp(integral_, -max_abs_integral, max_abs_integral);
}

void PID::reset()
{
    integral_ = 0.0f;
    last_feedback_ = 0.0f;
    initialized_ = false;
}