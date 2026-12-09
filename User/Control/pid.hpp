#pragma once

#include <algorithm>
#include <cmath>

struct PidDefaults
{
    float kp;
    float ki;
    float kd;
    float output_limit;  // 对称限幅，单位由控制环输出决定。
};

class PID
{
public:
    explicit PID(const PidDefaults& defaults)
        : PID(defaults.kp, defaults.ki, defaults.kd, defaults.output_limit) {}

    PID(float p, float i, float d, float limit)
        : PID(p, i, d, -limit, limit) {}

    PID(float p, float i, float d, float min_output, float max_output)
        : kp(p), ki(i), kd(d), output_min(min_output), output_max(max_output) {}

    float kp, ki, kd;
    float output_min, output_max;

    float update(float target, float feedback, float dt);

    // 已处理周期边界的误差，以及与反馈同坐标系的实测变化率。
    float updateWithFeedbackRate(float error, float feedback_rate, float dt);

    // 外部下游限幅（如功率限制）生效时钳位积分幅值，防止积分超调堆积。
    void clampIntegral(float max_abs_integral);
    float integral() const { return integral_; }
    void reset();

private:
    float applyTerms(float error, float d, float dt);
    float integral_ = 0.0f;
    float last_feedback_ = 0.0f;
    bool initialized_ = false;
};

