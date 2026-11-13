#pragma once

#include <algorithm>
#include <cmath>

class PID
{
public:
    PID(float p, float i, float d, float limit)
        : PID(p, i, d, -limit, limit) {}

    PID(float p, float i, float d, float min_output, float max_output)
        : kp(p), ki(i), kd(d), output_min(min_output), output_max(max_output) {}

    float kp, ki, kd;
    float output_min, output_max;

    float update(float target, float feedback, float dt);

    void reset();

private:
    float integral_ = 0.0f;
    float last_feedback_ = 0.0f;
    bool initialized_ = false;
};

