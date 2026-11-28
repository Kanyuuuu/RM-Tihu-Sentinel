#pragma once

#include <cmath>
#include <numbers>
#include "User/Config/chassis_config.hpp"

namespace clock_input
{
inline float clockHeadingDeg(float right, float up)
{
    constexpr float deadzone = chassis_config::tuning::CLOCK_STICK_DEADZONE;
    if (right * right + up * up <= deadzone * deadzone)
        return 0.0f;

    const float deg = std::atan2(right, up) * (180.0f / std::numbers::pi_v<float>);
    return deg < 0.0f ? deg + 360.0f : deg;
}
}
