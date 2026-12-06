#pragma once

#include <cstdint>
#include "User/Debug/motor_test_result.hpp"

class SwerveModule;

namespace motor_speed_debug
{
enum class Axis : uint8_t
{
    Drive,
    Steering
};

void registerCommands(Axis axis);
MotorTestResult update(Axis axis, SwerveModule& wheel, bool permitted, float stick,
                       float dt_s, uint32_t now_ms);
}
