#pragma once

#include "User/Debug/motor_test_result.hpp"

class SwerveModule;

namespace motor_speed_debug
{
void registerCommands();
MotorTestResult update(SwerveModule& wheel, bool permitted, float stick,
                      float dt_s, uint32_t now_ms);
}
