#pragma once

#include "User/Debug/motor_test_result.hpp"

class SwerveModule;

namespace steering_angle_debug
{
void registerCommands();
MotorTestResult update(SwerveModule& wheel, bool permitted, float clock_deg,
                      float dt_s, uint32_t now_ms);
}
