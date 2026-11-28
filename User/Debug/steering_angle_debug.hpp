#pragma once

#include <cstdint>

class SwerveModule;

namespace steering_angle_debug
{
struct Result
{
    int16_t current;
    bool active;
};

void registerCommands();
Result update(SwerveModule& wheel, bool permitted, float clock_deg,
              float dt_s, uint32_t now_ms);
}
