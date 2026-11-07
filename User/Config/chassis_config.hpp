#pragma once

#include "User/Algorithm/swerve_kinematics.hpp"

namespace chassis_config
{
inline constexpr float WHEELBASE_M = 0.40f;
inline constexpr float TRACK_WIDTH_M = 0.30f;

inline constexpr float HALF_LENGTH_M = WHEELBASE_M * 0.5f;
inline constexpr float HALF_WIDTH_M = TRACK_WIDTH_M * 0.5f;

inline constexpr WheelPosition WHEEL_POSITIONS[4] = {
    {+HALF_LENGTH_M, +HALF_WIDTH_M},  // 左前，ID 1
    {+HALF_LENGTH_M, -HALF_WIDTH_M},  // 右前，ID 2
    {-HALF_LENGTH_M, -HALF_WIDTH_M},  // 右后，ID 3
    {-HALF_LENGTH_M, +HALF_WIDTH_M},  // 左后，ID 4
};
}
