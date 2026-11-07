#include "swerve_kinematics.hpp"

#include <cmath>

SwerveWheelTarget solveSwerveWheel(
    const ChassisVelocity& velocity,
    const WheelPosition& position)
{
    const float wheel_vx = velocity.vx - velocity.wz * position.y_m;
    const float wheel_vy = velocity.vy + velocity.wz * position.x_m;

    const float speed_mps = std::hypot(wheel_vx, wheel_vy);
    if (speed_mps == 0.0f)
    {
        return {};
    }

    return {speed_mps, std::atan2(wheel_vy, wheel_vx)};
}
