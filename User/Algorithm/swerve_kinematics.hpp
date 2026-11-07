#pragma once

struct ChassisVelocity
{
    float vx = 0.0f;  // 向前，m/s
    float vy = 0.0f;  // 向左，m/s
    float wz = 0.0f;  // 逆时针，rad/s
};

struct WheelPosition
{
    float x_m = 0.0f;
    float y_m = 0.0f;
};

struct SwerveWheelTarget
{
    float speed_mps = 0.0f;
    float angle_rad = 0.0f;
};

SwerveWheelTarget solveSwerveWheel(
    const ChassisVelocity& velocity,
    const WheelPosition& position
);

