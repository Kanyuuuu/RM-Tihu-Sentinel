#pragma once

#include <cstdint>

struct MotorTestResult
{
    int16_t current;  // 本拍给被测电机的电流协议原始值。
    bool active;      // 控制已激活时，电流给定也可能为零。
};
