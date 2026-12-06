#pragma once

#include <optional>

namespace tuning_input
{
enum class Source { Vofa, Remote };

struct Input
{
    Source source;
    bool changed;
    std::optional<float> target;
};

void registerCommand(Source initial_source = Source::Vofa);
// 每个控制周期只调用一次，同时消费非当前来源的串口目标。
Input read(const char* target_name, float remote_target);

struct SpeedCommands
{
    const char* kp;
    const char* ki;
    const char* kd;
    const char* rpm;
};
inline constexpr SpeedCommands DRIVE_SPEED{"drive.kp", "drive.ki", "drive.kd", "drive.rpm"};
inline constexpr SpeedCommands STEER_SPEED{"steer.kp", "steer.ki", "steer.kd", "steer.rpm"};

struct SpeedRequest
{
    bool enabled;
    float rpm;
};

void registerSpeedCommands(const SpeedCommands& names);
float readGain(const char* name, float current);
SpeedRequest readSpeedRequest(const Input& input, bool permitted, float limit_rpm,
                              SpeedRequest previous);
}
