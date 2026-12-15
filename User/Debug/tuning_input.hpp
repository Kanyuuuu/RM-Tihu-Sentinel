#pragma once

#include <cstdint>
#include <optional>

namespace tuning_input
{
// 调参任务须观察到失能拍，即使新帧恰在前一帧超时的那一拍到达。
class RemoteLink
{
public:
    bool update(std::optional<uint32_t> received_ms, bool interrupted,
                uint32_t now_ms, uint32_t timeout_ms)
    {
        if (interrupted || (online_ && received_ms && *received_ms - last_ms_ >= timeout_ms))
        {
            online_ = false;
            return false;
        }
        if (received_ms)
        {
            last_ms_ = *received_ms;
            online_ = true;
        }
        if (now_ms - last_ms_ >= timeout_ms)
            online_ = false;
        return online_;
    }

private:
    bool online_ = false;
    uint32_t last_ms_ = 0;
};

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
