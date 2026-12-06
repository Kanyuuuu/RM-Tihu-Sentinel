#include "tuning_input.hpp"
#include "User/App/board.hpp"
#include <algorithm>
#include <cmath>

namespace tuning_input
{
namespace
{
Source source = Source::Vofa;
}

void registerCommand(Source initial_source)
{
    source = initial_source;
    const auto id = board::vofa().registerCommand("tune.source");
    configASSERT(id != Vofa::INVALID_COMMAND);
}

Input read(const char* target_name, float remote_target)
{
    const Source previous = source;
    float value;
    if (board::vofa().takeCommand("tune.source", value))
    {
        if (value == 0.0f)
            source = Source::Vofa;
        else if (value == 1.0f)
            source = Source::Remote;
    }

    const bool changed = source != previous;
    const bool received = board::vofa().takeCommand(target_name, value);

    if (source == Source::Remote)
        return {source, changed, remote_target};
    // 切回 VOFA 时丢弃同周期的旧目标，等待新的阶跃。
    if (received && !changed)
        return {source, changed, value};
    return {source, changed, std::nullopt};
}

void registerSpeedCommands(const SpeedCommands& names)
{
    for (const char* name : {names.kp, names.ki, names.kd, names.rpm, "enable"})
    {
        const auto id = board::vofa().registerCommand(name);
        configASSERT(id != Vofa::INVALID_COMMAND);
    }
}

float readGain(const char* name, float current)
{
    float value;
    return board::vofa().takeCommand(name, value) && std::isfinite(value) && value >= 0.0f ? value : current;
}

SpeedRequest readSpeedRequest(const Input& input, bool permitted, float limit_rpm,
                              SpeedRequest previous)
{
    float enable;
    const bool has_enable = board::vofa().takeCommand("enable", enable);
    if (!permitted)
        return {};
    if (input.source == Source::Remote)
        return {true, input.target.value_or(0.0f)};
    const bool enabled = has_enable ? enable >= 0.01f : previous.enabled;
    if (input.changed || !enabled)
        return {};

    const float rpm = input.target.value_or(previous.enabled ? previous.rpm : 0.0f);
    return {true, std::isfinite(rpm) ? std::clamp(rpm, -limit_rpm, limit_rpm) : 0.0f};
}
}
