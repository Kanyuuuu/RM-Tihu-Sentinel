#include "tuning_input.hpp"
#include "User/Config/chassis_build.hpp"
#include "User/Module/Vofa.hpp"

namespace tuning_input
{
namespace
{
Source source = Source::Vofa;
// 速度模式 CH9–15 和角度模式 CH1–12 已有固定用途。
constexpr unsigned source_channel = CHASSIS_SPEED_TUNING ? 1 : 13;
static_assert(source_channel < Channelnum);
}

void registerCommand()
{
    const auto id = vofa.registerCommand("tune.source");
    configASSERT(id != Vofa<Channelnum>::INVALID_COMMAND);
}

Input read(const char* target_name, float remote_target)
{
    const Source previous = source;
    float value;
    if (vofa.takeCommand("tune.source", value))
    {
        if (value == 0.0f)
            source = Source::Vofa;
        else if (value == 1.0f)
            source = Source::Remote;
    }

    const bool changed = source != previous;
    const bool received = vofa.takeCommand(target_name, value);
    if (changed)
        vofa.set(source_channel, source == Source::Remote ? 1.0f : 0.0f);

    if (source == Source::Remote)
        return {source, changed, remote_target};
    // 切回 VOFA 时丢弃同周期的旧目标，等待新的阶跃。
    if (received && !changed)
        return {source, changed, value};
    return {source, changed, std::nullopt};
}
}
