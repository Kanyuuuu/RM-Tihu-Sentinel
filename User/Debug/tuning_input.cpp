#include "tuning_input.hpp"
#include "User/Module/Vofa.hpp"

namespace tuning_input
{
namespace
{
Source source = Source::Vofa;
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

    if (source == Source::Remote)
        return {source, changed, remote_target};
    // 切回 VOFA 时丢弃同周期的旧目标，等待新的阶跃。
    if (received && !changed)
        return {source, changed, value};
    return {source, changed, std::nullopt};
}
}
