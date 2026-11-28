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

void registerCommand();
// 每个控制周期只调用一次，同时消费非当前来源的串口目标。
Input read(const char* target_name, float remote_target);
}
