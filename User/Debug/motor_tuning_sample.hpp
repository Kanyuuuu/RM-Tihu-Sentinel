#pragma once

#include <iterator>
#include "User/Control/pid.hpp"
#include "User/Debug/tuning_input.hpp"
#include "User/Module/Vofa.hpp"

struct MotorTuningSample
{
    float target;
    float measured;
    float feedback_effort;  // DJI 为电流原始值，DM4310 为输出轴扭矩 (N·m)。
    float target_rpm;
    float feedback_rpm;
    float command_effort;   // 与反馈使用相同单位。
    bool active;
    tuning_input::Source source;
    bool online;
};

// CH0/1 使用本模式的物理量，CH6/7 始终使用电机坐标的 RPM。
inline void publishMotorTuning(const MotorTuningSample& sample, const PID& pid)
{
    const float channels[] = {
        sample.target,                               // CH0
        sample.measured,                             // CH1
        pid.kp, pid.ki, pid.kd,                      // CH2–4
        sample.feedback_effort,                      // CH5
        sample.target_rpm,                           // CH6
        sample.feedback_rpm,                         // CH7
        sample.active ? 1.0f : 0.0f,                 // CH8
        sample.source == tuning_input::Source::Remote ? 1.0f : 0.0f, // CH9
        sample.command_effort,                       // CH10
        sample.online ? 1.0f : 0.0f                  // CH11
    };
    static_assert(std::size(channels) == Channelnum);
    vofa.set_channels(0, channels, std::size(channels));
}
