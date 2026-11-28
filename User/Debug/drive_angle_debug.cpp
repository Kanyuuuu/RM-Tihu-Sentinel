#include "User/Config/chassis_build.hpp"
#include "User/Config/chassis_config.hpp"

#if CHASSIS_CONTROL_MODE == CHASSIS_MODE_DRIVE_ANGLE

#include "drive_angle_debug.hpp"
#include "tuning_input.hpp"
#include "User/Module/SwerveModule.hpp"
#include "User/Module/Vofa.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>

namespace drive_angle_debug
{
namespace
{
constexpr int counts_per_turn = 8192;
constexpr float ratio = chassis_config::geometry::DRIVE_GEAR_RATIO;
constexpr int direction =
    chassis_config::modules::MODULES[chassis_config::tuning::MODULE_INDEX].drive_direction;
static_assert(ratio > 0 && (direction == 1 || direction == -1));
static_assert(Channelnum >= 13);

enum class State { Waiting, Ready, Active, Lost };

State state = State::Waiting;
int previous_raw = 0;
int previous_rpm = 0;
uint32_t previous_rx_ms = 0;
int64_t rotor_counts = 0;
float target_deg = 0.0f;

// 输入为输出轴角度 (deg)，输出为输出轴转速 (RPM)。
PID angle_pid{chassis_config::tuning::DRIVE_ANGLE};

float measuredAngleDeg()
{
    return static_cast<float>(rotor_counts) *
           (360.0f * direction / (counts_per_turn * ratio));
}

float nearestClockTarget(float heading_deg, float measured_deg)
{
    // 选离实测角最近的一圈，恰差半圈时取正向。
    const float turns = std::floor((measured_deg - heading_deg) / 360.0f + 0.5f);
    return heading_deg + 360.0f * turns;
}

void readGains()
{
    bool changed = false;
    auto read = [&](const char* name, float& gain)
    {
        float value;
        if (vofa.takeCommand(name, value) && std::isfinite(value) &&
            value >= 0.0f && value != gain)
        {
            gain = value;
            changed = true;
        }
    };

    read("angle.kp", angle_pid.kp);
    read("angle.ki", angle_pid.ki);
    read("angle.kd", angle_pid.kd);
    if (changed)
        angle_pid.reset();
}

void clearReference(SwerveModule& wheel, State next)
{
    angle_pid.reset();
    wheel.resetControl();
    rotor_counts = 0;
    target_deg = 0.0f;
    state = next;
}

bool accumulate(const M3508::Feedback& feedback, uint32_t rx_ms)
{
    const uint32_t elapsed_ms = rx_ms - previous_rx_ms;
    const int rpm = feedback.speed_rpm;
    const int speed = std::max(std::abs(rpm), std::abs(previous_rpm));

    // 加 1 ms 覆盖时间戳量化误差。半圈相当于 30000 RPM·ms。
    if (elapsed_ms >= chassis_config::timing::MOTOR_FEEDBACK_TIMEOUT_MS ||
        speed * (elapsed_ms + 1U) >= 30000U)
        return false;

    int delta = static_cast<int>(feedback.angle_raw) - previous_raw;
    if (std::abs(delta) == counts_per_turn / 2)
        return false;

    if (delta > counts_per_turn / 2)
        delta -= counts_per_turn;
    else if (delta < -counts_per_turn / 2)
        delta += counts_per_turn;

    rotor_counts += delta;
    previous_raw = feedback.angle_raw;
    previous_rpm = rpm;
    previous_rx_ms = rx_ms;
    return true;
}
}

void registerCommands()
{
    const char* const names[] = {
        "angle.deg",
        "angle.kp", "angle.ki", "angle.kd"
    };
    for (const char* name : names)
    {
        const auto id = vofa.registerCommand(name);
        configASSERT(id != Vofa<Channelnum>::INVALID_COMMAND);
    }
}

Result update(SwerveModule& wheel, bool permitted, float clock_deg,
              float dt_s, uint32_t now_ms)
{
    readGains();
    const auto input = tuning_input::read("angle.deg", clock_deg);
    const auto& feedback = wheel.drive().feedback();
    const bool online = wheel.isDriveOnline(now_ms);
    const uint32_t rx_ms = wheel.driveLastFeedbackMs();

    const bool valid =
        online && feedback.angle_raw < counts_per_turn && std::isfinite(dt_s) &&
        dt_s > 0.0f && dt_s < chassis_config::timing::MOTOR_FEEDBACK_TIMEOUT_MS * 0.001f;

    if (!permitted)
    {
        if (state != State::Waiting)
            clearReference(wheel, State::Waiting);
    }
    else if (state == State::Waiting)
    {
        if (valid)
        {
            previous_raw = feedback.angle_raw;
            previous_rpm = feedback.speed_rpm;
            previous_rx_ms = rx_ms;
            state = State::Ready;
        }
    }
    else if (state != State::Lost)
    {
        if (!valid || !accumulate(feedback, rx_ms))
        {
            clearReference(wheel, State::Lost);
        }
        else if (input.changed && input.source == tuning_input::Source::Vofa)
        {
            angle_pid.reset();
            wheel.resetControl();
            target_deg = measuredAngleDeg();
            state = State::Ready;
        }
        else if (input.target && std::isfinite(*input.target))
        {
            target_deg = input.source == tuning_input::Source::Remote
                ? nearestClockTarget(*input.target, measuredAngleDeg()) : *input.target;
            state = State::Active;
        }
    }

    const float measured_deg = measuredAngleDeg();

    float rotor_target_rpm = 0.0f;
    int16_t current = 0;
    if (state == State::Active)
    {
        const float output_rpm = angle_pid.update(target_deg, measured_deg, dt_s);
        rotor_target_rpm = output_rpm * ratio * direction;
        current = wheel.updateDriveSpeedControl(rotor_target_rpm, dt_s, now_ms);
    }

    // CH1–6：目标角、实测角、误差 (deg)、外环 P/I/D。
    // CH7–9：零点状态 (-1 丢失、0 等待、1 有效)、角度环运行、电机在线。
    // CH10–12：内环目标和反馈 (转子 RPM)、电流给定 raw。
    const float reference =
        state == State::Lost ? -1.0f : (state == State::Waiting ? 0.0f : 1.0f);
    const float trace[] = {
        target_deg, measured_deg, target_deg - measured_deg,
        angle_pid.kp, angle_pid.ki, angle_pid.kd,
        reference, state == State::Active ? 1.0f : 0.0f, online ? 1.0f : 0.0f,
        rotor_target_rpm, static_cast<float>(feedback.speed_rpm), static_cast<float>(current)
    };
    vofa.set_channels(1, trace, std::size(trace));
    return {current, state == State::Active};
}
}
#endif
