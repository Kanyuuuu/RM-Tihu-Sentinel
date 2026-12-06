#include "User/Config/chassis_build.hpp"
#include "User/Config/chassis_config.hpp"

#if CHASSIS_CONTROL_MODE == CHASSIS_MODE_DRIVE_ANGLE

#include "drive_angle_debug.hpp"
#include "motor_tuning_sample.hpp"
#include "User/Module/SwerveModule.hpp"
#include "User/Module/Vofa.hpp"

#include <algorithm>
#include <cmath>

namespace drive_angle_debug
{
namespace
{
constexpr int counts_per_turn = 8192;
constexpr float ratio = chassis_config::geometry::DRIVE_GEAR_RATIO;
constexpr int direction =
    chassis_config::modules::MODULES[chassis_config::tuning::MODULE_INDEX].drive_direction;
static_assert(ratio > 0 && (direction == 1 || direction == -1));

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

MotorTestResult update(SwerveModule& wheel, bool permitted, float clock_deg,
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

    // 先建立零点，或用本拍反馈更新累计角度。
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
    else if (state != State::Lost && (!valid || !accumulate(feedback, rx_ms)))
    {
        clearReference(wheel, State::Lost);
    }

    const float measured_deg = measuredAngleDeg();

    // 零点就绪后即可采用本拍目标。
    if (state == State::Ready || state == State::Active)
    {
        if (input.changed && input.source == tuning_input::Source::Vofa)
        {
            angle_pid.reset();
            wheel.resetControl();
            target_deg = measured_deg;
            state = State::Ready;
        }
        else if (input.target && std::isfinite(*input.target))
        {
            target_deg = input.source == tuning_input::Source::Remote
                ? nearestClockTarget(*input.target, measured_deg)
                : *input.target;
            state = State::Active;
        }
    }

    float rotor_target_rpm = 0.0f;
    int16_t current = 0;
    if (state == State::Active)
    {
        const float output_rpm = angle_pid.update(target_deg, measured_deg, dt_s);
        rotor_target_rpm = output_rpm * ratio * direction;
        current = wheel.updateDriveSpeedControl(rotor_target_rpm, dt_s, now_ms);
    }

    const MotorTestResult result{current, state == State::Active};
    publishMotorTuning({
        .target = target_deg,
        .measured = measured_deg,
        .feedback_effort = static_cast<float>(feedback.current_raw),
        .target_rpm = rotor_target_rpm,
        .feedback_rpm = static_cast<float>(feedback.speed_rpm),
        .command_effort = static_cast<float>(result.current),
        .active = result.active,
        .source = input.source,
        .online = online
    }, angle_pid);
    return result;
}
}
#endif
