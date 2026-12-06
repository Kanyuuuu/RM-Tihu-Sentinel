#include "User/Debug/steering_angle_debug.hpp"
#include "motor_tuning_sample.hpp"
#include "User/App/board.hpp"
#include "User/Module/SwerveModule.hpp"

#include <cmath>
#include <numbers>
#include <optional>

namespace steering_angle_debug
{
namespace
{
constexpr float rad_to_deg = 180.0f / std::numbers::pi_v<float>;
std::optional<SwerveWheelTarget> target;

float clockDeg(float vehicle_rad)
{
    const float deg = -vehicle_rad * rad_to_deg;
    return deg < 0.0f ? deg + 360.0f : deg;
}

void readGains(SwerveModule& wheel)
{
    const auto& pid = wheel.steeringAnglePid();
    float kp = pid.kp, ki = pid.ki, kd = pid.kd;
    auto read = [](const char* name, float& gain) {
        float value;
        if (board::vofa().takeCommand(name, value) && std::isfinite(value) && value >= 0.0f)
            gain = value;
    };
    read("steer.angle.kp", kp);
    read("steer.angle.ki", ki);
    read("steer.angle.kd", kd);
    wheel.setSteeringAngleGains(kp, ki, kd);
}
}

void registerCommands()
{
    const char* const names[] = {
        "steer.angle.deg",
        "steer.angle.kp", "steer.angle.ki", "steer.angle.kd"
    };
    for (const char* name : names)
    {
        const auto id = board::vofa().registerCommand(name);
        configASSERT(id != Vofa::INVALID_COMMAND);
    }
}

MotorTestResult update(SwerveModule& wheel, bool permitted, float clock_deg,
                      float dt_s, uint32_t now_ms)
{
    readGains(wheel);
    const auto input = tuning_input::read("steer.angle.deg", clock_deg);

    const float measured_rad = wheel.steeringAngleRad();
    const bool online = wheel.isSteeringOnline(now_ms);
    const bool ready = permitted && online && std::isfinite(measured_rad) &&
                       dt_s > 0.0f && dt_s < chassis_config::timing::MOTOR_FEEDBACK_TIMEOUT_MS * 0.001f;

    if (!ready || (input.changed && input.source == tuning_input::Source::Vofa))
        target.reset();
    else if (input.target && std::isfinite(*input.target))
    {
        const float angle_rad = wrapAngleRad(-std::fmod(*input.target, 360.0f) / rad_to_deg);
        target = SwerveWheelTarget{.speed_mps = 0.0f, .angle_rad = angle_rad};
    }

    const auto steering = wheel.updateSteeringControl(target, dt_s, now_ms);
    const auto& feedback = wheel.steering().feedback();
    const MotorTestResult result{steering.current, target.has_value()};
    publishMotorTuning({
        .target = target ? clockDeg(target->angle_rad) : 0.0f,
        .measured = online && std::isfinite(measured_rad) ? clockDeg(measured_rad) : 0.0f,
        .feedback_effort = static_cast<float>(feedback.current_raw),
        .target_rpm = steering.target_rpm,
        .feedback_rpm = static_cast<float>(feedback.speed_rpm),
        .command_effort = static_cast<float>(result.current),
        .active = result.active,
        .source = input.source,
        .online = online
    }, wheel.steeringAnglePid());
    return result;
}
}
