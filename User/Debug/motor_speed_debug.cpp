#include "motor_speed_debug.hpp"

#include "User/Config/chassis_build.hpp"
#include "User/Config/chassis_config.hpp"

#if CHASSIS_SPEED_TUNING

#include "motor_tuning_sample.hpp"
#include <algorithm>
#include <cmath>
#include "User/Module/Vofa.hpp"
#include "User/Module/SwerveModule.hpp"

namespace
{
constexpr bool drive_test = CHASSIS_CONTROL_MODE == CHASSIS_MODE_DRIVE_SPEED;
constexpr float limit_rpm = drive_test ? chassis_config::tuning::DRIVE_MAX_ROTOR_RPM
                                       : chassis_config::tuning::STEERING_MAX_ROTOR_RPM;
static_assert(limit_rpm > 0.0f);

struct CommandNames
{
    const char* kp;
    const char* ki;
    const char* kd;
    const char* rpm;
};
constexpr CommandNames names = drive_test
    ? CommandNames{"drive.kp", "drive.ki", "drive.kd", "drive.rpm"}
    : CommandNames{"steer.kp", "steer.ki", "steer.kd", "steer.rpm"};
}

namespace motor_speed_debug
{

void registerCommands()
{
    const char* const commands[] = {names.kp, names.ki, names.kd, names.rpm, "enable"};
    for (const char* name : commands)
    {
        const auto id = vofa.registerCommand(name);
        configASSERT(id != Vofa<Channelnum>::INVALID_COMMAND);
    }
}

namespace
{
struct SpeedRequest
{
    bool enabled;
    float rpm;
};

SpeedRequest readTarget(bool permitted, const tuning_input::Input& input)
{
    float enable_value;
    const bool has_enable = vofa.takeCommand("enable", enable_value);

    static bool vofa_enabled = false;
    static float held_rpm = 0.0f;
    if (!permitted || input.changed)
    {
        vofa_enabled = false;
        held_rpm = 0.0f;
    }
    if (!permitted)
        return {};
    if (input.source == tuning_input::Source::Remote)
        return {true, input.target.value_or(0.0f)};

    if (has_enable && !input.changed)
        vofa_enabled = enable_value >= 0.01f;
    if (!vofa_enabled)
    {
        held_rpm = 0.0f;
        return {};
    }
    if (input.target)
        held_rpm = std::clamp(*input.target, -limit_rpm, limit_rpm);
    return {true, held_rpm};
}

void updateSpeedGains(SwerveModule& module)
{
    const auto& pid = drive_test ? module.driveSpeedPid() : module.steeringSpeedPid();

    // 从当前参数开始，只覆盖本周期收到的有效参数。
    float kp = pid.kp;
    float ki = pid.ki;
    float kd = pid.kd;
    float value = 0.0f;

    if (vofa.takeCommand(names.kp, value) && value >= 0.0f)
    {
        kp = value;
    }

    if (vofa.takeCommand(names.ki, value) && value >= 0.0f)
    {
        ki = value;
    }

    if (vofa.takeCommand(names.kd, value) && value >= 0.0f)
    {
        kd = value;
    }

    // 模块负责最终校验；参数不变时不会复位 PID。
    if constexpr (drive_test)
        (void)module.setDriveSpeedGains(kp, ki, kd);
    else
        (void)module.setSteeringSpeedGains(kp, ki, kd);
}

}

MotorTestResult update(SwerveModule& wheel, bool permitted, float stick,
                      float dt_s, uint32_t now_ms)
{
    const bool online = drive_test ? wheel.isDriveOnline(now_ms) : wheel.isSteeringOnline(now_ms);
    const float stick_rpm = std::isfinite(stick) ? std::clamp(stick, -1.0f, 1.0f) * limit_rpm : 0.0f;
    const auto input = tuning_input::read(names.rpm, stick_rpm);
    const auto request = readTarget(permitted && online, input);
    updateSpeedGains(wheel);

    int16_t current = 0;
    if (request.enabled)
    {
        if constexpr (drive_test)
            current = wheel.updateDriveSpeedControl(request.rpm, dt_s, now_ms);
        else
            current = wheel.updateSteeringSpeedControl(request.rpm, dt_s, now_ms);
    }

    const MotorTestResult result{current, request.enabled};
    const auto feedback_rpm = drive_test ? wheel.drive().feedback().speed_rpm
                                         : wheel.steering().feedback().speed_rpm;
    const auto feedback_current = drive_test ? wheel.drive().feedback().current_raw
                                             : wheel.steering().feedback().current_raw;
    const auto& pid = drive_test ? wheel.driveSpeedPid() : wheel.steeringSpeedPid();
    publishMotorTuning({
        .target = request.rpm,
        .measured = static_cast<float>(feedback_rpm),
        .feedback_current_raw = feedback_current,
        .target_rpm = request.rpm,
        .feedback_rpm = feedback_rpm,
        .control = result,
        .source = input.source,
        .online = online
    }, pid);
    return result;
}
}

#endif
