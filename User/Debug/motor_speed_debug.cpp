#include "motor_speed_debug.hpp"
#include "tuning_input.hpp"

#include "User/Config/chassis_build.hpp"
#include "User/Config/chassis_config.hpp"

#if CHASSIS_SPEED_TUNING

#include <algorithm>
#include <cmath>
#include "User/Module/Vofa.hpp"
#include "User/Module/SwerveModule.hpp"

static_assert(
    Channelnum >= 16,
    "VOFA requires channels 9-15"
);

namespace
{
constexpr bool drive_test = CHASSIS_CONTROL_MODE == CHASSIS_MODE_DRIVE_SPEED;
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
static_assert(chassis_config::tuning::MAX_ROTOR_RPM > 0.0f);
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

SpeedRequest readTarget(bool permitted, float stick)
{
    constexpr float limit = chassis_config::tuning::MAX_ROTOR_RPM;
    const float stick_rpm = std::isfinite(stick) ? std::clamp(stick, -1.0f, 1.0f) * limit : 0.0f;
    const auto input = tuning_input::read(names.rpm, stick_rpm);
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
        return {true, stick_rpm};

    if (has_enable && !input.changed)
        vofa_enabled = enable_value >= 0.01f;
    if (!vofa_enabled)
    {
        held_rpm = 0.0f;
        return {};
    }
    if (input.target)
        held_rpm = std::clamp(*input.target, -limit, limit);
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

void publish(
    const SwerveModule& module, uint32_t now_ms,
    float target_rpm,
    int16_t command_raw)
{
    const auto& pid = drive_test ? module.driveSpeedPid() : module.steeringSpeedPid();

    const bool online = drive_test ? module.isDriveOnline(now_ms) : module.isSteeringOnline(now_ms);
    const int16_t rpm = drive_test ? module.drive().feedback().speed_rpm
                                   : module.steering().feedback().speed_rpm;
    const float values[] = {
        online ? 1.0f : 0.0f,
        target_rpm,
        static_cast<float>(rpm),
        static_cast<float>(command_raw),
        pid.kp,
        pid.ki,
        pid.kd
    };

    // 9：被测电机在线
    // 10：本周期目标 RPM
    // 11：反馈 RPM
    // 12：电流给定 raw
    // 13：Kp
    // 14：Ki
    // 15：Kd
    (void)vofa.set_channels(9, values, 7);
}

}

#endif
