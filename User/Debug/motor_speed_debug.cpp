#include "motor_speed_debug.hpp"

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
    const char* const common[] = {names.kp, names.ki, names.kd};
    for (const char* name : common)
    {
        const auto id = vofa.registerCommand(name);
        configASSERT(id != Vofa<Channelnum>::INVALID_COMMAND);
    }
    if constexpr (CHASSIS_DEBUG_RPM_FROM_VOFA)
    {
        const auto enable_id = vofa.registerCommand("enable");
        configASSERT(enable_id != Vofa<Channelnum>::INVALID_COMMAND);
        const auto id = vofa.registerCommand(names.rpm);
        configASSERT(id != Vofa<Channelnum>::INVALID_COMMAND);
    }
}

bool readEnabled(bool remote_allowed)
{
    if constexpr (!CHASSIS_DEBUG_RPM_FROM_VOFA)
    {
        return remote_allowed;
    }

    static bool run_requested = false;

    float value = 0.0f;
    const bool has_enable_command =
        vofa.takeCommand("enable", value);

    // 消费命令后再检查许可，避免命令留待恢复后执行。
    if (!remote_allowed)
    {
        run_requested = false;
        return false;
    }

    if (has_enable_command)
    {
        run_requested = value >= 0.01f;
    }

    return run_requested;
}

float readTargetRpm(bool enabled, float stick)
{
    constexpr float limit = chassis_config::tuning::MAX_ROTOR_RPM;
    if constexpr (CHASSIS_DEBUG_RPM_FROM_VOFA)
    {
        static float held_rpm = 0.0f;
        float value;
        const bool received = vofa.takeCommand(names.rpm, value);
        if (!enabled) held_rpm = 0.0f;
        else if (received && std::isfinite(value))
            held_rpm = std::clamp(value, -limit, limit);
        return held_rpm;
    }
    return enabled && std::isfinite(stick)
        ? std::clamp(stick, -1.0f, 1.0f) * limit : 0.0f;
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
