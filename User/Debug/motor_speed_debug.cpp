#include "motor_speed_debug.hpp"

#include "User/Config/chassis_build.hpp"
#include "User/Config/chassis_config.hpp"

#if CHASSIS_SPEED_TUNING

#include "motor_tuning_sample.hpp"
#include <algorithm>
#include <cmath>
#include "User/Module/SwerveModule.hpp"

namespace
{
constexpr bool drive_test = CHASSIS_CONTROL_MODE == CHASSIS_MODE_DRIVE_SPEED;
constexpr float limit_rpm = drive_test ? chassis_config::tuning::DRIVE_MAX_ROTOR_RPM
                                       : chassis_config::tuning::STEERING_MAX_ROTOR_RPM;
static_assert(limit_rpm > 0.0f);

constexpr auto names = drive_test ? tuning_input::DRIVE_SPEED : tuning_input::STEER_SPEED;
}

namespace motor_speed_debug
{

void registerCommands()
{
    tuning_input::registerSpeedCommands(names);
}

namespace
{
void updateSpeedGains(SwerveModule& module)
{
    const auto& pid = drive_test ? module.driveSpeedPid() : module.steeringSpeedPid();
    const float kp = tuning_input::readGain(names.kp, pid.kp);
    const float ki = tuning_input::readGain(names.ki, pid.ki);
    const float kd = tuning_input::readGain(names.kd, pid.kd);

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
    static tuning_input::SpeedRequest request{};
    request = tuning_input::readSpeedRequest(input, permitted && online, limit_rpm, request);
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
        .feedback_effort = static_cast<float>(feedback_current),
        .target_rpm = request.rpm,
        .feedback_rpm = static_cast<float>(feedback_rpm),
        .command_effort = static_cast<float>(result.current),
        .active = result.active,
        .source = input.source,
        .online = online
    }, pid);
    return result;
}
}

#endif
