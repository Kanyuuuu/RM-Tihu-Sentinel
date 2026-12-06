#include "motor_speed_debug.hpp"

#include <algorithm>
#include <cmath>

#include "User/Config/chassis_config.hpp"
#include "User/Debug/motor_tuning_sample.hpp"
#include "User/Module/SwerveModule.hpp"

namespace motor_speed_debug
{
namespace
{
static_assert(chassis_config::tuning::DRIVE_MAX_ROTOR_RPM > 0.0f);
static_assert(chassis_config::tuning::STEERING_MAX_ROTOR_RPM > 0.0f);

const tuning_input::SpeedCommands& commandNames(Axis axis)
{
    return axis == Axis::Drive ? tuning_input::DRIVE_SPEED : tuning_input::STEER_SPEED;
}

float speedLimitRpm(Axis axis)
{
    return axis == Axis::Drive ? chassis_config::tuning::DRIVE_MAX_ROTOR_RPM
                               : chassis_config::tuning::STEERING_MAX_ROTOR_RPM;
}

void updateSpeedGains(Axis axis, SwerveModule& module)
{
    const auto& names = commandNames(axis);
    const auto& pid = axis == Axis::Drive ? module.driveSpeedPid() : module.steeringSpeedPid();
    const float kp = tuning_input::readGain(names.kp, pid.kp);
    const float ki = tuning_input::readGain(names.ki, pid.ki);
    const float kd = tuning_input::readGain(names.kd, pid.kd);

    // 模块负责最终校验；参数不变时不会复位 PID。
    if (axis == Axis::Drive)
        (void)module.setDriveSpeedGains(kp, ki, kd);
    else
        (void)module.setSteeringSpeedGains(kp, ki, kd);
}
}

void registerCommands(Axis axis)
{
    tuning_input::registerSpeedCommands(commandNames(axis));
}

MotorTestResult update(Axis axis, SwerveModule& wheel, bool permitted, float stick,
                       float dt_s, uint32_t now_ms)
{
    const bool drive_test = axis == Axis::Drive;
    const float limit_rpm = speedLimitRpm(axis);
    const auto& names = commandNames(axis);

    const bool online = drive_test ? wheel.isDriveOnline(now_ms) : wheel.isSteeringOnline(now_ms);
    const float stick_rpm = std::isfinite(stick) ? std::clamp(stick, -1.0f, 1.0f) * limit_rpm : 0.0f;
    const auto input = tuning_input::read(names.rpm, stick_rpm);
    static tuning_input::SpeedRequest request{};
    request = tuning_input::readSpeedRequest(input, permitted && online, limit_rpm, request);
    updateSpeedGains(axis, wheel);

    int16_t current = 0;
    if (request.enabled)
    {
        if (drive_test)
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
