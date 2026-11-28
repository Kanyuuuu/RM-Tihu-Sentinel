#include "chassis.hpp"

#include "main.h"
#include "tim.h"

#include <cmath>
#include <iterator>

#if CHASSIS_SPEED_TUNING

#include "User/Debug/motor_speed_debug.hpp"

static_assert(
    chassis_config::tuning::MODULE_INDEX < 4,
    "Invalid debug module"
);

#elif CHASSIS_CONTROL_MODE == CHASSIS_MODE_DRIVE_ANGLE
#include "User/Debug/drive_angle_debug.hpp"
#elif CHASSIS_CONTROL_MODE == CHASSIS_MODE_STEERING_ANGLE
#include "User/Debug/steering_angle_debug.hpp"
#endif

namespace
{
using namespace chassis_config::modules;

constexpr bool supportedMotorAddresses()
{
    for (const auto& wheel : MODULES)
    {
        const M3508 drive{wheel.drive_id};
        const GM6020 steering{wheel.steering_id};
        if (!drive.hasValidId() || !steering.hasValidId() ||
            !BspCan::supportsFeedbackId(drive.feedbackId()) ||
            !BspCan::supportsFeedbackId(steering.feedbackId()))
            return false;
    }
    return true;
}

constexpr bool uniqueFeedbackAddresses()
{
    for (std::size_t i = 0; i < std::size(MODULES); ++i)
    {
        const auto& wheel = MODULES[i];
        for (std::size_t j = 0; j < std::size(MODULES); ++j)
        {
            const auto& other = MODULES[j];
            if (i < j && (wheel.drive_id == other.drive_id ||
                          wheel.steering_id == other.steering_id))
                return false;

            if (DRIVE_BUS == STEERING_BUS &&
                M3508{wheel.drive_id}.feedbackId() == GM6020{other.steering_id}.feedbackId())
                return false;
        }
    }
    return true;
}

constexpr bool oneCommandGroupPerAxis()
{
    const auto drive_group = M3508{MODULES[0].drive_id}.commandId();
    const auto steering_group = GM6020{MODULES[0].steering_id}.commandId();
    for (const auto& wheel : MODULES)
    {
        if (M3508{wheel.drive_id}.commandId() != drive_group ||
            GM6020{wheel.steering_id}.commandId() != steering_group)
            return false;
    }
    return true;
}

static_assert(supportedMotorAddresses(), "Motor ID is invalid or has no CAN receive mailbox");
static_assert(uniqueFeedbackAddresses(), "Duplicate motor feedback ID on the same CAN bus");
static_assert(oneCommandGroupPerAxis(), "Each axis must fit in a single CAN command frame");

BspCan& chassisBus(CanBus bus)
{
    return bus == CanBus::Can1 ? can1() : can2();
}
}

void Chassis::init()
{
    for (auto& module : modules_)
    {
        if (!module.bindFeedbackMailboxes(
                chassisBus(chassis_config::modules::STEERING_BUS),
                chassisBus(chassis_config::modules::DRIVE_BUS)))
        {
            // 电机配置与 mailbox 配置不匹配。
            Error_Handler();
            return;
        }
    }
}

void Chassis::updateFeedback()
{
    for (auto& module : modules_)
    {
        module.updateFeedback();
    }
}

ChassisStatus Chassis::status() const
{
    return status_;
}

void Chassis::updateStatus(const ChassisCommand& command, bool command_fresh,
                           uint32_t now_ms, ChassisOutputResult output)
{
    ChassisStatus next{};
    next.updated = true;
    next.updated_at_ms = now_ms;
    next.enabled_requested = command.enabled;
    next.command_fresh = command_fresh;
    next.mode = mode_;
    next.control_velocity = control_velocity_;
    next.output = output;
    next.drive_submit_failures = drive_submit_failures_;
    next.steering_submit_failures = steering_submit_failures_;

    for (uint32_t i = 0; i < 4; ++i)
    {
        next.steering_online[i] = modules_[i].isSteeringOnline(now_ms);
        next.drive_online[i] = modules_[i].isDriveOnline(now_ms);
    }

    status_ = next;
}

void Chassis::resetControl()
{
    control_velocity_ = {};
    // 恢复运行时重新建立闭环时间基准。
    control_time_ready_ = false;

    for (auto& module : modules_)
    {
        // 复位 PID 和目标，不发送 CAN。
        module.resetControl();
    }
}

#if CHASSIS_CONTROL_MODE == CHASSIS_MODE_NORMAL
static ChassisMode resolveMode(const ChassisCommand& command, bool command_fresh)
{
    const bool allowed = command_fresh && command.enabled;
    if (!allowed || !std::isfinite(command.velocity.vx) ||
        !std::isfinite(command.velocity.vy))
    {
        return ChassisMode::NoForce;
    }

    switch (command.mode)
    {
    case ChassisMode::Independent:
        return std::isfinite(command.velocity.wz)
            ? ChassisMode::Independent : ChassisMode::NoForce;
    case ChassisMode::Spin:
        return std::isfinite(command.spin_speed_rad_s)
            ? ChassisMode::Spin : ChassisMode::NoForce;
    default:
        return ChassisMode::NoForce;
    }
}
#endif

Chassis::WheelTargets Chassis::solveWheelTargets(const ChassisVelocity& velocity) const
{
    WheelTargets raw_targets{};

    for (uint32_t i = 0; i < raw_targets.size(); ++i)
    {
        raw_targets[i] = solveSwerveWheel(
            velocity,
            modules_[i].position()
        );
    }

    return raw_targets;
}

Chassis::Currents Chassis::runControlCycle(
    const ChassisCommand& command, bool command_fresh, uint32_t now_ms)
{
#if CHASSIS_CONTROL_MODE == CHASSIS_MODE_NORMAL
    return runChassisControl(command, command_fresh, now_ms);

#elif CHASSIS_CONTROL_MODE == CHASSIS_MODE_DRIVE_SPEED || \
      CHASSIS_CONTROL_MODE == CHASSIS_MODE_STEERING_SPEED
    return runMotorSpeedTest(command, command_fresh, now_ms);

#elif CHASSIS_ANGLE_TUNING
    constexpr auto i = chassis_config::tuning::MODULE_INDEX;
    static_assert(i < 4);

    const bool permitted = command_fresh && command.enabled &&
                           command.mode == ChassisMode::Independent;
    Currents currents{};
#if CHASSIS_CONTROL_MODE == CHASSIS_MODE_STEERING_ANGLE
    const auto result = steering_angle_debug::update(
        modules_[i], permitted, command.debug_clock_deg, controlDt(), now_ms);
    currents[i].steer = result.current;
#else
    const auto result = drive_angle_debug::update(
        modules_[i], permitted, command.debug_clock_deg, controlDt(), now_ms);
    currents[i].drive = result.current;
#endif
    mode_ = result.active ? ChassisMode::Independent : ChassisMode::NoForce;
    return currents;

#else
#error "Unhandled chassis control mode"
#endif
}

#if CHASSIS_SPEED_TUNING
Chassis::Currents Chassis::runMotorSpeedTest(
    const ChassisCommand& command, bool command_fresh, uint32_t now_ms)
{
    const bool remote_allowed = command_fresh && command.enabled &&
                                command.mode == ChassisMode::Independent;
    constexpr auto i = chassis_config::tuning::MODULE_INDEX;
    auto& wheel = modules_[i];
    const bool online = CHASSIS_CONTROL_MODE == CHASSIS_MODE_DRIVE_SPEED
        ? wheel.isDriveOnline(now_ms) : wheel.isSteeringOnline(now_ms);
    const auto request = motor_speed_debug::readTarget(remote_allowed && online, command.debug_speed_stick);
    mode_ = request.enabled ? ChassisMode::Independent : ChassisMode::NoForce;
    debug_target_rpm_ = request.rpm;
    motor_speed_debug::updateSpeedGains(wheel);

    if (mode_ == ChassisMode::NoForce)
    {
        resetControl();
        return {};
    }

    Currents currents{};
    const float dt_s = controlDt();
    if constexpr (CHASSIS_CONTROL_MODE == CHASSIS_MODE_DRIVE_SPEED)
    {
        currents[i].drive = wheel.updateDriveSpeedControl(debug_target_rpm_, dt_s, now_ms);
    }
    else
    {
        currents[i].steer = wheel.updateSteeringSpeedControl(debug_target_rpm_, dt_s, now_ms);
    }
    return currents;
}
#elif CHASSIS_CONTROL_MODE == CHASSIS_MODE_NORMAL
Chassis::Currents Chassis::runChassisControl(
    const ChassisCommand& command, bool command_fresh, uint32_t now_ms)
{
    mode_ = resolveMode(command, command_fresh);
    if (mode_ == ChassisMode::NoForce)
    {
        resetControl();
        return {};
    }

    control_velocity_ = command.velocity;
    if (mode_ == ChassisMode::Spin)
    {
        control_velocity_.wz = command.spin_speed_rad_s;
    }

    const auto raw_targets = solveWheelTargets(control_velocity_);
    std::array<std::optional<SwerveWheelTarget>, 4> targets{};
    for (uint32_t i = 0; i < targets.size(); ++i)
    {
        targets[i] = modules_[i].prepareTarget(raw_targets[i], now_ms);
    }

    const float dt_s = controlDt();
    Currents currents{};
    for (uint32_t i = 0; i < currents.size(); ++i)
    {
        auto& wheel = modules_[i];
        currents[i].drive = wheel.updateDriveControl(targets[i], dt_s, now_ms);
        currents[i].steer = wheel.updateSteeringControl(targets[i], dt_s, now_ms);
    }
    return currents;
}
#endif

float Chassis::controlDt()
{
    const uint32_t now_tick = __HAL_TIM_GET_COUNTER(&htim2);

    float dt_s = 0.0f;

    if (control_time_ready_)
    {
        dt_s = static_cast<float>(
            now_tick - last_control_tick_
        ) / TIM2_COUNTER_HZ;
    }

    last_control_tick_ = now_tick;
    control_time_ready_ = true;
    return dt_s;
}

ChassisOutputResult Chassis::sendOutput(const Currents& currents)
{
    // 沿用当前配置：四个驱动电机同组，四个转向电机同组。
    auto drive_frame = modules_[0].drive().newFrame();
    auto steering_frame = modules_[0].steering().newFrame();

    ChassisOutputResult output{};
    output.frames_packed = true;

    for (uint32_t i = 0; i < currents.size(); ++i)
    {
        const auto& module = modules_[i];

        const bool drive_packed =
            module.drive().writeCurrentTo(drive_frame, currents[i].drive);

        const bool steering_packed =
            module.steering().writeCurrentTo(steering_frame, currents[i].steer);

        output.frames_packed = output.frames_packed && drive_packed && steering_packed;
    }

    // 两次发送分别执行，不能用短路表达式跳过第二次。
    output.drive_submitted = chassisBus(chassis_config::modules::DRIVE_BUS).sendFrame(drive_frame);
    output.steering_submitted = chassisBus(chassis_config::modules::STEERING_BUS).sendFrame(steering_frame);

    if (!output.drive_submitted)
        ++drive_submit_failures_;
    if (!output.steering_submitted)
        ++steering_submit_failures_;

    return output;
}

#if CHASSIS_SPEED_TUNING

void Chassis::publishDebug(uint32_t now_ms, const Currents& currents) const
{
    const auto& tested =
        modules_[chassis_config::tuning::MODULE_INDEX];

    const auto& output = currents[chassis_config::tuning::MODULE_INDEX];
    const int16_t command_raw = CHASSIS_CONTROL_MODE == CHASSIS_MODE_DRIVE_SPEED
        ? output.drive : output.steer;
    motor_speed_debug::publish(
        tested, now_ms,
        debug_target_rpm_,
        command_raw
    );
}

#endif
