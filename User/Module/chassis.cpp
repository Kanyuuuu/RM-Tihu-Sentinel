#include "chassis.hpp"

#include "main.h"
#include "tim.h"

#include <algorithm>
#include <cmath>
#include <iterator>

#if CHASSIS_SPEED_TUNING
#include "User/Debug/motor_speed_debug.hpp"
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
    const ChassisCommand& command, bool command_fresh, uint32_t now_ms, const HeadingSample& heading)
{
#if CHASSIS_CONTROL_MODE == CHASSIS_MODE_NORMAL
    return runChassisControl(command, command_fresh, now_ms, heading);

#else
    constexpr auto i = chassis_config::tuning::MODULE_INDEX;
    static_assert(i < std::size(chassis_config::modules::MODULES));
    auto& wheel = modules_[i];
    const bool permitted = command_fresh && command.enabled &&
                           command.mode == ChassisMode::Independent;
    const float dt_s = controlDt();

#if CHASSIS_SPEED_TUNING
    const auto result = motor_speed_debug::update(
        wheel, permitted, command.debug_speed_stick, dt_s, now_ms);
    if (!result.active)
        resetControl();
#elif CHASSIS_CONTROL_MODE == CHASSIS_MODE_DRIVE_ANGLE
    const auto result = drive_angle_debug::update(
        wheel, permitted, command.debug_clock_deg, dt_s, now_ms);
#elif CHASSIS_CONTROL_MODE == CHASSIS_MODE_STEERING_ANGLE
    const auto result = steering_angle_debug::update(
        wheel, permitted, command.debug_clock_deg, dt_s, now_ms);
#else
#error "Unhandled chassis control mode"
#endif

    mode_ = result.active ? ChassisMode::Independent : ChassisMode::NoForce;
    Currents currents{};
    if constexpr (CHASSIS_CONTROL_MODE == CHASSIS_MODE_DRIVE_SPEED ||
                  CHASSIS_CONTROL_MODE == CHASSIS_MODE_DRIVE_ANGLE)
        currents[i].drive = result.current;
    else
        currents[i].steer = result.current;
    return currents;
#endif
}

#if CHASSIS_CONTROL_MODE == CHASSIS_MODE_NORMAL
Chassis::Currents Chassis::runChassisControl(
    const ChassisCommand& command, bool command_fresh, uint32_t now_ms, const HeadingSample& heading)
{
    const auto previous_mode = mode_;
    mode_ = resolveMode(command, command_fresh);

    // 故障后等到操作者发出普通驾驶或失能请求，才允许再次自转。
    if (command_fresh && command.mode != ChassisMode::Spin)
        spin_blocked_ = false;
    if (!command_fresh && previous_mode == ChassisMode::Spin)
        spin_blocked_ = true;
    if (mode_ == ChassisMode::Spin)
    {
        if (!heading.fresh(now_ms, chassis_config::spin::HEADING_TIMEOUT_MS))
            spin_blocked_ = true;
        if (spin_blocked_)
            mode_ = ChassisMode::NoForce;
    }
    if (mode_ == ChassisMode::NoForce)
    {
        resetControl();
        return {};
    }

    const float dt_s = controlDt();
    if (mode_ == ChassisMode::Spin)
    {
        if (previous_mode != ChassisMode::Spin)
            entry_yaw_rad_ = heading.yaw_rad;

        const float reference_in_body_rad = entry_yaw_rad_ - heading.yaw_rad;
        const float max_step = chassis_config::spin::ACCEL_RAD_S2 * dt_s;
        const float previous_wz = control_velocity_.wz;
        const float wz = previous_wz + std::clamp(
            command.spin_speed_rad_s - previous_wz, -max_step, max_step);
        control_velocity_ = referenceToBody(command.velocity, reference_in_body_rad, wz);
    }
    else
    {
        control_velocity_ = command.velocity;
    }

    const auto raw_targets = solveWheelTargets(control_velocity_);
    std::array<std::optional<SwerveWheelTarget>, 4> targets{};
    for (uint32_t i = 0; i < targets.size(); ++i)
    {
        targets[i] = modules_[i].prepareTarget(raw_targets[i], now_ms);
    }

    Currents currents{};
    for (uint32_t i = 0; i < currents.size(); ++i)
    {
        auto& wheel = modules_[i];
        currents[i].drive = wheel.updateDriveControl(targets[i], dt_s, now_ms);
        currents[i].steer = wheel.updateSteeringControl(targets[i], dt_s, now_ms).current;
    }
    return currents;
}
#endif

float Chassis::controlDt()
{
    constexpr uint32_t timeout_ticks =
        chassis_config::timing::CONTROL_INTERVAL_TIMEOUT_MS * TIM2_COUNTER_HZ / 1000U;

    const uint32_t now_tick = __HAL_TIM_GET_COUNTER(&htim2);
    const uint32_t elapsed_ticks = now_tick - last_control_tick_;
    last_control_tick_ = now_tick;

    if (!control_time_ready_)
    {
        control_time_ready_ = true;
        return 0.0f;
    }

    if (elapsed_ticks >= timeout_ticks)
        return 0.0f;

    return static_cast<float>(elapsed_ticks) / TIM2_COUNTER_HZ;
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

std::optional<ChassisVelocity> Chassis::measuredVelocity(uint32_t now_ms) const
{
    std::array<WheelMotion, 4> wheels{};
    for (std::size_t i = 0; i < wheels.size(); ++i)
    {
        const auto motion = modules_[i].measuredMotion(now_ms);
        if (!motion.has_value())
            return std::nullopt;
        wheels[i] = motion.value();
    }
    return estimateBodyVelocity(wheels);
}
