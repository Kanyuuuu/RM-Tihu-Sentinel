#include "chassis.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>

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
            !ICanBus::isValidStdId(drive.feedbackId()) ||
            !ICanBus::isValidStdId(steering.feedbackId()))
            return false;
    }
    return true;
}

constexpr bool fitsRxMailboxCapacity()
{
    constexpr std::size_t wheel_count = std::size(MODULES);
    const std::size_t needed =
        DRIVE_BUS == STEERING_BUS ? wheel_count * 2 : wheel_count;
    return needed <= ICanBus::MAX_RX_ROUTES;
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

static_assert(supportedMotorAddresses(), "Motor ID or CAN standard ID is invalid");
static_assert(fitsRxMailboxCapacity(), "Too many motors assigned to a single CAN bus");
static_assert(uniqueFeedbackAddresses(), "Duplicate motor feedback ID on the same CAN bus");
static_assert(oneCommandGroupPerAxis(), "Each axis must fit in a single CAN command frame");
}

Chassis::Chassis(ICanBus& steering_bus,
                 ICanBus& drive_bus,
                 const std::array<SwerveModuleConfig, 4>& module_configs)
    : steering_bus_(steering_bus),
      drive_bus_(drive_bus),
      modules_{
          SwerveModule{module_configs[0]},
          SwerveModule{module_configs[1]},
          SwerveModule{module_configs[2]},
          SwerveModule{module_configs[3]}
      }
{
}

bool Chassis::init()
{
    for (auto& module : modules_)
    {
        if (!module.bindFeedbackMailboxes(steering_bus_, drive_bus_))
        {
            // 电机配置与 mailbox 配置不匹配。
            return false;
        }
    }
    return true;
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

    next.all_motors_online = true;
    next.over_temperature = over_temp_latched_;
    for (uint32_t i = 0; i < 4; ++i)
    {
        next.steering_online[i] = modules_[i].isSteeringOnline(now_ms);
        next.drive_online[i] = modules_[i].isDriveOnline(now_ms);
        next.steering_temp_c[i] = modules_[i].steering().feedback().temperature;
        next.drive_temp_c[i] = modules_[i].drive().feedback().temperature;
        if (!next.steering_online[i] || !next.drive_online[i])
        {
            next.all_motors_online = false;
        }
    }

    next.available_power_w = last_power_result_.available_power_w;
    next.predicted_raw_power_w = last_power_result_.predicted_raw_power_w;
    next.predicted_power_w = last_power_result_.predicted_limited_power_w;
    next.drive_power_scale = last_power_result_.drive_scale;
    next.power_limited = last_power_result_.limited;

    status_ = next;
}

void Chassis::resetControl()
{
    control_velocity_ = {};
    spin_ref_velocity_ = {};
    last_power_result_ = {};
    // 恢复运行时重新建立闭环时间基准。
    control_timer_.reset();

    for (auto& module : modules_)
    {
        // 复位 PID 和目标，不发送 CAN。
        module.resetControl();
    }
}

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

    desaturateWheelTargets(raw_targets, chassis_config::control::MAX_WHEEL_SPEED_MPS);
    return raw_targets;
}

Chassis::Currents Chassis::runControlCycle(
    const ChassisCommand& command, bool command_fresh,
    uint32_t now_ms, uint32_t now_tick,
    const HeadingSample& heading,
    const power_limiter::PowerInput& power_input)
{
    const auto previous_mode = mode_;
    mode_ = resolveMode(command, command_fresh);

    bool all_motors_online = true;
    bool any_over_temp = false;
    bool all_below_recover_temp = true;
    for (const auto& module : modules_)
    {
        if (!module.isOnline(now_ms))
        {
            all_motors_online = false;
        }
        const uint8_t max_temp = std::max(
            module.steering().feedback().temperature,
            module.drive().feedback().temperature
        );
        if (max_temp >= chassis_config::safety::MOTOR_OVER_TEMP_C)
        {
            any_over_temp = true;
        }
        if (max_temp > chassis_config::safety::MOTOR_TEMP_RECOVER_C)
        {
            all_below_recover_temp = false;
        }
    }

    if (any_over_temp)
    {
        over_temp_latched_ = true;
    }
    else if (all_motors_online && all_below_recover_temp)
    {
        over_temp_latched_ = false;
    }

    // 故障后等到操作者发出普通驾驶或失能请求，才允许再次自转。
    if (command_fresh && command.mode != ChassisMode::Spin)
        spin_blocked_ = false;
    if ((!command_fresh || !all_motors_online || over_temp_latched_) &&
        (previous_mode == ChassisMode::Spin || mode_ == ChassisMode::Spin))
        spin_blocked_ = true;

    if (!all_motors_online || over_temp_latched_)
    {
        mode_ = ChassisMode::NoForce;
    }
    else if (mode_ == ChassisMode::Spin)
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

    if (mode_ == ChassisMode::Spin && previous_mode != ChassisMode::Spin)
    {
        entry_yaw_rad_ = heading.yaw_rad;
        // 进入瞬间车体系与进入参考系重合，承接当前速度实现无跳变切入。
        spin_ref_velocity_ = {control_velocity_.vx, control_velocity_.vy};
    }

    const float dt_s = control_timer_.step(now_tick);
    if (dt_s <= 0.0f)
    {
        // 首拍或控制间隔超时：清零斜坡与闭环状态，保留本拍建立的计时基准。
        control_velocity_ = {};
        spin_ref_velocity_ = {};
        last_power_result_ = {};
        for (auto& module : modules_)
        {
            module.resetControl();
        }
        return {};
    }

    if (mode_ == ChassisMode::Spin)
    {
        const uint32_t heading_age_ms = now_ms - heading.sample_ms;
        const float heading_age_s =
            heading_age_ms < chassis_config::spin::HEADING_TIMEOUT_MS
                ? static_cast<float>(heading_age_ms) * 0.001f
                : 0.0f;
        const float predicted_yaw_rad =
            heading.yaw_rad +
            heading.gyro_z_rad_s * (heading_age_s + chassis_config::spin::YAW_COMP_TIME_S);
        const float reference_in_body_rad = wrapAngleRad(entry_yaw_rad_ - predicted_yaw_rad);

        spin_ref_velocity_ = ramp::step2D(
            spin_ref_velocity_,
            {command.velocity.vx, command.velocity.vy},
            chassis_config::control::LINEAR_ACCEL_MPS2,
            dt_s
        );
        const float wz = ramp::step(
            control_velocity_.wz,
            command.spin_speed_rad_s,
            chassis_config::spin::ACCEL_RAD_S2,
            dt_s
        );
        control_velocity_ = referenceToBody(
            {spin_ref_velocity_.x, spin_ref_velocity_.y, 0.0f},
            reference_in_body_rad,
            wz
        );
    }
    else
    {
        const ramp::Vec2 linear = ramp::step2D(
            {control_velocity_.vx, control_velocity_.vy},
            {command.velocity.vx, command.velocity.vy},
            chassis_config::control::LINEAR_ACCEL_MPS2,
            dt_s
        );
        const float wz = ramp::step(
            control_velocity_.wz,
            command.velocity.wz,
            chassis_config::control::YAW_ACCEL_RAD_S2,
            dt_s
        );
        control_velocity_ = {linear.x, linear.y, wz};
    }

    const auto raw_targets = solveWheelTargets(control_velocity_);
    std::array<std::optional<SwerveWheelTarget>, 4> targets{};
    for (uint32_t i = 0; i < targets.size(); ++i)
    {
        targets[i] = modules_[i].prepareTarget(raw_targets[i], now_ms);
    }

    Currents currents{};
    std::array<power_limiter::DriveMotorSample, 4> drive_samples{};
    for (uint32_t i = 0; i < currents.size(); ++i)
    {
        auto& wheel = modules_[i];
        currents[i].drive = wheel.updateDriveControl(targets[i], dt_s, now_ms);
        // 情况 A：转向轮独立供电不限功，舵向电流原样直通。
        currents[i].steer = wheel.updateSteeringControl(targets[i], dt_s, now_ms).current;
        drive_samples[i] = {
            .desired_current_raw = currents[i].drive,
            .speed_rpm = wheel.drive().feedback().speed_rpm
        };
    }

    last_power_result_ = power_limiter::limitDrivePower(
        power_input, drive_samples, chassis_config::power::CONFIG);

    for (uint32_t i = 0; i < currents.size(); ++i)
    {
        currents[i].drive = last_power_result_.drive_currents[i];
        if (last_power_result_.limited)
        {
            modules_[i].clampDriveIntegral(currents[i].drive);
        }
    }

    return currents;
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
    output.drive_submitted = drive_bus_.sendFrame(drive_frame);
    output.steering_submitted = steering_bus_.sendFrame(steering_frame);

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
