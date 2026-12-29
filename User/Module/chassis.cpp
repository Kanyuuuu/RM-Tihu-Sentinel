#include "chassis.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <numbers>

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
    next.drive_tx = output_guard_.drive();
    next.steering_tx = output_guard_.steering();
    next.tx_fault = output_guard_.fault();
    next.tx_fault_count = output_guard_.faultCount();

    next.all_motors_online = true;
    next.over_temperature = thermal_guard_.overTemperature();
    for (uint32_t i = 0; i < 4; ++i)
    {
        next.steering_online[i] = modules_[i].isSteeringOnline(now_ms);
        next.drive_online[i] = modules_[i].isDriveOnline(now_ms);
        next.steering_feedback_invalid[i] = modules_[i].steeringFeedbackInvalid();
        next.drive_feedback_invalid[i] = modules_[i].driveFeedbackInvalid();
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
    next.x_lock_engaged = x_lock_engaged_;
    next.heading_locked = heading_locked_;
    next.locked_yaw_rad = locked_yaw_rad_;
    next.heading_yaw_error_rad = heading_locked_ ? heading_yaw_error_rad_ : 0.0f;
    next.wheel_desat_scale = last_wheel_desat_scale_;
    next.spin_yaw_comp_time_s = spin_yaw_comp_time_s_;
    if (mode_ == ChassisMode::Spin)
    {
        next.spin_reference = active_spin_reference_;
        next.spin_ref_vx_mps = ref_velocity_.x;
        next.spin_ref_vy_mps = ref_velocity_.y;
        next.spin_ref_yaw_rad = activeSpinReferenceYaw();
    }

    status_ = next;
}

void Chassis::clearMotionStates()
{
    control_velocity_ = {};
    ref_velocity_ = {};
    spin_phase_rad_ = 0.0f;
    heading_locked_ = false;
    heading_yaw_error_rad_ = 0.0f;
    x_lock_engaged_ = false;
    low_speed_cycles_ = 0;
    last_wheel_desat_scale_ = 1.0f;
    last_power_result_ = {};
    follow_yaw_pid_.reset();
    heading_hold_pid_.reset();

    for (auto& module : modules_)
    {
        // 复位 PID 和目标，不发送 CAN。
        module.resetControl();
    }
}

void Chassis::resetControl()
{
    clearMotionStates();
    // 恢复运行时重新建立闭环时间基准。
    control_timer_.reset();
}

static ChassisMode resolveMode(const ChassisCycleInput& input)
{
    const auto& command = input.command;
    const bool allowed = input.command_fresh && command.enabled;
    if (!allowed)
    {
        return ChassisMode::NoForce;
    }

    switch (command.mode)
    {
    case ChassisMode::Independent:
        return (std::isfinite(command.velocity.vx) &&
                std::isfinite(command.velocity.vy) &&
                std::isfinite(command.velocity.wz))
            ? ChassisMode::Independent : ChassisMode::NoForce;
    case ChassisMode::Spin:
        return (std::isfinite(command.velocity.vx) &&
                std::isfinite(command.velocity.vy) &&
                std::isfinite(command.spin_speed_rad_s))
            ? ChassisMode::Spin : ChassisMode::NoForce;
    case ChassisMode::FollowGimbal:
        return (input.gimbal_yaw.fresh(input.now_ms, chassis_config::follow::YAW_TIMEOUT_MS) &&
                std::isfinite(command.velocity.vx) &&
                std::isfinite(command.velocity.vy) &&
                std::isfinite(command.follow_offset_rad))
            ? ChassisMode::FollowGimbal : ChassisMode::NoForce;
    case ChassisMode::XLock:
        return ChassisMode::XLock;
    default:
        return ChassisMode::NoForce;
    }
}

Chassis::WheelTargets Chassis::solveWheelTargets(
    const ChassisVelocity& velocity, float& desat_scale) const
{
    WheelTargets raw_targets{};

    for (uint32_t i = 0; i < raw_targets.size(); ++i)
    {
        raw_targets[i] = solveSwerveWheel(
            velocity,
            modules_[i].position()
        );
    }

    desat_scale = desaturateWheelTargets(raw_targets, chassis_config::control::MAX_WHEEL_SPEED_MPS);
    return raw_targets;
}

std::array<std::optional<SwerveWheelTarget>, 4> Chassis::prepareWheelTargets(
    bool x_lock_active, uint32_t now_ms)
{
    std::array<std::optional<SwerveWheelTarget>, 4> targets{};
    if (x_lock_active)
    {
        last_wheel_desat_scale_ = 1.0f;
        for (uint32_t i = 0; i < targets.size(); ++i)
        {
            const auto& pos = modules_[i].position();
            // 径向角度（正方形底盘即 ±45° / ±135°），四轮呈 X 型交叉抗旋转与平推。
            const float radial_angle_rad = std::atan2(pos.y_m, pos.x_m);
            targets[i] = modules_[i].prepareLockTarget(radial_angle_rad, now_ms);
        }
        return targets;
    }

    const auto raw_targets = solveWheelTargets(control_velocity_, last_wheel_desat_scale_);
    for (uint32_t i = 0; i < targets.size(); ++i)
    {
        targets[i] = modules_[i].prepareTarget(raw_targets[i], now_ms);
    }
    return targets;
}

float Chassis::activeSpinReferenceYaw() const
{
    return (active_spin_reference_ == SpinReference::WorldYaw)
        ? spin_world_yaw_rad_
        : entry_yaw_rad_;
}

void Chassis::handleModeTransition(
    ChassisMode previous_mode,
    const ChassisCycleInput& input)
{
    if (mode_ == previous_mode)
    {
        return;
    }

    if (mode_ != ChassisMode::XLock)
    {
        x_lock_engaged_ = false;
        low_speed_cycles_ = 0;
    }
    if (mode_ != ChassisMode::Independent)
    {
        heading_locked_ = false;
        heading_yaw_error_rad_ = 0.0f;
        heading_hold_pid_.reset();
    }
    if (mode_ != ChassisMode::FollowGimbal)
    {
        follow_yaw_pid_.reset();
    }
    if (mode_ != ChassisMode::Spin)
    {
        spin_phase_rad_ = 0.0f;
    }

    if (mode_ == ChassisMode::Spin)
    {
        const SpinReference requested_ref =
            (input.command.spin_reference == SpinReference::WorldYaw)
                ? SpinReference::WorldYaw
                : SpinReference::EntryYaw;
        active_spin_reference_ = requested_ref;
        if (requested_ref == SpinReference::WorldYaw)
        {
            // 将当前车体线速度旋到固定世界参考系，实现切入小陀螺零跳变。
            const float body_in_world_rad = wrapAngleRad(input.heading.yaw_rad - spin_world_yaw_rad_);
            const auto ref = referenceToBody(control_velocity_, body_in_world_rad, 0.0f);
            ref_velocity_ = {ref.vx, ref.vy};
        }
        else
        {
            entry_yaw_rad_ = input.heading.yaw_rad;
            // 进入瞬间车体系与进入参考系重合，承接当前速度实现无跳变切入。
            ref_velocity_ = {control_velocity_.vx, control_velocity_.vy};
        }
        spin_phase_rad_ = 0.0f;
    }
    else if (mode_ == ChassisMode::FollowGimbal)
    {
        follow_yaw_pid_.reset();
        // 将当前车体线速度反旋转回云台参考系，实现切入跟随模式零跳变。
        const auto ref = referenceToBody(control_velocity_, -input.gimbal_yaw.yaw_rel_rad, 0.0f);
        ref_velocity_ = {ref.vx, ref.vy};
    }
    else if (mode_ == ChassisMode::XLock)
    {
        x_lock_engaged_ = false;
    }
    else if (mode_ == ChassisMode::Independent)
    {
        heading_locked_ = false;
        heading_yaw_error_rad_ = 0.0f;
        heading_hold_pid_.reset();
    }
}

void Chassis::updateSpinVelocity(const ChassisCycleInput& input, float dt_s)
{
    using namespace chassis_config::spin;
    const auto& command = input.command;
    const auto& heading = input.heading;
    const SpinReference requested_ref =
        (command.spin_reference == SpinReference::WorldYaw)
            ? SpinReference::WorldYaw
            : SpinReference::EntryYaw;
    if (requested_ref != active_spin_reference_)
    {
        const float old_ref_yaw = activeSpinReferenceYaw();
        if (requested_ref == SpinReference::EntryYaw)
        {
            entry_yaw_rad_ = heading.yaw_rad;
        }
        active_spin_reference_ = requested_ref;
        const float new_ref_yaw = activeSpinReferenceYaw();
        const auto rotated = referenceToBody(
            {ref_velocity_.x, ref_velocity_.y, 0.0f},
            wrapAngleRad(old_ref_yaw - new_ref_yaw),
            0.0f);
        ref_velocity_ = {rotated.vx, rotated.vy};
    }

    const uint32_t heading_age_ms = input.now_ms - heading.sample_ms;
    const float heading_age_s =
        heading_age_ms < HEADING_TIMEOUT_MS
            ? static_cast<float>(heading_age_ms) * 0.001f
            : 0.0f;
    const float predicted_yaw_rad =
        heading.yaw_rad +
        heading.gyro_z_rad_s * (heading_age_s + spin_yaw_comp_time_s_);
    const float reference_in_body_rad = wrapAngleRad(activeSpinReferenceYaw() - predicted_yaw_rad);

    ref_velocity_ = ramp::step2D(
        ref_velocity_,
        {command.velocity.vx, command.velocity.vy},
        chassis_config::control::LINEAR_ACCEL_MPS2,
        dt_s
    );

    float target_wz = std::clamp(command.spin_speed_rad_s, -MAX_SPEED_RAD_S, MAX_SPEED_RAD_S);
    if (command.variable_spin)
    {
        const float base_abs = std::fabs(target_wz);
        if (base_abs >= MIN_VARIABLE_BASE_RAD_S)
        {
            constexpr float TWO_PI = 2.0f * std::numbers::pi_v<float>;
            spin_phase_rad_ = std::fmod(spin_phase_rad_ + TWO_PI * VARIABLE_FREQ_HZ * dt_s, TWO_PI);
            const float amp = std::min(base_abs * VARIABLE_AMP_RATIO, VARIABLE_MAX_AMP_RAD_S);
            const float modulated_abs = std::min(base_abs + amp * std::sin(spin_phase_rad_), MAX_SPEED_RAD_S);
            target_wz = (target_wz >= 0.0f) ? modulated_abs : -modulated_abs;
        }
        else
        {
            spin_phase_rad_ = 0.0f;
        }
    }
    else
    {
        spin_phase_rad_ = 0.0f;
    }

    const float wz = ramp::step(
        control_velocity_.wz,
        target_wz,
        ACCEL_RAD_S2,
        dt_s
    );
    control_velocity_ = referenceToBody(
        {ref_velocity_.x, ref_velocity_.y, 0.0f},
        reference_in_body_rad,
        wz
    );
}

void Chassis::updateFollowGimbalVelocity(const ChassisCycleInput& input, float dt_s)
{
    using namespace chassis_config::follow;
    const auto& command = input.command;
    const auto& heading = input.heading;
    const float gimbal_yaw_rel_rad = input.gimbal_yaw.yaw_rel_rad;

    ref_velocity_ = ramp::step2D(
        ref_velocity_,
        {command.velocity.vx, command.velocity.vy},
        chassis_config::control::LINEAR_ACCEL_MPS2,
        dt_s
    );

    float yaw_error_rad = wrapAngleRad(gimbal_yaw_rel_rad - command.follow_offset_rad);
    if (std::fabs(yaw_error_rad) <= DEADZONE_RAD)
    {
        yaw_error_rad = 0.0f;
    }

    const bool imu_fresh = heading.fresh(input.now_ms, chassis_config::spin::HEADING_TIMEOUT_MS);
    const float gyro_z = imu_fresh ? heading.gyro_z_rad_s : 0.0f;
    const float target_wz = follow_yaw_pid_.updateWithFeedbackRate(yaw_error_rad, gyro_z, dt_s);
    const float wz = ramp::step(
        control_velocity_.wz,
        target_wz,
        chassis_config::control::YAW_ACCEL_RAD_S2,
        dt_s
    );

    control_velocity_ = referenceToBody(
        {ref_velocity_.x, ref_velocity_.y, 0.0f},
        gimbal_yaw_rel_rad,
        wz
    );
}

void Chassis::updateIndependentVelocity(const ChassisCycleInput& input, float dt_s)
{
    const auto& command = input.command;
    const auto& heading = input.heading;
    const ramp::Vec2 linear = ramp::step2D(
        {control_velocity_.vx, control_velocity_.vy},
        {command.velocity.vx, command.velocity.vy},
        chassis_config::control::LINEAR_ACCEL_MPS2,
        dt_s
    );

    float target_wz = command.velocity.wz;
    const bool imu_fresh = heading.fresh(input.now_ms, chassis_config::spin::HEADING_TIMEOUT_MS);

    if (!command.heading_hold || !imu_fresh)
    {
        heading_locked_ = false;
        heading_yaw_error_rad_ = 0.0f;
        heading_hold_pid_.reset();
    }
    else
    {
        using namespace chassis_config::heading_hold;
        const bool yaw_commanded = std::fabs(command.velocity.wz) > WZ_CMD_DEADZONE_RAD_S;
        const bool linear_active =
            std::hypot(command.velocity.vx, command.velocity.vy) > LINEAR_ACTIVE_MPS ||
            std::hypot(linear.x, linear.y) > LINEAR_ACTIVE_MPS;
        const bool hold_active = heading_hold_stationary_ || linear_active;

        if (yaw_commanded || !hold_active)
        {
            heading_locked_ = false;
            heading_yaw_error_rad_ = 0.0f;
            heading_hold_pid_.reset();
        }
        else
        {
            if (!heading_locked_)
            {
                // 等底盘旋转斜坡和实测角速度沉降后再锁存航向，避免松杆回弹。
                if (std::fabs(control_velocity_.wz) <= WZ_CMD_DEADZONE_RAD_S &&
                    std::fabs(heading.gyro_z_rad_s) <= SETTLE_GYRO_RAD_S)
                {
                    locked_yaw_rad_ = heading.yaw_rad;
                    heading_locked_ = true;
                    heading_yaw_error_rad_ = 0.0f;
                    heading_hold_pid_.reset();
                }
            }

            if (heading_locked_)
            {
                const float raw_yaw_error_rad = wrapAngleRad(locked_yaw_rad_ - heading.yaw_rad);
                heading_yaw_error_rad_ = raw_yaw_error_rad;
                const float yaw_error_rad =
                    (std::fabs(raw_yaw_error_rad) <= DEADZONE_RAD) ? 0.0f : raw_yaw_error_rad;
                target_wz = heading_hold_pid_.updateWithFeedbackRate(
                    yaw_error_rad, heading.gyro_z_rad_s, dt_s);
            }
        }
    }

    const float wz = ramp::step(
        control_velocity_.wz,
        target_wz,
        chassis_config::control::YAW_ACCEL_RAD_S2,
        dt_s
    );
    control_velocity_ = {linear.x, linear.y, wz};
}

bool Chassis::updateXLockState(const ChassisCycleInput& input, float dt_s)
{
    if (!x_lock_engaged_)
    {
        const ramp::Vec2 linear = ramp::step2D(
            {control_velocity_.vx, control_velocity_.vy},
            {0.0f, 0.0f},
            chassis_config::control::LINEAR_ACCEL_MPS2,
            dt_s
        );
        const float wz = ramp::step(
            control_velocity_.wz,
            0.0f,
            chassis_config::control::YAW_ACCEL_RAD_S2,
            dt_s
        );
        control_velocity_ = {linear.x, linear.y, wz};

        // NoForce 滑行时指令为零，必须额外确认轮速正解。均值检查避免相反轮速互相抵消。
        using namespace chassis_config::x_lock;
        const auto slow = [](const ChassisVelocity& v) {
            return std::hypot(v.vx, v.vy) <= ENTER_LINEAR_MPS &&
                   std::fabs(v.wz) <= ENTER_YAW_RAD_S;
        };
        const auto& measured = input.wheel_estimate;
        const bool settled = slow(control_velocity_) && measured && slow(measured->velocity) &&
            measured->mean_wheel_speed_mps >= 0.0f &&
            measured->mean_wheel_speed_mps <= ENTER_LINEAR_MPS &&
            measured->kinematic_residual_mps >= 0.0f &&
            measured->kinematic_residual_mps <= ENTER_LINEAR_MPS;
        low_speed_cycles_ = settled ? low_speed_cycles_ + 1U : 0U;
        if (low_speed_cycles_ >= XLOCK_CONFIRM_CYCLES)
        {
            control_velocity_ = {};
            x_lock_engaged_ = true;
        }
    }
    else
    {
        control_velocity_ = {};
    }

    return x_lock_engaged_;
}

Chassis::Currents Chassis::runControlCycle(const ChassisCycleInput& input)
{
    const auto& command = input.command;
    const bool command_fresh = input.command_fresh;
    const uint32_t now_ms = input.now_ms;
    const uint32_t now_tick = input.now_tick;
    const auto& heading = input.heading;

    const auto previous_mode = mode_;
    mode_ = resolveMode(input);

    const bool motors_ready = thermal_guard_.updateWheels(modules_, now_ms);
    const bool permit_motion = motors_ready && !output_guard_.fault();

    // 故障后等到操作者发出普通驾驶或失能请求，才允许再次自转。
    if (command_fresh && command.mode != ChassisMode::Spin)
        spin_blocked_ = false;
    if ((!command_fresh || !permit_motion) &&
        (previous_mode == ChassisMode::Spin || mode_ == ChassisMode::Spin))
        spin_blocked_ = true;

    if (!permit_motion)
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

    handleModeTransition(previous_mode, input);

    const float dt_s = control_timer_.step(now_tick);
    if (dt_s <= 0.0f)
    {
        // 首拍或控制间隔超时：清零斜坡、模式内部状态与闭环状态，保留本拍建立的计时基准。
        clearMotionStates();
        return {};
    }

    bool x_lock_active = false;
    switch (mode_)
    {
    case ChassisMode::Spin:
        updateSpinVelocity(input, dt_s);
        break;
    case ChassisMode::FollowGimbal:
        updateFollowGimbalVelocity(input, dt_s);
        break;
    case ChassisMode::XLock:
        x_lock_active = updateXLockState(input, dt_s);
        break;
    default:
        updateIndependentVelocity(input, dt_s);
        break;
    }

    const auto targets = prepareWheelTargets(x_lock_active, now_ms);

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
        input.power, drive_samples, chassis_config::power::CONFIG);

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

ChassisOutputResult Chassis::sendOutput(const Currents& currents, uint32_t now_ms)
{
    // 沿用当前配置：四个驱动电机同组，四个转向电机同组。
    auto drive_frame = modules_[0].drive().newFrame();
    auto steering_frame = modules_[0].steering().newFrame();

    bool packed = true;

    for (uint32_t i = 0; i < currents.size(); ++i)
    {
        const auto& module = modules_[i];

        const bool drive_packed =
            module.drive().writeCurrentTo(drive_frame, currents[i].drive);

        const bool steering_packed =
            module.steering().writeCurrentTo(steering_frame, currents[i].steer);

        packed = packed && drive_packed && steering_packed;
    }

    const auto output = output_guard_.submit(
        drive_bus_, steering_bus_, drive_frame, steering_frame, now_ms, packed);
    if (output_guard_.fault() && mode_ != ChassisMode::NoForce)
    {
        if (mode_ == ChassisMode::Spin)
            spin_blocked_ = true;
        mode_ = ChassisMode::NoForce;
        resetControl();
    }

    if (!output.drive_submitted)
        ++drive_submit_failures_;
    if (!output.steering_submitted)
        ++steering_submit_failures_;

    return output;
}

std::optional<BodyVelocityEstimate> Chassis::measuredVelocityEstimate(uint32_t now_ms) const
{
    std::array<WheelMotion, 4> wheels{};
    for (std::size_t i = 0; i < wheels.size(); ++i)
    {
        const auto motion = modules_[i].measuredMotion(now_ms);
        if (!motion.has_value())
            return std::nullopt;
        wheels[i] = motion.value();
    }
    return estimateBodyVelocityWithResidual(wheels);
}

std::optional<ChassisVelocity> Chassis::measuredVelocity(uint32_t now_ms) const
{
    const auto estimate = measuredVelocityEstimate(now_ms);
    return estimate ? std::optional<ChassisVelocity>{estimate->velocity} : std::nullopt;
}

SteeringAnglesSnapshot Chassis::steeringAngles(uint32_t now_ms) const
{
    const float missing = std::numeric_limits<float>::quiet_NaN();
    SteeringAnglesSnapshot snap{};
    for (std::size_t i = 0; i < 4; ++i)
    {
        const bool online = modules_[i].isSteeringOnline(now_ms);
        const float measured = online ? modules_[i].steeringAngleRad() : missing;
        const auto target_opt = modules_[i].steeringTargetAngleRad();
        const float target = (target_opt && std::isfinite(*target_opt)) ? *target_opt : missing;
        snap.target_rad[i] = target;
        snap.measured_rad[i] = std::isfinite(measured) ? measured : missing;
        snap.error_rad[i] = (std::isfinite(target) && std::isfinite(snap.measured_rad[i]))
            ? wrapAngleRad(target - snap.measured_rad[i])
            : missing;
    }
    return snap;
}

bool Chassis::setHeadingHoldGains(float kp, float ki, float kd)
{
    if (!std::isfinite(kp) || !std::isfinite(ki) || !std::isfinite(kd) ||
        kp < 0.0f || ki < 0.0f || kd < 0.0f)
    {
        return false;
    }

    if (kp == heading_hold_pid_.kp &&
        ki == heading_hold_pid_.ki &&
        kd == heading_hold_pid_.kd)
    {
        return true;
    }

    heading_hold_pid_.kp = kp;
    heading_hold_pid_.ki = ki;
    heading_hold_pid_.kd = kd;
    heading_hold_pid_.reset();
    return true;
}

const PID& Chassis::headingHoldPid() const
{
    return heading_hold_pid_;
}

void Chassis::setHeadingHoldStationary(bool enabled)
{
    heading_hold_stationary_ = enabled;
}

bool Chassis::nudgeLockedHeading(float delta_rad)
{
    if (!heading_locked_ || !std::isfinite(delta_rad))
    {
        return false;
    }

    constexpr float PI = std::numbers::pi_v<float>;
    const float clamped_rad = std::clamp(delta_rad, -PI, PI);
    locked_yaw_rad_ = wrapAngleRad(locked_yaw_rad_ + clamped_rad);
    return true;
}

float Chassis::maxSteeringErrorRad(uint32_t now_ms) const
{
    float max_err = -1.0f;
    for (std::size_t i = 0; i < 4; ++i)
    {
        if (!modules_[i].isSteeringOnline(now_ms))
        {
            continue;
        }
        const float measured = modules_[i].steeringAngleRad();
        const auto target_opt = modules_[i].steeringTargetAngleRad();
        if (!target_opt || !std::isfinite(*target_opt) || !std::isfinite(measured))
        {
            continue;
        }
        const float err = std::fabs(wrapAngleRad(*target_opt - measured));
        if (err > max_err)
        {
            max_err = err;
        }
    }
    return (max_err >= 0.0f) ? max_err : std::numeric_limits<float>::quiet_NaN();
}

bool Chassis::setSpinYawCompTime(float comp_time_s)
{
    if (!std::isfinite(comp_time_s) || comp_time_s < 0.0f)
    {
        return false;
    }
    spin_yaw_comp_time_s_ = std::clamp(comp_time_s, 0.0f, chassis_config::spin::MAX_YAW_COMP_TIME_S);
    return true;
}

float Chassis::spinYawCompTime() const
{
    return spin_yaw_comp_time_s_;
}

bool Chassis::anchorSpinWorldYaw(float yaw_rad)
{
    if (!std::isfinite(yaw_rad))
    {
        return false;
    }
    const float new_yaw = wrapAngleRad(yaw_rad);
    if (mode_ == ChassisMode::Spin && active_spin_reference_ == SpinReference::WorldYaw)
    {
        const auto rotated = referenceToBody(
            {ref_velocity_.x, ref_velocity_.y, 0.0f},
            wrapAngleRad(spin_world_yaw_rad_ - new_yaw),
            0.0f);
        ref_velocity_ = {rotated.vx, rotated.vy};
    }
    spin_world_yaw_rad_ = new_yaw;
    return true;
}

float Chassis::spinWorldYaw() const
{
    return spin_world_yaw_rad_;
}
