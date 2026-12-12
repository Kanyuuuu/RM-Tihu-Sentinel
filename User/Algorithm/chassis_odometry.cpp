#include "User/Algorithm/chassis_odometry.hpp"

#include <algorithm>
#include <cmath>

namespace
{
float sanitizeNonNegative(float value, float fallback)
{
    return (std::isfinite(value) && value >= 0.0f) ? value : fallback;
}
}  // namespace

ChassisOdometry::ChassisOdometry(const OdometryConfig& config)
    : config_(config)
{
}

void ChassisOdometry::resetPose(const OdometryPose& pose)
{
    state_.pose.x_m = std::isfinite(pose.x_m) ? pose.x_m : 0.0f;
    state_.pose.y_m = std::isfinite(pose.y_m) ? pose.y_m : 0.0f;
    state_.pose.yaw_rad = std::isfinite(pose.yaw_rad) ? wrapAngleRad(pose.yaw_rad) : 0.0f;
    state_.total_distance_m = 0.0f;
    state_.slip_detected = false;
    slip_confirm_timer_s_ = 0.0f;
    slip_recover_timer_s_ = 0.0f;
}

const OdometryState& ChassisOdometry::update(
    const std::optional<BodyVelocityEstimate>& wheel_estimate,
    const HeadingSample& heading,
    uint32_t now_ms,
    float dt_s)
{
    const bool imu_valid = heading.fresh(now_ms, config_.heading_timeout_ms);
    const bool wheel_valid = wheel_estimate.has_value() &&
        std::isfinite(wheel_estimate->velocity.vx) &&
        std::isfinite(wheel_estimate->velocity.vy) &&
        std::isfinite(wheel_estimate->velocity.wz) &&
        std::isfinite(wheel_estimate->kinematic_residual_mps) &&
        std::isfinite(wheel_estimate->mean_wheel_speed_mps) &&
        wheel_estimate->kinematic_residual_mps >= 0.0f &&
        wheel_estimate->mean_wheel_speed_mps >= 0.0f;

    state_.updated_at_ms = now_ms;
    state_.wheel_valid = wheel_valid;
    state_.imu_valid = imu_valid;
    state_.wheel_wz_rad_s = wheel_valid ? wheel_estimate->velocity.wz : 0.0f;
    state_.imu_gyro_z_rad_s = imu_valid ? heading.gyro_z_rad_s : 0.0f;
    state_.kinematic_residual_mps = wheel_valid ? wheel_estimate->kinematic_residual_mps : 0.0f;
    state_.wz_residual_rad_s = (wheel_valid && imu_valid)
        ? std::fabs(wheel_estimate->velocity.wz - heading.gyro_z_rad_s)
        : 0.0f;

    if (wheel_valid)
    {
        state_.velocity.vx = wheel_estimate->velocity.vx;
        state_.velocity.vy = wheel_estimate->velocity.vy;
        state_.velocity.wz = imu_valid ? heading.gyro_z_rad_s : wheel_estimate->velocity.wz;
    }
    else
    {
        state_.velocity.vx = 0.0f;
        state_.velocity.vy = 0.0f;
        state_.velocity.wz = imu_valid ? heading.gyro_z_rad_s : 0.0f;
    }

    // 首拍或计时超时：不积分位姿，仅建立/更新 IMU 增量锚点，防止下次积分跳变。
    if (!std::isfinite(dt_s) || dt_s <= 0.0f)
    {
        if (imu_valid)
        {
            last_imu_yaw_rad_ = heading.yaw_rad;
            has_imu_anchor_ = true;
        }
        else
        {
            has_imu_anchor_ = false;
        }
        slip_confirm_timer_s_ = 0.0f;
        slip_recover_timer_s_ = 0.0f;
        return state_;
    }

    // 1. 航向增量：IMU 有效时用帧间增量累加；刚从无效变有效的首拍仅立锚点不跳变；
    //    IMU 失效时无缝退化为四轮正解角速度积分。
    float dtheta_rad = 0.0f;
    if (imu_valid)
    {
        if (has_imu_anchor_)
        {
            dtheta_rad = wrapAngleRad(heading.yaw_rad - last_imu_yaw_rad_);
        }
        else if (wheel_valid)
        {
            dtheta_rad = wheel_estimate->velocity.wz * dt_s;
        }
        last_imu_yaw_rad_ = heading.yaw_rad;
        has_imu_anchor_ = true;
    }
    else
    {
        has_imu_anchor_ = false;
        if (wheel_valid)
        {
            dtheta_rad = wheel_estimate->velocity.wz * dt_s;
        }
    }

    // 2. 二阶中点法（RK2）积分：以中点航向把本拍车体位移旋到世界系，抑制小陀螺平移弧线漂移。
    const float mid_yaw_rad = state_.pose.yaw_rad + 0.5f * dtheta_rad;
    if (wheel_valid)
    {
        const float dx_body = wheel_estimate->velocity.vx * dt_s;
        const float dy_body = wheel_estimate->velocity.vy * dt_s;
        const float c = std::cos(mid_yaw_rad);
        const float s = std::sin(mid_yaw_rad);
        state_.pose.x_m += c * dx_body - s * dy_body;
        state_.pose.y_m += s * dx_body + c * dy_body;
        state_.total_distance_m += std::hypot(dx_body, dy_body);
    }
    state_.pose.yaw_rad = wrapAngleRad(state_.pose.yaw_rad + dtheta_rad);

    // 3. 双残差打滑检测（滞回 + 时间防抖）。
    updateSlipState(
        wheel_valid,
        imu_valid,
        state_.wz_residual_rad_s,
        std::fabs(state_.imu_gyro_z_rad_s),
        state_.kinematic_residual_mps,
        wheel_valid ? wheel_estimate->mean_wheel_speed_mps : 0.0f,
        dt_s);

    return state_;
}

void ChassisOdometry::updateSlipState(
    bool wheel_valid,
    bool imu_valid,
    float wz_residual_rad_s,
    float imu_abs_gyro_z,
    float kinematic_residual_mps,
    float mean_wheel_speed_mps,
    float dt_s)
{
    if (!wheel_valid)
    {
        state_.slip_detected = false;
        slip_confirm_timer_s_ = 0.0f;
        slip_recover_timer_s_ = 0.0f;
        return;
    }

    const float wz_base = sanitizeNonNegative(config_.slip_wz_base_threshold_rad_s, 0.6f);
    const float wz_rel = sanitizeNonNegative(config_.slip_wz_rel_ratio, 0.25f);
    const float kin_base = sanitizeNonNegative(config_.slip_kinematic_base_mps, 0.25f);
    const float kin_rel = sanitizeNonNegative(config_.slip_kinematic_rel_ratio, 0.15f);
    const float recover_ratio = std::clamp(
        sanitizeNonNegative(config_.slip_recover_ratio, 0.6f), 0.1f, 0.95f);
    const float confirm_time_s = sanitizeNonNegative(config_.slip_confirm_time_s, 0.02f);
    const float recover_time_s = sanitizeNonNegative(config_.slip_recover_time_s, 0.05f);

    const float kin_thresh = kin_base + kin_rel * mean_wheel_speed_mps;
    const bool kin_over = kinematic_residual_mps > kin_thresh;
    const bool kin_clear = kinematic_residual_mps <= kin_thresh * recover_ratio;

    bool wz_over = false;
    bool wz_clear = true;
    if (imu_valid)
    {
        const float wz_thresh = wz_base + wz_rel * imu_abs_gyro_z;
        wz_over = wz_residual_rad_s > wz_thresh;
        wz_clear = wz_residual_rad_s <= wz_thresh * recover_ratio;
    }

    if (!state_.slip_detected)
    {
        slip_recover_timer_s_ = 0.0f;
        if (wz_over || kin_over)
        {
            slip_confirm_timer_s_ += dt_s;
            if (slip_confirm_timer_s_ >= confirm_time_s)
            {
                state_.slip_detected = true;
                slip_confirm_timer_s_ = 0.0f;
            }
        }
        else
        {
            slip_confirm_timer_s_ = 0.0f;
        }
    }
    else
    {
        slip_confirm_timer_s_ = 0.0f;
        if (wz_clear && kin_clear)
        {
            slip_recover_timer_s_ += dt_s;
            if (slip_recover_timer_s_ >= recover_time_s)
            {
                state_.slip_detected = false;
                slip_recover_timer_s_ = 0.0f;
            }
        }
        else
        {
            slip_recover_timer_s_ = 0.0f;
        }
    }
}
