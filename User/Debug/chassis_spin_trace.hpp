#pragma once
#include "User/App/board.hpp"
#include "User/Module/chassis.hpp"
#include <cmath>
#include <iterator>
#include <limits>
#include <numbers>

inline void publishChassisSpin(const ChassisStatus& status,
                               const HeadingSample& imu,
                               const std::optional<ChassisVelocity>& wheel,
                               float max_steer_err_rad,
                               uint32_t now_ms)
{
    constexpr float RAD_TO_DEG = 180.0f / std::numbers::pi_v<float>;
    constexpr float MIN_TRACK_SPEED_MPS = 0.10f;
    const float missing = std::numeric_limits<float>::quiet_NaN();
    const bool imu_ok = imu.fresh(now_ms, chassis_config::spin::HEADING_TIMEOUT_MS);

    float ref_cmd_vx = missing;
    float ref_cmd_vy = missing;
    float ref_meas_vx = missing;
    float ref_meas_vy = missing;
    float track_err_deg = missing;

    if (status.mode == ChassisMode::Spin)
    {
        ref_cmd_vx = status.spin_ref_vx_mps;
        ref_cmd_vy = status.spin_ref_vy_mps;
        if (imu_ok && wheel.has_value())
        {
            // 反旋转使用真实瞬时物理航向（不加 spin_yaw_comp_time_s），保证 CH4 反映实际地面轨迹偏斜。
            const uint32_t heading_age_ms = now_ms - imu.sample_ms;
            const float heading_age_s =
                heading_age_ms < chassis_config::spin::HEADING_TIMEOUT_MS
                    ? static_cast<float>(heading_age_ms) * 0.001f
                    : 0.0f;
            const float actual_yaw_rad = imu.yaw_rad + imu.gyro_z_rad_s * heading_age_s;
            const auto ref_meas = referenceToBody(
                *wheel,
                wrapAngleRad(actual_yaw_rad - status.spin_ref_yaw_rad),
                0.0f);
            ref_meas_vx = ref_meas.vx;
            ref_meas_vy = ref_meas.vy;

            if (std::hypot(ref_cmd_vx, ref_cmd_vy) >= MIN_TRACK_SPEED_MPS &&
                std::hypot(ref_meas_vx, ref_meas_vy) >= MIN_TRACK_SPEED_MPS)
            {
                const float cmd_angle = std::atan2(ref_cmd_vy, ref_cmd_vx);
                const float meas_angle = std::atan2(ref_meas_vy, ref_meas_vx);
                track_err_deg = wrapAngleRad(meas_angle - cmd_angle) * RAD_TO_DEG;
            }
            else
            {
                track_err_deg = 0.0f;
            }
        }
    }
    else
    {
        ref_cmd_vx = status.control_velocity.vx;
        ref_cmd_vy = status.control_velocity.vy;
        if (wheel.has_value())
        {
            ref_meas_vx = wheel->vx;
            ref_meas_vy = wheel->vy;
            track_err_deg = 0.0f;
        }
    }

    const float channels[] = {
        ref_cmd_vx,                                                                    // CH0 参考系目标前向速度，m/s
        ref_cmd_vy,                                                                    // CH1 参考系目标左向速度，m/s
        ref_meas_vx,                                                                   // CH2 参考系实测前向速度，m/s
        ref_meas_vy,                                                                   // CH3 参考系实测左向速度，m/s
        track_err_deg,                                                                 // CH4 平移方向角误差（meas - cmd），deg
        status.control_velocity.wz,                                                    // CH5 底盘角速度给定（经斜坡），rad/s
        imu_ok ? imu.gyro_z_rad_s : missing,                                           // CH6 IMU 实测角速度，rad/s
        wheel ? wheel->wz : missing,                                                   // CH7 四轮正解角速度，rad/s
        imu_ok ? (imu.yaw_rad * RAD_TO_DEG) : missing,                                 // CH8 IMU 当前航向角，deg
        std::isfinite(max_steer_err_rad) ? (max_steer_err_rad * RAD_TO_DEG) : missing, // CH9 四轮最大舵角误差，deg
        status.spin_yaw_comp_time_s * 1000.0f,                                         // CH10 当前生效 spin.comp，ms
        status.wheel_desat_scale                                                       // CH11 轮速饱和缩放系数 [0, 1]
    };
    static_assert(std::size(channels) == Vofa::CHANNEL_COUNT);
    board::vofa().setChannels(0, channels);
}
