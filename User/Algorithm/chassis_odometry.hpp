#pragma once

#include <cstdint>
#include <optional>

#include "User/Algorithm/swerve_kinematics.hpp"
#include "User/Module/heading_sample.hpp"

// 2D 世界/里程计坐标系位姿（遵循 ROS REP-103 右手系：前 +x、左 +y、逆时针 +yaw）。
struct OdometryPose
{
    float x_m = 0.0f;
    float y_m = 0.0f;
    float yaw_rad = 0.0f;  // 归一化至 [-π, π)
};

struct OdometryConfig
{
    uint32_t heading_timeout_ms = 30;            // IMU 航向样本超时阈值，ms
    // 判据 1：轮式角速度 vs IMU 陀螺仪残差（随 |gyro_z| 比例放宽，防高速陀螺误报）
    float slip_wz_base_threshold_rad_s = 0.6f;   // 静态角速度残差阈值，rad/s
    float slip_wz_rel_ratio = 0.25f;             // 随 |gyro_z| 放宽比例
    // 判据 2：四轮运动学最小二乘一致性残差（随平均轮速比例放宽，抓单轮打滑/悬空/卡死）
    float slip_kinematic_base_mps = 0.25f;       // 静态运动学残差阈值，m/s
    float slip_kinematic_rel_ratio = 0.15f;      // 随平均轮速放宽比例
    // 滞回与防抖计时（抑制过缝/颠簸瞬时毛刺）
    float slip_recover_ratio = 0.6f;             // 恢复滞回比例，(0, 1)
    float slip_confirm_time_s = 0.02f;           // 连续超阈值 20 ms 确认打滑
    float slip_recover_time_s = 0.05f;           // 连续低于恢复阈值 50 ms 解除打滑
};

struct OdometryState
{
    OdometryPose pose{};                  // 世界系累计位姿 (x, y, yaw)
    ChassisVelocity velocity{};           // 车体系实测速度（vx/vy 来自四轮，wz 优先 IMU）
    float wheel_wz_rad_s = 0.0f;          // 四轮运动学正解角速度，rad/s
    float imu_gyro_z_rad_s = 0.0f;        // IMU 实测角速度（无效时为 0），rad/s
    float total_distance_m = 0.0f;        // 累计行驶路程，m
    float wz_residual_rad_s = 0.0f;       // |wheel_wz - imu_gyro_z|，rad/s
    float kinematic_residual_mps = 0.0f;  // 四轮运动学一致性 RMS 残差，m/s
    uint32_t updated_at_ms = 0;           // 本次更新时间戳，ms
    bool wheel_valid = false;             // 四轮反馈有效
    bool imu_valid = false;               // IMU 航向有效
    bool slip_detected = false;           // 经防抖滞回确认的打滑/异常标志
};

class ChassisOdometry
{
public:
    explicit ChassisOdometry(const OdometryConfig& config = {});

    // 外部重定位 / 清零接口（保留 IMU 增量锚点连续性，避免下一拍被 IMU 零点覆盖回滚）。
    void resetPose(const OdometryPose& pose = {});

    // 周期推进里程计与打滑检测；dt_s <= 0 时仅更新锚点与瞬时状态，不累加位姿。
    const OdometryState& update(
        const std::optional<BodyVelocityEstimate>& wheel_estimate,
        const HeadingSample& heading,
        uint32_t now_ms,
        float dt_s);

    const OdometryState& state() const { return state_; }

private:
    void updateSlipState(
        bool wheel_valid,
        bool imu_valid,
        float wz_residual_rad_s,
        float imu_abs_gyro_z,
        float kinematic_residual_mps,
        float mean_wheel_speed_mps,
        float dt_s);

    OdometryConfig config_{};
    OdometryState state_{};

    // IMU 帧间增量锚点：兼容开机标定完成、IMU 短暂离线恢复与外部重定位。
    bool has_imu_anchor_ = false;
    float last_imu_yaw_rad_ = 0.0f;

    float slip_confirm_timer_s_ = 0.0f;
    float slip_recover_timer_s_ = 0.0f;
};
