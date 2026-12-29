#pragma once
#include <array>
#include <optional>

struct ChassisVelocity
{
    float vx = 0.0f;  // 向前，m/s
    float vy = 0.0f;  // 向左，m/s
    float wz = 0.0f;  // 逆时针，rad/s
};

struct WheelPosition
{
    float x_m = 0.0f;
    float y_m = 0.0f;
};

struct SwerveWheelTarget
{
    float speed_mps = 0.0f;
    float angle_rad = 0.0f;
};

SwerveWheelTarget solveSwerveWheel(
    const ChassisVelocity& velocity,
    const WheelPosition& position
);

// 四轮轮速饱和等比缩放：若任意轮速超过 max_wheel_speed_mps，
// 则四轮按同一比例缩小以保持刚体瞬时运动几何关系不变，并返回实际缩放系数 (0, 1]。
float desaturateWheelTargets(
    std::array<SwerveWheelTarget, 4>& targets,
    float max_wheel_speed_mps
);

// 将角度归一化到 [-π, π)，单位 rad。
float wrapAngleRad(float angle_rad);

// 舵轮目标优化：零速保持方向，转向超过 90°（带滞回）时反转驱动速度。
//
// target：本周期逆解目标。
// current_angle_rad：经过零位和方向修正后的实际舵向。
// previous_target_angle_rad：上一周期优化后的目标舵向。
// stop_speed_mps：停车死区，单位 m/s，要求 >= 0。
// flip_hysteresis_rad：90° 翻转滞回带，单位 rad，范围 [0, π/4]；默认 0。
//
// 所有角度均以车头方向为零、逆时针为正，单位 rad。
// 输入应为有限数值；反馈有效性由调用者检查。
SwerveWheelTarget optimizeSwerveTarget(
    SwerveWheelTarget target,
    float current_angle_rad,
    float previous_target_angle_rad,
    float stop_speed_mps,
    float flip_hysteresis_rad = 0.0f
);

// 将参考系中的平移给定旋转到车体系。wz 单独由模式给定，单位 rad/s。
ChassisVelocity referenceToBody(ChassisVelocity input, float reference_in_body_rad, float wz);

struct WheelMotion
{
    WheelPosition position;
    float speed_mps;
    float angle_rad;
};

struct BodyVelocityEstimate
{
    ChassisVelocity velocity{};
    // 四轮实测滚动矢量与最小二乘刚体速度反代值之间的 RMS 残差（m/s）。
    // 无打滑且标定准确时接近 0；单轮打滑/悬空/卡死或舵角零位偏移时会显著增大。
    float kinematic_residual_mps = 0.0f;
    // 四轮实测线速度幅值均值（m/s），用于按运动速度比例放宽一致性阈值。
    float mean_wheel_speed_mps = 0.0f;
};

// 用四轮实测滚动速度和舵角反算车体速度，并给出运动学一致性残差。
std::optional<BodyVelocityEstimate> estimateBodyVelocityWithResidual(
    const std::array<WheelMotion, 4>& wheels
);

// 用四轮的实测滚动速度和舵角反算车体速度。轮位重合或数据无效时返回空值。
std::optional<ChassisVelocity> estimateBodyVelocity(const std::array<WheelMotion, 4>& wheels);
