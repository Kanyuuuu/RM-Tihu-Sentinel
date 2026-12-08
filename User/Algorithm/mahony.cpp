#include "mahony.hpp"

#include <algorithm>
#include <cmath>

Mahony::Mahony(float kp)
    : kp_(kp)
{
}

bool Mahony::initFromAccel(float ax, float ay, float az)
{
    if (!std::isfinite(ax) ||
        !std::isfinite(ay) ||
        !std::isfinite(az)) {
        return false;
    }

    const float norm_sq = ax * ax + ay * ay + az * az;

    // 太接近零时，无法从加速度判断重力方向。
    if (!std::isfinite(norm_sq) || norm_sq < 1.0e-6f) {
        return false;
    }

    const float yz_norm = std::sqrt(ay * ay + az * az);

    // 接近 Pitch ±90° 时，Roll 和 Yaw 的初始分解存在歧义。
    // 第一版要求避开这一姿态进行初始化。
    if (yz_norm < 1.0e-6f) {
        return false;
    }

    // 与之前验证过的静态倾角公式保持一致。
    const float roll = std::atan2(ay, az);
    const float pitch = std::atan2(-ax, yz_norm);

    const float half_roll = roll * 0.5f;
    const float half_pitch = pitch * 0.5f;

    const float cr = std::cos(half_roll);
    const float sr = std::sin(half_roll);
    const float cp = std::cos(half_pitch);
    const float sp = std::sin(half_pitch);

    // 初始 yaw = 0，采用 Z-Y-X 欧拉角顺序。
    q_.w = cr * cp;
    q_.x = sr * cp;
    q_.y = cr * sp;
    q_.z = -sr * sp;

    initialized_ = true;
    return true;
}

bool Mahony::update(float ax, float ay, float az,
                    float gx, float gy, float gz,
                    float dt)
{
    if (!initialized_ ||
        !std::isfinite(kp_) || kp_ < 0.0f ||
        !std::isfinite(ax) || !std::isfinite(ay) ||
        !std::isfinite(az) ||
        !std::isfinite(gx) || !std::isfinite(gy) ||
        !std::isfinite(gz) ||
        !std::isfinite(dt) || dt <= 0.0f) {
        return false;
    }

    const float accel_norm_sq = ax * ax + ay * ay + az * az;

    if (!std::isfinite(accel_norm_sq)) {
        return false;
    }

    const float qw = q_.w;
    const float qx = q_.x;
    const float qy = q_.y;
    const float qz = q_.z;

    constexpr float GRAVITY_MPS2 = 9.80665f;
    // 动态加速度门控：相对 1g 偏差 <= 3% 全权重融合，3%~15% 线性衰减，>= 15% 纯陀螺仪积分。
    constexpr float FULL_TRUST_ERR = 0.03f;
    constexpr float ZERO_TRUST_ERR = 0.15f;

    if (accel_norm_sq > 1.0e-6f)
    {
        const float accel_norm = std::sqrt(accel_norm_sq);
        const float rel_err = std::fabs(accel_norm - GRAVITY_MPS2) / GRAVITY_MPS2;

        float accel_weight = 0.0f;
        if (rel_err <= FULL_TRUST_ERR)
        {
            accel_weight = 1.0f;
        }
        else if (rel_err < ZERO_TRUST_ERR)
        {
            accel_weight = (ZERO_TRUST_ERR - rel_err) / (ZERO_TRUST_ERR - FULL_TRUST_ERR);
        }

        if (accel_weight > 0.0f)
        {
            // 将加速度归一化，只使用方向。
            const float inv_accel_norm = 1.0f / accel_norm;

            const float measured_x = ax * inv_accel_norm;
            const float measured_y = ay * inv_accel_norm;
            const float measured_z = az * inv_accel_norm;

            // 用当前姿态估计世界坐标系 +Z 方向在传感器坐标系中的方向。
            const float estimated_x =
                2.0f * (qx * qz - qw * qy);

            const float estimated_y =
                2.0f * (qy * qz + qw * qx);

            const float estimated_z =
                1.0f - 2.0f * (qx * qx + qy * qy);

            // 方向误差 = 测量方向 × 估计方向。
            const float error_x =
                measured_y * estimated_z -
                measured_z * estimated_y;

            const float error_y =
                measured_z * estimated_x -
                measured_x * estimated_z;

            const float error_z =
                measured_x * estimated_y -
                measured_y * estimated_x;

            // 按可信度加权的比例反馈修正角速度。
            const float effective_kp = kp_ * accel_weight;
            gx += effective_kp * error_x;
            gy += effective_kp * error_y;
            gz += effective_kp * error_z;
        }
    }
    // 加速度模长过小或处于剧烈加减速/撞击时，本拍跳过加速度修正，只使用陀螺仪。

    // q_dot = 0.5 * q ⊗ [0, gx, gy, gz]
    const float half_dt = 0.5f * dt;

    Quaternion next{};

    next.w = qw + (-qx * gx - qy * gy - qz * gz) * half_dt;
    next.x = qx + ( qw * gx + qy * gz - qz * gy) * half_dt;
    next.y = qy + ( qw * gy - qx * gz + qz * gx) * half_dt;
    next.z = qz + ( qw * gz + qx * gy - qy * gx) * half_dt;

    const float q_norm_sq =
        next.w * next.w +
        next.x * next.x +
        next.y * next.y +
        next.z * next.z;

    if (!std::isfinite(q_norm_sq) || q_norm_sq < 1.0e-12f) {
        return false;
    }

    // 防止数值积分使四元数长度逐渐偏离 1。
    const float inv_q_norm = 1.0f / std::sqrt(q_norm_sq);

    next.w *= inv_q_norm;
    next.x *= inv_q_norm;
    next.y *= inv_q_norm;
    next.z *= inv_q_norm;

    q_ = next;
    return true;
}

Mahony::Quaternion Mahony::quaternion() const
{
    return q_;
}

Mahony::Euler Mahony::euler() const
{
    Euler result{};

    const float qw = q_.w;
    const float qx = q_.x;
    const float qy = q_.y;
    const float qz = q_.z;

    result.roll = std::atan2(
        2.0f * (qw * qx + qy * qz),
        1.0f - 2.0f * (qx * qx + qy * qy)
    );

    // 浮点误差可能让 asin 输入略微超出 [-1, 1]。
    const float sin_pitch = std::clamp(
        2.0f * (qw * qy - qz * qx),
        -1.0f,
        1.0f
    );

    result.pitch = std::asin(sin_pitch);

    result.yaw = std::atan2(
        2.0f * (qw * qz + qx * qy),
        1.0f - 2.0f * (qy * qy + qz * qz)
    );

    return result;
}

void Mahony::reset()
{
    q_ = Quaternion{};
    initialized_ = false;
}

