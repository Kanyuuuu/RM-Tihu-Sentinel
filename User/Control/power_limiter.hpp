#pragma once

#include <array>
#include <cstdint>

namespace power_limiter
{
// 单台驱动电机的物理功率预测模型（SI 国际单位，便于由手册起步、实车回归精标）。
// P(I, ω) = kt * I * ω + k1 * ω² + k2 * I²
struct MotorPowerModel
{
    float max_current_a = 20.0f;         // 协议满幅 16384 对应的相电流，A
    float kt_nm_per_a = 0.015622f;       // 转子侧转矩常数，N·m/A
    float k1_viscous = 1.0e-5f;          // 铁损与粘滞阻尼系数，W/(rad/s)²
    float k2_copper_ohm = 0.30f;         // 绕组与电调导通铜损等效电阻，Ω
};

// 底盘驱动功率限制与缓冲能量闭环配置（情况 A：仅 4 台驱动电机计入底盘功率检测）。
struct DrivePowerConfig
{
    MotorPowerModel drive_model{};
    float static_power_w = 3.0f;         // 底盘供电轨静态待机功耗 P0，W
    float default_power_limit_w = 100.0f;// 外部未提供有效上限时的默认功率上限，W
    float fallback_limit_scale = 0.90f;  // 无缓冲反馈时的保守限幅系数（留 10% 模型误差余量）
    float target_buffer_j = 35.0f;       // 缓冲能量闭环目标水位，J（满值 60 J）
    float buffer_kp_w_per_j = 2.0f;      // 缓冲能量比例增益，W/J
    float max_surplus_boost_w = 20.0f;   // 缓冲充裕时的最大瞬时超发功率，W
    float min_available_power_w = 20.0f; // 低缓冲下的最低保底可用功率，W
};

// 外部实时功率约束输入（与裁判系统/超级电容硬件完全解耦）。
struct PowerInput
{
    // 裁判系统给定的底盘额定功率上限，W；<= 0 时自动采用 config.default_power_limit_w。
    float power_limit_w = 0.0f;
    // 裁判系统实时剩余缓冲能量，J。
    float buffer_energy_j = 0.0f;
    // buffer_energy_j 是否有效；false 时走保守回退系数，不使用缓冲超发。
    bool buffer_valid = false;
    // 预留给未来超级电容的可额外释放功率裕度，W（>= 0）。
    float extra_power_w = 0.0f;
    // 是否启用功率限制。
    bool enabled = true;
};

// 单台驱动电机本拍的给定电流与实测转子转速。
struct DriveMotorSample
{
    int16_t desired_current_raw = 0;  // 协议电流给定，[-16384, +16384]
    int16_t speed_rpm = 0;            // 实测转子转速，RPM
};

// 本拍功率限幅输出及遥测快照。
struct PowerLimitResult
{
    std::array<int16_t, 4> drive_currents{};
    float available_power_w = 0.0f;          // 本拍允许整车驱动供电轨总功率上限，W
    float predicted_raw_power_w = 0.0f;      // 限幅前预测总功率，W
    float predicted_limited_power_w = 0.0f;  // 限幅后预测总功率，W
    float drive_scale = 1.0f;                // 驱动电流统一缩放系数，[0, 1]
    bool limited = false;                    // 本拍是否实际触发了电流缩减
};

// 计算本拍驱动供电轨可用总功率上限（含缓冲能量闭环与无缓冲保守回退），单位 W。
float computeAvailablePowerW(const PowerInput& input, const DrivePowerConfig& config);

// 预测 4 台驱动电机在给定缩放系数 scale 下的整车功率（含静态功耗 P0），单位 W。
float predictDriveTotalPowerW(
    const std::array<DriveMotorSample, 4>& motors,
    const DrivePowerConfig& config,
    float scale = 1.0f
);

// 对 4 台驱动电机执行一元二次方程精确功率限幅，保持四轮力矩比例不变。
PowerLimitResult limitDrivePower(
    const PowerInput& input,
    const std::array<DriveMotorSample, 4>& motors,
    const DrivePowerConfig& config
);
}  // namespace power_limiter
