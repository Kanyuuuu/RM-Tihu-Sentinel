#pragma once

#include <cstdint>
#include <numbers>

#include "User/BSP/can_bus.hpp"

// 大然机器人 DrEmpower 一体化关节通用 CAN 驱动（兼容 PDA / HSA / HCA / DRXP 全系）。
// 协议依据：《大然机器人智能一体化关节电机 CAN 通讯协议-240627》及 251109 官方库交叉核对。
// 帧 ID = (can_id << 5) | cmd_id，标准帧 DLC = 8，负载小端序，对外统一输出轴物理单位。
class DrEmpower
{
public:
    static constexpr uint8_t MIN_NODE_ID = 1U;
    static constexpr uint8_t MAX_NODE_ID = 63U;

    enum class Mode : uint32_t
    {
        Idle = 1U,        // 待机卸载（关 PWM，自由旋转）
        ClosedLoop = 2U   // 闭环控制模式（上电默认）
    };

    enum class DataType : uint16_t
    {
        Float = 0U,
        Uint16 = 1U,
        Int16 = 2U,
        Uint32 = 3U,
        Int32 = 4U
    };

    // 常用开放参数键码（附录二《关节开放参数表》）。
    struct Property
    {
        static constexpr uint16_t CAN_ENABLE_STATE_FEEDBACK = 22001U;  // u32，新版固件不掉电保存
        static constexpr uint16_t REQUESTED_STATE = 30003U;            // u32，1=Idle / 2=ClosedLoop
        static constexpr uint16_t CAN_ID = 31001U;                     // u32，1~63
        static constexpr uint16_t STATE_FEEDBACK_RATE_MS = 31002U;     // u32，默认 2 ms
    };

    struct Feedback
    {
        float angle_deg = 0.0f;   // 输出轴当前角度，°
        float speed_rpm = 0.0f;   // 输出轴当前转速，r/min
        float torque_nm = 0.0f;   // 输出轴当前力矩，Nm
    };

    explicit constexpr DrEmpower(uint8_t can_id) : id_(can_id) {}

    constexpr uint8_t nodeId() const { return id_; }
    constexpr bool hasValidId() const { return id_ >= MIN_NODE_ID && id_ <= MAX_NODE_ID; }
    constexpr uint32_t stdIdBase() const { return static_cast<uint32_t>(id_) << 5; }
    constexpr uint32_t stdIdEnd() const { return stdIdBase() | 0x1FU; }
    constexpr uint32_t commandId(uint8_t cmd_id) const
    {
        return stdIdBase() | static_cast<uint32_t>(cmd_id & 0x1FU);
    }

    // 实时状态反馈帧与 0x08/0x24 单次查询回包固定使用 CMD_ID = 0x01。
    constexpr uint32_t feedbackId() const { return commandId(0x01U); }

    // 仅构造待发送帧，无阻塞、无动态分配；参数或 ID 非法时返回 false 且不修改 out。
    // 力位混合角度控制（CMD_ID = 0x0B）：同时限速与限力矩，最适合初测与防撞保护。
    [[nodiscard]] bool makeAngleAdaptiveFrame(
        CanFrame& out, float angle_deg, float max_speed_rpm, float max_torque_nm) const;
    // 轨迹跟踪角度控制（CMD_ID = 0x19，mode=0）：filter_bandwidth_hz 限幅 [0, 300]。
    [[nodiscard]] bool makeAngleTrackFrame(
        CanFrame& out, float angle_deg, float filter_bandwidth_hz) const;
    // 梯形轨迹角度控制（CMD_ID = 0x1A，mode=1）：max_speed_rpm 与 accel_rpm_s 均须 > 0。
    [[nodiscard]] bool makeAngleTrapezoidFrame(
        CanFrame& out, float angle_deg, float max_speed_rpm, float accel_rpm_s) const;
    // 前馈角度控制（CMD_ID = 0x1B，mode=2）。
    [[nodiscard]] bool makeAngleFeedforwardFrame(
        CanFrame& out, float angle_deg, float speed_ff_rpm, float torque_ff_nm) const;
    // 速度控制（CMD_ID = 0x1C）：ramp_mode=false 前馈扭矩(mode=1)；true 爬升加速度(mode=2)。
    [[nodiscard]] bool makeSpeedFrame(
        CanFrame& out, float speed_rpm, float param, bool ramp_mode = false) const;
    // 力矩控制（CMD_ID = 0x1D）：ramp_mode=false 直接力矩(mode=1)；true 力矩爬升(mode=6)。
    [[nodiscard]] bool makeTorqueFrame(
        CanFrame& out, float torque_nm, float ramp_rate_nm_s = 0.0f, bool ramp_mode = false) const;

    [[nodiscard]] bool makeModeFrame(CanFrame& out, Mode mode) const;
    [[nodiscard]] bool makeStateFeedbackEnableFrame(CanFrame& out, bool enable) const;
    [[nodiscard]] bool makeStateFeedbackRateFrame(CanFrame& out, uint32_t period_ms) const;
    [[nodiscard]] bool makeStateQueryFrame(CanFrame& out) const;
    [[nodiscard]] bool makeEstopFrame(CanFrame& out) const;
    [[nodiscard]] bool makeWritePropertyU32Frame(
        CanFrame& out, uint16_t address, uint32_t value) const;
    [[nodiscard]] bool makeWritePropertyFloatFrame(
        CanFrame& out, uint16_t address, float value) const;

    // 校验实时状态反馈帧并原子更新 feedback_；非本机/非法帧返回 false 且保留旧值。
    bool parseFeedbackFrame(const CanFrame& frame);

    const Feedback& feedback() const { return feedback_; }
    float angleRad() const { return feedback_.angle_deg * (std::numbers::pi_v<float> / 180.0f); }
    float velocityRadS() const { return feedback_.speed_rpm * (std::numbers::pi_v<float> / 30.0f); }

private:
    uint8_t id_;
    Feedback feedback_{};
};
