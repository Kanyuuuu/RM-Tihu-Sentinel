#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

#include "User/Protocol/host_contract.hpp"

namespace protocol
{
// 上下板通信协议 v1（小端序、双帧头 0xA5 0x5A + DJI CRC16，显式 memcpy 编解码）。
class BoardLinkV1 final : public IHostProtocol
{
public:
    static constexpr uint8_t SOF0 = 0xA5U;
    static constexpr uint8_t SOF1 = 0x5AU;

    static constexpr uint8_t MSG_ID_CONTROL = 0x01U;
    static constexpr uint8_t MSG_ID_FEEDBACK = 0x02U;

    static constexpr std::size_t HEADER_LEN = 4U;
    static constexpr std::size_t CRC_LEN = 2U;

    static constexpr std::size_t CONTROL_PAYLOAD_LEN = 26U;
    static constexpr std::size_t CONTROL_FRAME_LEN = HEADER_LEN + CONTROL_PAYLOAD_LEN + CRC_LEN;

    static constexpr std::size_t FEEDBACK_PAYLOAD_LEN = 30U;
    static constexpr std::size_t FEEDBACK_FRAME_LEN = HEADER_LEN + FEEDBACK_PAYLOAD_LEN + CRC_LEN;

    // 线协议模式编码（独立于内部 ChassisMode 枚举值变化）。
    enum class WireMode : uint8_t
    {
        NoForce = 0U,
        Independent = 1U,
        Spin = 2U,
        XLock = 3U,
        FollowGimbal = 4U
    };

    // Control 帧 flags 位定义。
    static constexpr uint8_t CTRL_FLAG_ENABLED = 1U << 0;
    static constexpr uint8_t CTRL_FLAG_VARIABLE_SPIN = 1U << 1;
    static constexpr uint8_t CTRL_FLAG_HEADING_HOLD = 1U << 2;
    static constexpr uint8_t CTRL_FLAG_SPIN_REF_SHIFT = 3U;
    static constexpr uint8_t CTRL_FLAG_SPIN_REF_MASK = 0x03U << CTRL_FLAG_SPIN_REF_SHIFT;
    static constexpr uint8_t CTRL_FLAG_GIMBAL_YAW_VALID = 1U << 5;
    static constexpr uint8_t CTRL_FLAG_POWER_LIMIT_EN = 1U << 6;
    static constexpr uint8_t CTRL_FLAG_BUFFER_VALID = 1U << 7;

    // Feedback 帧 status_flags 位定义。
    static constexpr uint8_t FB_STATUS_ALL_MOTORS_ONLINE = 1U << 0;
    static constexpr uint8_t FB_STATUS_IMU_READY = 1U << 1;
    static constexpr uint8_t FB_STATUS_REMOTE_ONLINE = 1U << 2;
    static constexpr uint8_t FB_STATUS_REMOTE_OVERRIDE = 1U << 3;
    static constexpr uint8_t FB_STATUS_POWER_LIMITED = 1U << 4;
    static constexpr uint8_t FB_STATUS_SLIP_DETECTED = 1U << 5;
    static constexpr uint8_t FB_STATUS_X_LOCK_ENGAGED = 1U << 6;
    static constexpr uint8_t FB_STATUS_FAULT = 1U << 7;

    // Feedback 帧 fault_bits 位定义。
    static constexpr uint8_t FB_FAULT_OVER_TEMP = 1U << 0;
    static constexpr uint8_t FB_FAULT_CAN_TX = 1U << 1;
    static constexpr uint8_t FB_FAULT_MOTOR_OFFLINE = 1U << 2;
    static constexpr uint8_t FB_FAULT_IMU_NOT_READY = 1U << 3;
    static constexpr uint8_t FB_FAULT_HOST_TIMEOUT = 1U << 4;

    struct ControlWireData
    {
        uint8_t seq = 0U;
        WireMode mode = WireMode::NoForce;
        bool enabled = false;
        bool variable_spin = false;
        bool heading_hold = false;
        uint8_t spin_ref = 0U;  // 0=EntryYaw, 1=WorldYaw, 2=GimbalYaw（预留）
        bool gimbal_yaw_valid = false;
        bool power_limit_en = false;
        bool buffer_valid = false;
        int8_t follow_offset_deg = 0;
        float vx = 0.0f;
        float vy = 0.0f;
        float wz = 0.0f;
        float gimbal_yaw_rel_rad = 0.0f;
        float power_limit_w = 0.0f;
        float buffer_energy_j = 0.0f;
        float extra_power_w = 0.0f;
    };

    struct FeedbackWireData
    {
        uint8_t seq = 0U;
        WireMode actual_mode = WireMode::NoForce;
        bool all_motors_online = false;
        bool imu_ready = false;
        bool remote_online = false;
        bool remote_override = false;
        bool power_limited = false;
        bool slip_detected = false;
        bool x_lock_engaged = false;
        bool fault = false;
        uint8_t fault_bits = 0U;
        float meas_vx = 0.0f;
        float meas_vy = 0.0f;
        float meas_wz = 0.0f;
        float odom_x_m = 0.0f;
        float odom_y_m = 0.0f;
        float odom_yaw_rad = 0.0f;
        float pred_power_w = 0.0f;
    };

    bool feedByte(uint8_t byte, uint32_t rx_ms, HostInboundFrame& out) override;
    std::size_t encodeFeedback(
        const HostOutboundSnapshot& snapshot,
        std::span<uint8_t> out_buffer) override;
    ProtocolStats stats() const override { return stats_; }
    void reset() override;

    // 供上位机参考实现与单元测试使用的对称编解码接口。
    static std::size_t encodeControl(
        const ControlWireData& data,
        std::span<uint8_t> out_buffer);
    static bool decodeFeedback(
        std::span<const uint8_t> frame,
        FeedbackWireData& out);

private:
    bool decodeControlPayload(
        std::span<const uint8_t> payload,
        uint32_t rx_ms,
        HostInboundFrame& out);
    void rescanAfterError();

    std::array<uint8_t, CONTROL_FRAME_LEN> rx_buf_{};
    std::size_t rx_len_ = 0U;
    bool rx_seq_primed_ = false;
    uint8_t last_rx_seq_ = 0U;
    uint8_t tx_seq_ = 0U;
    ProtocolStats stats_{};
};
}  // namespace protocol
