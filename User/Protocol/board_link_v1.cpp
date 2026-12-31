#include "User/Protocol/board_link_v1.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <numbers>

#include "User/Config/chassis_config.hpp"
#include "User/Protocol/crc.hpp"

namespace protocol
{
namespace
{
constexpr float DEG_TO_RAD = std::numbers::pi_v<float> / 180.0f;
constexpr float POWER_SCALE = 10.0f;
constexpr float POWER_INV_SCALE = 0.1f;

uint16_t readU16Le(const uint8_t* p)
{
    return static_cast<uint16_t>(
        static_cast<uint16_t>(p[0]) |
        (static_cast<uint16_t>(p[1]) << 8));
}

void writeU16Le(uint8_t* p, uint16_t value)
{
    p[0] = static_cast<uint8_t>(value & 0xFFU);
    p[1] = static_cast<uint8_t>((value >> 8) & 0xFFU);
}

float readF32Le(const uint8_t* p)
{
    uint32_t bits = static_cast<uint32_t>(p[0]) |
                    (static_cast<uint32_t>(p[1]) << 8) |
                    (static_cast<uint32_t>(p[2]) << 16) |
                    (static_cast<uint32_t>(p[3]) << 24);
    float value = 0.0f;
    std::memcpy(&value, &bits, sizeof(value));
    return value;
}

void writeF32Le(uint8_t* p, float value)
{
    const float safe = std::isfinite(value) ? value : 0.0f;
    uint32_t bits = 0U;
    std::memcpy(&bits, &safe, sizeof(bits));
    p[0] = static_cast<uint8_t>(bits & 0xFFU);
    p[1] = static_cast<uint8_t>((bits >> 8) & 0xFFU);
    p[2] = static_cast<uint8_t>((bits >> 16) & 0xFFU);
    p[3] = static_cast<uint8_t>((bits >> 24) & 0xFFU);
}

uint16_t packScaledU16(float value, float scale)
{
    if (!std::isfinite(value) || value <= 0.0f)
    {
        return 0U;
    }
    const float clamped = std::clamp(value * scale, 0.0f, 65535.0f);
    return static_cast<uint16_t>(std::lround(clamped));
}

BoardLinkV1::WireMode toWireMode(ChassisMode mode)
{
    switch (mode)
    {
    case ChassisMode::Independent:
        return BoardLinkV1::WireMode::Independent;
    case ChassisMode::Spin:
        return BoardLinkV1::WireMode::Spin;
    case ChassisMode::XLock:
        return BoardLinkV1::WireMode::XLock;
    case ChassisMode::FollowGimbal:
        return BoardLinkV1::WireMode::FollowGimbal;
    default:
        return BoardLinkV1::WireMode::NoForce;
    }
}

bool toChassisMode(uint8_t wire_mode, ChassisMode& out)
{
    switch (wire_mode)
    {
    case static_cast<uint8_t>(BoardLinkV1::WireMode::NoForce):
        out = ChassisMode::NoForce;
        return true;
    case static_cast<uint8_t>(BoardLinkV1::WireMode::Independent):
        out = ChassisMode::Independent;
        return true;
    case static_cast<uint8_t>(BoardLinkV1::WireMode::Spin):
        out = ChassisMode::Spin;
        return true;
    case static_cast<uint8_t>(BoardLinkV1::WireMode::XLock):
        out = ChassisMode::XLock;
        return true;
    case static_cast<uint8_t>(BoardLinkV1::WireMode::FollowGimbal):
        out = ChassisMode::FollowGimbal;
        return true;
    default:
        return false;
    }
}
}  // namespace

void BoardLinkV1::reset()
{
    rx_len_ = 0U;
}

void BoardLinkV1::rescanAfterError()
{
    while (rx_len_ > 1U)
    {
        std::size_t next_start = rx_len_;
        for (std::size_t i = 1U; i < rx_len_; ++i)
        {
            if (rx_buf_[i] != SOF0)
            {
                continue;
            }
            if ((i + 1U == rx_len_) || (rx_buf_[i + 1U] == SOF1))
            {
                next_start = i;
                break;
            }
        }

        if (next_start >= rx_len_)
        {
            rx_len_ = 0U;
            return;
        }

        const std::size_t remaining = rx_len_ - next_start;
        std::memmove(rx_buf_.data(), rx_buf_.data() + next_start, remaining);
        rx_len_ = remaining;

        if (rx_len_ < HEADER_LEN)
        {
            return;
        }
        if (rx_buf_[2] == MSG_ID_CONTROL && rx_buf_[3] == CONTROL_PAYLOAD_LEN)
        {
            return;
        }
        // 内嵌帧头非法，继续向后重同步（rx_len_ 在每轮严格减小，必然终止）。
        ++stats_.frame_errors;
    }

    rx_len_ = 0U;
}

bool BoardLinkV1::decodeControlPayload(
    std::span<const uint8_t> payload,
    uint32_t rx_ms,
    HostInboundFrame& out)
{
    if (payload.size() != CONTROL_PAYLOAD_LEN)
    {
        ++stats_.frame_errors;
        return false;
    }

    const uint8_t seq = payload[0];
    const uint8_t wire_mode = payload[1];
    const uint8_t flags = payload[2];
    const int8_t follow_offset_deg = static_cast<int8_t>(payload[3]);

    ChassisMode mode = ChassisMode::NoForce;
    if (!toChassisMode(wire_mode, mode))
    {
        ++stats_.frame_errors;
        return false;
    }

    const uint8_t spin_ref_raw =
        static_cast<uint8_t>((flags & CTRL_FLAG_SPIN_REF_MASK) >> CTRL_FLAG_SPIN_REF_SHIFT);
    if (mode == ChassisMode::Spin && spin_ref_raw > 1U)
    {
        // GimbalYaw（2）及 3 当前为预留值，拒绝避免静默误解析为 EntryYaw。
        ++stats_.frame_errors;
        return false;
    }

    const float vx = readF32Le(payload.data() + 4);
    const float vy = readF32Le(payload.data() + 8);
    const float wz = readF32Le(payload.data() + 12);
    const float gimbal_yaw_rel_rad = readF32Le(payload.data() + 16);
    const uint16_t power_limit_dw = readU16Le(payload.data() + 20);
    const uint16_t buffer_energy_dj = readU16Le(payload.data() + 22);
    const uint16_t extra_power_dw = readU16Le(payload.data() + 24);

    if (!std::isfinite(vx) || !std::isfinite(vy) || !std::isfinite(wz))
    {
        ++stats_.frame_errors;
        return false;
    }

    const bool gimbal_yaw_valid = (flags & CTRL_FLAG_GIMBAL_YAW_VALID) != 0U;
    if (gimbal_yaw_valid && !std::isfinite(gimbal_yaw_rel_rad))
    {
        ++stats_.frame_errors;
        return false;
    }

    ChassisCommand cmd{};
    cmd.mode = mode;
    cmd.received_at_ms = rx_ms;
    cmd.enabled = (flags & CTRL_FLAG_ENABLED) != 0U;
    cmd.variable_spin = (flags & CTRL_FLAG_VARIABLE_SPIN) != 0U;
    cmd.heading_hold = (flags & CTRL_FLAG_HEADING_HOLD) != 0U;
    cmd.spin_reference = (spin_ref_raw == 1U) ? SpinReference::WorldYaw : SpinReference::EntryYaw;

    switch (mode)
    {
    case ChassisMode::Independent:
        cmd.velocity = {vx, vy, wz};
        break;
    case ChassisMode::Spin:
        cmd.velocity = {vx, vy, 0.0f};
        cmd.spin_speed_rad_s = wz;
        break;
    case ChassisMode::FollowGimbal:
        cmd.velocity = {vx, vy, 0.0f};
        cmd.follow_offset_rad = static_cast<float>(follow_offset_deg) * DEG_TO_RAD;
        break;
    default:
        cmd.velocity = {};
        break;
    }

    HostInboundFrame parsed{};
    parsed.received_at_ms = rx_ms;
    parsed.msg_id = MSG_ID_CONTROL;
    parsed.seq = seq;
    parsed.chassis_cmd = cmd;

    if (gimbal_yaw_valid)
    {
        parsed.gimbal_yaw = GimbalYawSample{
            .yaw_rel_rad = gimbal_yaw_rel_rad,
            .sample_ms = rx_ms,
            .valid = true
        };
    }

    parsed.power = HostPowerSample{
        .input = {
            .power_limit_w = static_cast<float>(power_limit_dw) * POWER_INV_SCALE,
            .buffer_energy_j = static_cast<float>(buffer_energy_dj) * POWER_INV_SCALE,
            .buffer_valid = (flags & CTRL_FLAG_BUFFER_VALID) != 0U,
            .extra_power_w = static_cast<float>(extra_power_dw) * POWER_INV_SCALE,
            .enabled = (flags & CTRL_FLAG_POWER_LIMIT_EN) != 0U
        },
        .sample_ms = rx_ms,
        .valid = true
    };

    if (rx_seq_primed_)
    {
        const uint8_t delta = static_cast<uint8_t>(seq - last_rx_seq_);
        if (delta > 1U)
        {
            stats_.seq_drops += static_cast<uint32_t>(delta - 1U);
        }
    }
    rx_seq_primed_ = true;
    last_rx_seq_ = seq;
    ++stats_.rx_frames;

    out = parsed;
    return true;
}

bool BoardLinkV1::feedByte(uint8_t byte, uint32_t rx_ms, HostInboundFrame& out)
{
    if (rx_len_ == 0U)
    {
        if (byte == SOF0)
        {
            rx_buf_[0] = byte;
            rx_len_ = 1U;
        }
        return false;
    }

    if (rx_len_ == 1U)
    {
        if (byte == SOF1)
        {
            rx_buf_[1] = byte;
            rx_len_ = 2U;
        }
        else if (byte == SOF0)
        {
            rx_buf_[0] = SOF0;
            rx_len_ = 1U;
        }
        else
        {
            rx_len_ = 0U;
        }
        return false;
    }

    rx_buf_[rx_len_++] = byte;

    if (rx_len_ == HEADER_LEN)
    {
        if (rx_buf_[2] != MSG_ID_CONTROL || rx_buf_[3] != CONTROL_PAYLOAD_LEN)
        {
            ++stats_.frame_errors;
            rescanAfterError();
        }
        return false;
    }

    if (rx_len_ < CONTROL_FRAME_LEN)
    {
        return false;
    }

    const uint16_t expected_crc = crc::calcCrc16(
        std::span<const uint8_t>(rx_buf_.data(), CONTROL_FRAME_LEN - CRC_LEN));
    const uint16_t received_crc = readU16Le(rx_buf_.data() + CONTROL_FRAME_LEN - CRC_LEN);
    if (expected_crc != received_crc)
    {
        ++stats_.crc_errors;
        rescanAfterError();
        return false;
    }

    rx_len_ = 0U;
    return decodeControlPayload(
        std::span<const uint8_t>(rx_buf_.data() + HEADER_LEN, CONTROL_PAYLOAD_LEN),
        rx_ms,
        out);
}

std::size_t BoardLinkV1::encodeFeedback(
    const HostOutboundSnapshot& snapshot,
    std::span<uint8_t> out_buffer)
{
    if (out_buffer.size() < FEEDBACK_FRAME_LEN)
    {
        return 0U;
    }

    const bool imu_ready =
        snapshot.heading.fresh(snapshot.now_ms, chassis_config::spin::HEADING_TIMEOUT_MS);
    const bool remote_override =
        snapshot.remote_online && (snapshot.active_source == CommandSource::Remote);
    const bool fault =
        snapshot.status.over_temperature ||
        snapshot.status.tx_fault ||
        !snapshot.status.all_motors_online ||
        !imu_ready;

    uint8_t status_flags = 0U;
    if (snapshot.status.all_motors_online)
    {
        status_flags |= FB_STATUS_ALL_MOTORS_ONLINE;
    }
    if (imu_ready)
    {
        status_flags |= FB_STATUS_IMU_READY;
    }
    if (snapshot.remote_online)
    {
        status_flags |= FB_STATUS_REMOTE_ONLINE;
    }
    if (remote_override)
    {
        status_flags |= FB_STATUS_REMOTE_OVERRIDE;
    }
    if (snapshot.status.power_limited)
    {
        status_flags |= FB_STATUS_POWER_LIMITED;
    }
    if (snapshot.odometry.slip_detected)
    {
        status_flags |= FB_STATUS_SLIP_DETECTED;
    }
    if (snapshot.status.x_lock_engaged)
    {
        status_flags |= FB_STATUS_X_LOCK_ENGAGED;
    }
    if (fault)
    {
        status_flags |= FB_STATUS_FAULT;
    }

    uint8_t fault_bits = 0U;
    if (snapshot.status.over_temperature)
    {
        fault_bits |= FB_FAULT_OVER_TEMP;
    }
    if (snapshot.status.tx_fault)
    {
        fault_bits |= FB_FAULT_CAN_TX;
    }
    if (!snapshot.status.all_motors_online)
    {
        fault_bits |= FB_FAULT_MOTOR_OFFLINE;
    }
    if (!imu_ready)
    {
        fault_bits |= FB_FAULT_IMU_NOT_READY;
    }
    if (snapshot.host_cmd_timeout)
    {
        fault_bits |= FB_FAULT_HOST_TIMEOUT;
    }

    uint8_t* p = out_buffer.data();
    p[0] = SOF0;
    p[1] = SOF1;
    p[2] = MSG_ID_FEEDBACK;
    p[3] = static_cast<uint8_t>(FEEDBACK_PAYLOAD_LEN);

    uint8_t* payload = p + HEADER_LEN;
    payload[0] = tx_seq_++;
    payload[1] = static_cast<uint8_t>(toWireMode(snapshot.status.mode));
    payload[2] = status_flags;
    payload[3] = fault_bits;
    writeF32Le(payload + 4, snapshot.odometry.velocity.vx);
    writeF32Le(payload + 8, snapshot.odometry.velocity.vy);
    writeF32Le(payload + 12, snapshot.odometry.velocity.wz);
    writeF32Le(payload + 16, snapshot.odometry.pose.x_m);
    writeF32Le(payload + 20, snapshot.odometry.pose.y_m);
    writeF32Le(payload + 24, snapshot.odometry.pose.yaw_rad);
    writeU16Le(payload + 28, packScaledU16(snapshot.status.predicted_power_w, POWER_SCALE));

    const uint16_t crc = crc::calcCrc16(
        std::span<const uint8_t>(p, FEEDBACK_FRAME_LEN - CRC_LEN));
    writeU16Le(p + FEEDBACK_FRAME_LEN - CRC_LEN, crc);

    ++stats_.tx_frames;
    return FEEDBACK_FRAME_LEN;
}

std::size_t BoardLinkV1::encodeControl(
    const ControlWireData& data,
    std::span<uint8_t> out_buffer)
{
    if (out_buffer.size() < CONTROL_FRAME_LEN)
    {
        return 0U;
    }

    uint8_t flags = 0U;
    if (data.enabled)
    {
        flags |= CTRL_FLAG_ENABLED;
    }
    if (data.variable_spin)
    {
        flags |= CTRL_FLAG_VARIABLE_SPIN;
    }
    if (data.heading_hold)
    {
        flags |= CTRL_FLAG_HEADING_HOLD;
    }
    flags |= static_cast<uint8_t>((data.spin_ref & 0x03U) << CTRL_FLAG_SPIN_REF_SHIFT);
    if (data.gimbal_yaw_valid)
    {
        flags |= CTRL_FLAG_GIMBAL_YAW_VALID;
    }
    if (data.power_limit_en)
    {
        flags |= CTRL_FLAG_POWER_LIMIT_EN;
    }
    if (data.buffer_valid)
    {
        flags |= CTRL_FLAG_BUFFER_VALID;
    }

    uint8_t* p = out_buffer.data();
    p[0] = SOF0;
    p[1] = SOF1;
    p[2] = MSG_ID_CONTROL;
    p[3] = static_cast<uint8_t>(CONTROL_PAYLOAD_LEN);

    uint8_t* payload = p + HEADER_LEN;
    payload[0] = data.seq;
    payload[1] = static_cast<uint8_t>(data.mode);
    payload[2] = flags;
    payload[3] = static_cast<uint8_t>(data.follow_offset_deg);
    writeF32Le(payload + 4, data.vx);
    writeF32Le(payload + 8, data.vy);
    writeF32Le(payload + 12, data.wz);
    writeF32Le(payload + 16, data.gimbal_yaw_rel_rad);
    writeU16Le(payload + 20, packScaledU16(data.power_limit_w, POWER_SCALE));
    writeU16Le(payload + 22, packScaledU16(data.buffer_energy_j, POWER_SCALE));
    writeU16Le(payload + 24, packScaledU16(data.extra_power_w, POWER_SCALE));

    const uint16_t crc = crc::calcCrc16(
        std::span<const uint8_t>(p, CONTROL_FRAME_LEN - CRC_LEN));
    writeU16Le(p + CONTROL_FRAME_LEN - CRC_LEN, crc);
    return CONTROL_FRAME_LEN;
}

bool BoardLinkV1::decodeFeedback(
    std::span<const uint8_t> frame,
    FeedbackWireData& out)
{
    if (frame.size() != FEEDBACK_FRAME_LEN)
    {
        return false;
    }

    const uint8_t* p = frame.data();
    if (p[0] != SOF0 || p[1] != SOF1 ||
        p[2] != MSG_ID_FEEDBACK || p[3] != FEEDBACK_PAYLOAD_LEN)
    {
        return false;
    }

    const uint16_t expected_crc = crc::calcCrc16(
        std::span<const uint8_t>(p, FEEDBACK_FRAME_LEN - CRC_LEN));
    if (expected_crc != readU16Le(p + FEEDBACK_FRAME_LEN - CRC_LEN))
    {
        return false;
    }

    const uint8_t* payload = p + HEADER_LEN;
    ChassisMode mode_check = ChassisMode::NoForce;
    if (!toChassisMode(payload[1], mode_check))
    {
        return false;
    }

    const float meas_vx = readF32Le(payload + 4);
    const float meas_vy = readF32Le(payload + 8);
    const float meas_wz = readF32Le(payload + 12);
    const float odom_x_m = readF32Le(payload + 16);
    const float odom_y_m = readF32Le(payload + 20);
    const float odom_yaw_rad = readF32Le(payload + 24);
    if (!std::isfinite(meas_vx) || !std::isfinite(meas_vy) || !std::isfinite(meas_wz) ||
        !std::isfinite(odom_x_m) || !std::isfinite(odom_y_m) || !std::isfinite(odom_yaw_rad))
    {
        return false;
    }

    const uint8_t status_flags = payload[2];
    FeedbackWireData decoded{};
    decoded.seq = payload[0];
    decoded.actual_mode = static_cast<WireMode>(payload[1]);
    decoded.all_motors_online = (status_flags & FB_STATUS_ALL_MOTORS_ONLINE) != 0U;
    decoded.imu_ready = (status_flags & FB_STATUS_IMU_READY) != 0U;
    decoded.remote_online = (status_flags & FB_STATUS_REMOTE_ONLINE) != 0U;
    decoded.remote_override = (status_flags & FB_STATUS_REMOTE_OVERRIDE) != 0U;
    decoded.power_limited = (status_flags & FB_STATUS_POWER_LIMITED) != 0U;
    decoded.slip_detected = (status_flags & FB_STATUS_SLIP_DETECTED) != 0U;
    decoded.x_lock_engaged = (status_flags & FB_STATUS_X_LOCK_ENGAGED) != 0U;
    decoded.fault = (status_flags & FB_STATUS_FAULT) != 0U;
    decoded.fault_bits = payload[3];
    decoded.meas_vx = meas_vx;
    decoded.meas_vy = meas_vy;
    decoded.meas_wz = meas_wz;
    decoded.odom_x_m = odom_x_m;
    decoded.odom_y_m = odom_y_m;
    decoded.odom_yaw_rad = odom_yaw_rad;
    decoded.pred_power_w = static_cast<float>(readU16Le(payload + 28)) * POWER_INV_SCALE;

    out = decoded;
    return true;
}
}  // namespace protocol
