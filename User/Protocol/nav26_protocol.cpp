#include "User/Protocol/nav26_protocol.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

#include "User/Config/chassis_config.hpp"

namespace protocol
{
namespace
{
constexpr float MILLI_TO_UNIT = 0.001f;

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

int32_t readI32Le(const uint8_t* p)
{
    const uint32_t bits = static_cast<uint32_t>(p[0]) |
                          (static_cast<uint32_t>(p[1]) << 8) |
                          (static_cast<uint32_t>(p[2]) << 16) |
                          (static_cast<uint32_t>(p[3]) << 24);
    int32_t value = 0;
    std::memcpy(&value, &bits, sizeof(value));
    return value;
}

void writeI32Le(uint8_t* p, int32_t value)
{
    uint32_t bits = 0U;
    std::memcpy(&bits, &value, sizeof(bits));
    p[0] = static_cast<uint8_t>(bits & 0xFFU);
    p[1] = static_cast<uint8_t>((bits >> 8) & 0xFFU);
    p[2] = static_cast<uint8_t>((bits >> 16) & 0xFFU);
    p[3] = static_cast<uint8_t>((bits >> 24) & 0xFFU);
}

float readF32Le(const uint8_t* p)
{
    const uint32_t bits = static_cast<uint32_t>(p[0]) |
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

int32_t toMilliI32(float value)
{
    if (!std::isfinite(value))
    {
        return 0;
    }
    const float scaled = std::clamp(value * 1000.0f, -1.0e9f, 1.0e9f);
    return static_cast<int32_t>(std::lround(scaled));
}

bool withinRawSpeedBound(int32_t value, int32_t bound)
{
    return value >= -bound && value <= bound;
}
}  // namespace

Nav26Protocol::Nav26Protocol(const Nav26Config& config)
    : config_(config)
{
}

uint8_t Nav26Protocol::calcCrc8Poly07(std::span<const uint8_t> data)
{
    uint8_t crc = CRC8_INIT;
    for (const uint8_t byte : data)
    {
        crc ^= byte;
        for (int bit = 0; bit < 8; ++bit)
        {
            if ((crc & 0x80U) != 0U)
            {
                crc = static_cast<uint8_t>((crc << 1) ^ CRC8_POLY);
            }
            else
            {
                crc = static_cast<uint8_t>(crc << 1);
            }
        }
    }
    return crc;
}

void Nav26Protocol::reset()
{
    rx_len_ = 0U;
}

void Nav26Protocol::rescanAfterError()
{
    std::size_t next_start = rx_len_;
    for (std::size_t i = 1U; i < rx_len_; ++i)
    {
        if (rx_buf_[i] == SOF_RX)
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
}

bool Nav26Protocol::decodePayload(uint32_t rx_ms, HostInboundFrame& out)
{
    const int32_t vx_i = readI32Le(rx_buf_.data() + 1U);
    const int32_t vy_i = readI32Le(rx_buf_.data() + 5U);
    const int32_t wz_i = readI32Le(rx_buf_.data() + 9U);
    const float yaw_set = readF32Le(rx_buf_.data() + 13U);
    const float pitch_set = readF32Le(rx_buf_.data() + 17U);
    const uint8_t fire = rx_buf_[21U];

    if (!withinRawSpeedBound(vx_i, MAX_RAW_SPEED_MILLI) ||
        !withinRawSpeedBound(vy_i, MAX_RAW_SPEED_MILLI) ||
        !withinRawSpeedBound(wz_i, MAX_RAW_SPEED_MILLI) ||
        !std::isfinite(yaw_set) ||
        !std::isfinite(pitch_set))
    {
        ++stats_.frame_errors;
        return false;
    }

    const float max_lin = std::max(0.0f, config_.max_linear_mps);
    const float max_wz = std::max(0.0f, config_.max_yaw_rad_s);

    const float vx = std::clamp(static_cast<float>(vx_i) * MILLI_TO_UNIT, -max_lin, max_lin);
    const float vy = std::clamp(static_cast<float>(vy_i) * MILLI_TO_UNIT, -max_lin, max_lin);
    const float wz = std::clamp(static_cast<float>(wz_i) * MILLI_TO_UNIT, -max_wz, max_wz);

    last_yaw_set_ = yaw_set;
    last_pitch_set_ = pitch_set;
    last_fire_ = fire;

    out.received_at_ms = rx_ms;
    out.msg_id = SOF_RX;
    out.seq = 0U;
    out.gimbal_yaw.reset();
    out.power.reset();
    out.reset_odometry = false;
    ChassisCommand& cmd = out.chassis_cmd.emplace();
    cmd.mode = ChassisMode::Independent;
    cmd.velocity = {vx, vy, wz};
    cmd.received_at_ms = rx_ms;
    cmd.enabled = true;
    cmd.heading_hold = false;

    ++stats_.rx_frames;
    return true;
}

bool Nav26Protocol::feedByte(uint8_t byte, uint32_t rx_ms, HostInboundFrame& out)
{
    if (rx_len_ == 0U)
    {
        if (byte == SOF_RX)
        {
            rx_buf_[0] = byte;
            rx_len_ = 1U;
        }
        return false;
    }

    rx_buf_[rx_len_++] = byte;
    if (rx_len_ < RX_FRAME_LEN)
    {
        return false;
    }

    const uint8_t expected_crc =
        calcCrc8Poly07(std::span<const uint8_t>(rx_buf_.data(), RX_FRAME_LEN - 1U));
    if (expected_crc != rx_buf_[RX_FRAME_LEN - 1U])
    {
        ++stats_.crc_errors;
        rescanAfterError();
        return false;
    }

    const bool ok = decodePayload(rx_ms, out);
    rx_len_ = 0U;
    return ok;
}

std::size_t Nav26Protocol::encodeFeedback(
    const HostOutboundSnapshot& snapshot,
    std::span<uint8_t> out_buffer)
{
    if (out_buffer.size() < TX_FRAME_LEN)
    {
        return 0U;
    }

    const bool imu_fresh =
        snapshot.heading.fresh(snapshot.now_ms, chassis_config::spin::HEADING_TIMEOUT_MS);
    const float yaw =
        (imu_fresh && std::isfinite(snapshot.heading.yaw_rad))
            ? snapshot.heading.yaw_rad
            : 0.0f;
    constexpr float pitch = 0.0f;

    uint8_t* p = out_buffer.data();
    p[0] = SOF_TX;
    writeF32Le(p + 1U, yaw);
    writeF32Le(p + 5U, pitch);
    writeU16Le(p + 9U, config_.default_robot_hp);
    p[11] = config_.default_robot_id;
    p[12] = static_cast<uint8_t>(
        ((config_.default_game_progress & 0x0FU) << 4) |
        (config_.default_hp_reason & 0x0FU));
    p[13] = calcCrc8Poly07(std::span<const uint8_t>(p, TX_FRAME_LEN - 1U));

    ++stats_.tx_frames;
    return TX_FRAME_LEN;
}

std::size_t Nav26Protocol::encodeCommand(
    const CommandWireData& data,
    std::span<uint8_t> out_buffer)
{
    if (out_buffer.size() < RX_FRAME_LEN)
    {
        return 0U;
    }

    uint8_t* p = out_buffer.data();
    p[0] = SOF_RX;
    writeI32Le(p + 1U, toMilliI32(data.vx));
    writeI32Le(p + 5U, toMilliI32(data.vy));
    writeI32Le(p + 9U, toMilliI32(data.wz));
    writeF32Le(p + 13U, data.yaw_set);
    writeF32Le(p + 17U, data.pitch_set);
    p[21] = data.fire;
    p[22] = calcCrc8Poly07(std::span<const uint8_t>(p, RX_FRAME_LEN - 1U));
    return RX_FRAME_LEN;
}

bool Nav26Protocol::decodeFeedback(
    std::span<const uint8_t> frame,
    FeedbackWireData& out)
{
    if (frame.size() != TX_FRAME_LEN)
    {
        return false;
    }

    const uint8_t* p = frame.data();
    if (p[0] != SOF_TX)
    {
        return false;
    }

    const uint8_t expected_crc = calcCrc8Poly07(frame.first(TX_FRAME_LEN - 1U));
    if (expected_crc != p[TX_FRAME_LEN - 1U])
    {
        return false;
    }

    const float yaw = readF32Le(p + 1U);
    const float pitch = readF32Le(p + 5U);
    if (!std::isfinite(yaw) || !std::isfinite(pitch))
    {
        return false;
    }

    const uint8_t packed = p[12];
    out = FeedbackWireData{
        .yaw = yaw,
        .pitch = pitch,
        .robot_hp = readU16Le(p + 9U),
        .robot_id = p[11],
        .game_progress = static_cast<uint8_t>((packed >> 4) & 0x0FU),
        .hp_deduction_reason = static_cast<uint8_t>(packed & 0x0FU)
    };
    return true;
}
}  // namespace protocol
