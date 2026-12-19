#include "DrEmpower.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <limits>

namespace
{
constexpr uint8_t CMD_SYSTEM = 0x08U;
constexpr uint8_t CMD_ANGLE_ADAPTIVE = 0x0BU;
constexpr uint8_t CMD_ANGLE_TRACK = 0x19U;
constexpr uint8_t CMD_ANGLE_TRAPEZOID = 0x1AU;
constexpr uint8_t CMD_ANGLE_FEEDFORWARD = 0x1BU;
constexpr uint8_t CMD_SPEED = 0x1CU;
constexpr uint8_t CMD_TORQUE = 0x1DU;
constexpr uint8_t CMD_WRITE_PROPERTY = 0x1FU;

constexpr uint32_t ORDER_ESTOP = 0x06U;
constexpr uint32_t ORDER_GET_ANGLE_SPEED_TORQUE = 0x24U;

constexpr float SCALE_001 = 100.0f;
constexpr float INV_SCALE_001 = 0.01f;
constexpr float MAX_FILTER_BW_HZ = 300.0f;

static_assert(sizeof(float) == 4U && std::numeric_limits<float>::is_iec559);

void writeU16LE(uint8_t* dst, uint16_t value)
{
    dst[0] = static_cast<uint8_t>(value & 0xFFU);
    dst[1] = static_cast<uint8_t>((value >> 8) & 0xFFU);
}

void writeS16LE(uint8_t* dst, int16_t value)
{
    writeU16LE(dst, static_cast<uint16_t>(value));
}

void writeU32LE(uint8_t* dst, uint32_t value)
{
    dst[0] = static_cast<uint8_t>(value & 0xFFU);
    dst[1] = static_cast<uint8_t>((value >> 8) & 0xFFU);
    dst[2] = static_cast<uint8_t>((value >> 16) & 0xFFU);
    dst[3] = static_cast<uint8_t>((value >> 24) & 0xFFU);
}

void writeFloatLE(uint8_t* dst, float value)
{
    writeU32LE(dst, std::bit_cast<uint32_t>(value));
}

int16_t readS16LE(const uint8_t* src)
{
    const uint16_t raw = static_cast<uint16_t>(
        static_cast<uint16_t>(src[0]) | (static_cast<uint16_t>(src[1]) << 8));
    return static_cast<int16_t>(raw);
}

float readFloatLE(const uint8_t* src)
{
    const uint32_t bits =
        static_cast<uint32_t>(src[0]) |
        (static_cast<uint32_t>(src[1]) << 8) |
        (static_cast<uint32_t>(src[2]) << 16) |
        (static_cast<uint32_t>(src[3]) << 24);
    return std::bit_cast<float>(bits);
}

int16_t encodeScaledSigned(float value)
{
    const float scaled = std::round(value * SCALE_001);
    return static_cast<int16_t>(std::clamp(scaled, -32768.0f, 32767.0f));
}

int16_t encodeScaledPositive(float value, float min_raw = 0.0f)
{
    const float scaled = std::round(std::fabs(value) * SCALE_001);
    return static_cast<int16_t>(std::clamp(scaled, min_raw, 32767.0f));
}
}  // namespace

bool DrEmpower::makeAngleAdaptiveFrame(
    CanFrame& out, float angle_deg, float max_speed_rpm, float max_torque_nm) const
{
    if (!hasValidId() || !std::isfinite(angle_deg) ||
        !std::isfinite(max_speed_rpm) || !std::isfinite(max_torque_nm))
    {
        return false;
    }

    CanFrame frame{commandId(CMD_ANGLE_ADAPTIVE), 8U};
    writeFloatLE(frame.data, angle_deg);
    writeS16LE(frame.data + 4, encodeScaledPositive(max_speed_rpm));
    writeS16LE(frame.data + 6, encodeScaledPositive(max_torque_nm));
    out = frame;
    return true;
}

bool DrEmpower::makeAngleTrackFrame(
    CanFrame& out, float angle_deg, float filter_bandwidth_hz) const
{
    if (!hasValidId() || !std::isfinite(angle_deg) || !std::isfinite(filter_bandwidth_hz))
    {
        return false;
    }

    const float clamped_bw = std::clamp(std::fabs(filter_bandwidth_hz), 0.0f, MAX_FILTER_BW_HZ);
    CanFrame frame{commandId(CMD_ANGLE_TRACK), 8U};
    writeFloatLE(frame.data, angle_deg);
    writeS16LE(frame.data + 4, 0);
    writeS16LE(frame.data + 6, encodeScaledPositive(clamped_bw));
    out = frame;
    return true;
}

bool DrEmpower::makeAngleTrapezoidFrame(
    CanFrame& out, float angle_deg, float max_speed_rpm, float accel_rpm_s) const
{
    // 官方协议提示：梯形轨迹模式 speed 或 accel <= 0 会导致关节报 motor error 并退出闭环。
    if (!hasValidId() || !std::isfinite(angle_deg) ||
        !std::isfinite(max_speed_rpm) || !std::isfinite(accel_rpm_s) ||
        max_speed_rpm <= 0.0f || accel_rpm_s <= 0.0f)
    {
        return false;
    }

    CanFrame frame{commandId(CMD_ANGLE_TRAPEZOID), 8U};
    writeFloatLE(frame.data, angle_deg);
    writeS16LE(frame.data + 4, encodeScaledPositive(max_speed_rpm, 1.0f));
    writeS16LE(frame.data + 6, encodeScaledPositive(accel_rpm_s, 1.0f));
    out = frame;
    return true;
}

bool DrEmpower::makeAngleFeedforwardFrame(
    CanFrame& out, float angle_deg, float speed_ff_rpm, float torque_ff_nm) const
{
    if (!hasValidId() || !std::isfinite(angle_deg) ||
        !std::isfinite(speed_ff_rpm) || !std::isfinite(torque_ff_nm))
    {
        return false;
    }

    CanFrame frame{commandId(CMD_ANGLE_FEEDFORWARD), 8U};
    writeFloatLE(frame.data, angle_deg);
    writeS16LE(frame.data + 4, encodeScaledSigned(speed_ff_rpm));
    writeS16LE(frame.data + 6, encodeScaledSigned(torque_ff_nm));
    out = frame;
    return true;
}

bool DrEmpower::makeSpeedFrame(
    CanFrame& out, float speed_rpm, float param, bool ramp_mode) const
{
    if (!hasValidId() || !std::isfinite(speed_rpm) || !std::isfinite(param))
    {
        return false;
    }

    const int16_t encoded_param = (!ramp_mode && speed_rpm == 0.0f)
        ? 0
        : (ramp_mode ? encodeScaledPositive(param) : encodeScaledSigned(param));
    const uint16_t mode_code = ramp_mode ? 2U : 1U;

    CanFrame frame{commandId(CMD_SPEED), 8U};
    writeFloatLE(frame.data, speed_rpm);
    writeS16LE(frame.data + 4, encoded_param);
    writeU16LE(frame.data + 6, mode_code);
    out = frame;
    return true;
}

bool DrEmpower::makeTorqueFrame(
    CanFrame& out, float torque_nm, float ramp_rate_nm_s, bool ramp_mode) const
{
    if (!hasValidId() || !std::isfinite(torque_nm) || !std::isfinite(ramp_rate_nm_s))
    {
        return false;
    }

    const int16_t encoded_ramp = ramp_mode ? encodeScaledPositive(ramp_rate_nm_s) : 0;
    const uint16_t mode_code = ramp_mode ? 6U : 1U;

    CanFrame frame{commandId(CMD_TORQUE), 8U};
    writeFloatLE(frame.data, torque_nm);
    writeS16LE(frame.data + 4, encoded_ramp);
    writeU16LE(frame.data + 6, mode_code);
    out = frame;
    return true;
}

bool DrEmpower::makeModeFrame(CanFrame& out, Mode mode) const
{
    if (mode != Mode::Idle && mode != Mode::ClosedLoop)
    {
        return false;
    }
    return makeWritePropertyU32Frame(out, Property::REQUESTED_STATE, static_cast<uint32_t>(mode));
}

bool DrEmpower::makeStateFeedbackEnableFrame(CanFrame& out, bool enable) const
{
    return makeWritePropertyU32Frame(out, Property::CAN_ENABLE_STATE_FEEDBACK, enable ? 1U : 0U);
}

bool DrEmpower::makeStateFeedbackRateFrame(CanFrame& out, uint32_t period_ms) const
{
    if (period_ms == 0U)
    {
        return false;
    }
    return makeWritePropertyU32Frame(out, Property::STATE_FEEDBACK_RATE_MS, period_ms);
}

bool DrEmpower::makeStateQueryFrame(CanFrame& out) const
{
    if (!hasValidId())
    {
        return false;
    }

    CanFrame frame{commandId(CMD_SYSTEM), 8U};
    writeU32LE(frame.data, ORDER_GET_ANGLE_SPEED_TORQUE);
    out = frame;
    return true;
}

bool DrEmpower::makeEstopFrame(CanFrame& out) const
{
    if (!hasValidId())
    {
        return false;
    }

    CanFrame frame{commandId(CMD_SYSTEM), 8U};
    writeU32LE(frame.data, ORDER_ESTOP);
    out = frame;
    return true;
}

bool DrEmpower::makeWritePropertyU32Frame(
    CanFrame& out, uint16_t address, uint32_t value) const
{
    if (!hasValidId())
    {
        return false;
    }

    CanFrame frame{commandId(CMD_WRITE_PROPERTY), 8U};
    writeU16LE(frame.data, address);
    writeU16LE(frame.data + 2, static_cast<uint16_t>(DataType::Uint32));
    writeU32LE(frame.data + 4, value);
    out = frame;
    return true;
}

bool DrEmpower::makeWritePropertyFloatFrame(
    CanFrame& out, uint16_t address, float value) const
{
    if (!hasValidId() || !std::isfinite(value))
    {
        return false;
    }

    CanFrame frame{commandId(CMD_WRITE_PROPERTY), 8U};
    writeU16LE(frame.data, address);
    writeU16LE(frame.data + 2, static_cast<uint16_t>(DataType::Float));
    writeFloatLE(frame.data + 4, value);
    out = frame;
    return true;
}

bool DrEmpower::parseFeedbackFrame(const CanFrame& frame)
{
    if (!hasValidId() || frame.is_extended ||
        frame.id != feedbackId() || frame.dlc != 8U)
    {
        return false;
    }

    const float angle_deg = readFloatLE(frame.data);
    if (!std::isfinite(angle_deg))
    {
        return false;
    }

    feedback_.angle_deg = angle_deg;
    feedback_.speed_rpm = static_cast<float>(readS16LE(frame.data + 4)) * INV_SCALE_001;
    feedback_.torque_nm = static_cast<float>(readS16LE(frame.data + 6)) * INV_SCALE_001;
    return true;
}
