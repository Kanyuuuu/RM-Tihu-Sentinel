#include "DM4310.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <limits>

namespace
{
constexpr uint16_t MAX_12BIT = 0xFFF;
constexpr uint16_t MAX_16BIT = 0xFFFF;
constexpr uint16_t SERVICE_ID = 0x7FF;

bool inRange(float value, float minimum, float maximum)
{
    return value >= minimum && value <= maximum;
}

// 对称量程 [-limit, +limit] 线性映射至无符号整数，按手册向下截断。
uint16_t encodeSigned(float value, float limit, uint16_t maximum)
{
    return static_cast<uint16_t>((value / limit + 1.0f) * 0.5f * maximum);
}

float decodeSigned(uint16_t raw, float limit, uint16_t maximum)
{
    return (2.0f * raw / maximum - 1.0f) * limit;
}

void writeFloatLE(uint8_t* bytes, float value)
{
    static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559);
    const uint32_t bits = std::bit_cast<uint32_t>(value);
    for (unsigned i = 0; i < 4; ++i)
        bytes[i] = static_cast<uint8_t>(bits >> (8 * i));
}
}

bool DM4310::validConfig() const
{
    const auto offset = static_cast<uint16_t>(config_.mode);
    return offset <= 0x300 && (offset & 0xFF) == 0 &&
           commandId() < SERVICE_ID && feedbackId() <= 0x7FF &&
           std::isfinite(config_.p_max_rad) && config_.p_max_rad > 0 &&
           std::isfinite(config_.v_max_rad_s) && config_.v_max_rad_s > 0 &&
           std::isfinite(config_.t_max_nm) && config_.t_max_nm > 0;
}

bool DM4310::makeActionFrame(CanFrame& out, Action action) const
{
    const auto opcode = static_cast<uint8_t>(action);
    if (!validConfig() || opcode < 0xFB || opcode > 0xFE)
        return false;

    out = CanFrame{commandId(), 8};
    std::fill_n(out.data, 7, 0xFF);
    out.data[7] = opcode;
    return true;
}

bool DM4310::makeStatusRequest(CanFrame& out) const
{
    if (!validConfig())
        return false;

    // 达妙 SDK 的 refresh_motor_status：CANID_L, CANID_H, 0xCC, 0x00。
    out = CanFrame{SERVICE_ID, 4};
    out.data[0] = static_cast<uint8_t>(config_.motor_id);
    out.data[1] = static_cast<uint8_t>(config_.motor_id >> 8);
    out.data[2] = 0xCC;
    return true;
}

bool DM4310::makeMitFrame(CanFrame& out, const MitCommand& command) const
{
    if (!validConfig() || config_.mode != Mode::Mit ||
        !inRange(command.position_rad, -config_.p_max_rad, config_.p_max_rad) ||
        !inRange(command.velocity_rad_s, -config_.v_max_rad_s, config_.v_max_rad_s) ||
        !inRange(command.kp, 0, 500) || !inRange(command.kd, 0, 5) ||
        !inRange(command.torque_nm, -config_.t_max_nm, config_.t_max_nm))
        return false;

    const uint16_t position = encodeSigned(command.position_rad, config_.p_max_rad, MAX_16BIT);
    const uint16_t velocity = encodeSigned(command.velocity_rad_s, config_.v_max_rad_s, MAX_12BIT);
    const uint16_t kp = static_cast<uint16_t>(command.kp / 500.0f * MAX_12BIT);
    const uint16_t kd = static_cast<uint16_t>(command.kd / 5.0f * MAX_12BIT);
    const uint16_t torque = encodeSigned(command.torque_nm, config_.t_max_nm, MAX_12BIT);

    // 这些极值组合与清错、使能、失能、保存零点指令的 8 字节完全相同。
    if (position == MAX_16BIT && velocity == MAX_12BIT && kp == MAX_12BIT &&
        kd == MAX_12BIT && torque >= 0xFFB && torque <= 0xFFE)
        return false;

    out = CanFrame{commandId(), 8};
    out.data[0] = static_cast<uint8_t>(position >> 8);
    out.data[1] = static_cast<uint8_t>(position);
    out.data[2] = static_cast<uint8_t>(velocity >> 4);
    out.data[3] = static_cast<uint8_t>((velocity << 4) | (kp >> 8));
    out.data[4] = static_cast<uint8_t>(kp);
    out.data[5] = static_cast<uint8_t>(kd >> 4);
    out.data[6] = static_cast<uint8_t>((kd << 4) | (torque >> 8));
    out.data[7] = static_cast<uint8_t>(torque);
    return true;
}

bool DM4310::makePositionVelocityFrame(CanFrame& out, float position_rad, float speed_limit_rad_s) const
{
    if (!validConfig() || config_.mode != Mode::PositionVelocity || !std::isfinite(position_rad) ||
        !std::isfinite(speed_limit_rad_s) || speed_limit_rad_s < 0)
        return false;

    out = CanFrame{commandId(), 8};
    writeFloatLE(out.data, position_rad);
    writeFloatLE(out.data + 4, speed_limit_rad_s);
    return true;
}

bool DM4310::makeVelocityFrame(CanFrame& out, float velocity_rad_s) const
{
    if (!validConfig() || config_.mode != Mode::Velocity || !std::isfinite(velocity_rad_s))
        return false;

    out = CanFrame{commandId(), 4};
    writeFloatLE(out.data, velocity_rad_s);
    return true;
}

bool DM4310::makePositionForceFrame(CanFrame& out, float position_rad,
                                    float speed_limit_rad_s, float current_fraction) const
{
    if (!validConfig() || config_.mode != Mode::PositionForce || !std::isfinite(position_rad) ||
        !inRange(speed_limit_rad_s, 0, 100) || !inRange(current_fraction, 0, 1))
        return false;

    out = CanFrame{commandId(), 8};
    writeFloatLE(out.data, position_rad);
    const auto speed = static_cast<uint16_t>(speed_limit_rad_s * 100);
    const auto current = static_cast<uint16_t>(current_fraction * 10000);
    out.data[4] = static_cast<uint8_t>(speed);
    out.data[5] = static_cast<uint8_t>(speed >> 8);
    out.data[6] = static_cast<uint8_t>(current);
    out.data[7] = static_cast<uint8_t>(current >> 8);
    return true;
}

bool DM4310::parseFeedbackFrame(const CanFrame& frame)
{
    if (!validConfig() || frame.is_extended || frame.id != feedbackId() || frame.dlc != 8 ||
        (frame.data[0] & 0x0F) != (config_.motor_id & 0x0F))
        return false;

    const auto* data = frame.data;
    const uint16_t position = (data[1] << 8) | data[2];
    const uint16_t velocity = (data[3] << 4) | (data[4] >> 4);
    const uint16_t torque = ((data[4] & 0x0F) << 8) | data[5];
    feedback_.status = data[0] >> 4;
    feedback_.position_rad = decodeSigned(position, config_.p_max_rad, MAX_16BIT);
    feedback_.velocity_rad_s = decodeSigned(velocity, config_.v_max_rad_s, MAX_12BIT);
    feedback_.torque_nm = decodeSigned(torque, config_.t_max_nm, MAX_12BIT);
    feedback_.mos_temperature_c = data[6];
    feedback_.rotor_temperature_c = data[7];
    return true;
}
