#include "DM4310.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <limits>

namespace
{
constexpr uint16_t MAX_12BIT = 0xFFFU;
constexpr uint16_t MAX_16BIT = 0xFFFFU;
constexpr uint8_t CMD_READ_PARAM = 0x33U;
constexpr uint8_t CMD_WRITE_PARAM = 0x55U;
constexpr uint8_t CMD_SAVE_PARAM = 0xAAU;
constexpr uint8_t CMD_REFRESH_STATUS = 0xCCU;

bool inRange(float value, float minimum, float maximum)
{
    return value >= minimum && value <= maximum;
}

bool isValidMode(DM4310::Mode mode)
{
    const auto offset = static_cast<uint16_t>(mode);
    return offset <= 0x300U && (offset & 0xFFU) == 0U;
}

bool isKnownRegister(uint8_t rid)
{
    return rid <= 36U || (rid >= 50U && rid <= 55U) || rid == 80U || rid == 81U;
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

void writeU32LE(uint8_t* bytes, uint32_t value)
{
    for (unsigned i = 0; i < 4U; ++i)
    {
        bytes[i] = static_cast<uint8_t>((value >> (8U * i)) & 0xFFU);
    }
}

void writeFloatLE(uint8_t* bytes, float value)
{
    static_assert(sizeof(float) == 4U && std::numeric_limits<float>::is_iec559);
    writeU32LE(bytes, std::bit_cast<uint32_t>(value));
}

uint32_t readU32LE(const uint8_t* bytes)
{
    return static_cast<uint32_t>(bytes[0]) |
           (static_cast<uint32_t>(bytes[1]) << 8) |
           (static_cast<uint32_t>(bytes[2]) << 16) |
           (static_cast<uint32_t>(bytes[3]) << 24);
}
}  // namespace

bool DM4310::validConfig() const
{
    return isValidMode(config_.mode) &&
           commandId() < SERVICE_ID && feedbackId() < SERVICE_ID &&
           feedbackId() != commandId() &&
           std::isfinite(config_.p_max_rad) && config_.p_max_rad > 0.0f &&
           std::isfinite(config_.v_max_rad_s) && config_.v_max_rad_s > 0.0f &&
           std::isfinite(config_.t_max_nm) && config_.t_max_nm > 0.0f;
}

bool DM4310::makeActionFrame(CanFrame& out, Action action) const
{
    const auto opcode = static_cast<uint8_t>(action);
    if (!validConfig() || opcode < 0xFBU || opcode > 0xFEU)
    {
        return false;
    }

    out = CanFrame{commandId(), 8U};
    std::fill_n(out.data, 7, 0xFFU);
    out.data[7] = opcode;
    return true;
}

bool DM4310::makeStatusRequest(CanFrame& out) const
{
    if (!validConfig())
    {
        return false;
    }

    // 达妙 SDK 的 refresh_motor_status：CANID_L, CANID_H, 0xCC, 0x00。
    out = CanFrame{SERVICE_ID, 4U};
    out.data[0] = static_cast<uint8_t>(config_.motor_id & 0xFFU);
    out.data[1] = static_cast<uint8_t>(config_.motor_id >> 8);
    out.data[2] = CMD_REFRESH_STATUS;
    return true;
}

bool DM4310::makeMitFrame(CanFrame& out, const MitCommand& command) const
{
    if (!validConfig() || config_.mode != Mode::Mit ||
        !inRange(command.position_rad, -config_.p_max_rad, config_.p_max_rad) ||
        !inRange(command.velocity_rad_s, -config_.v_max_rad_s, config_.v_max_rad_s) ||
        !inRange(command.kp, 0.0f, 500.0f) || !inRange(command.kd, 0.0f, 5.0f) ||
        !inRange(command.torque_nm, -config_.t_max_nm, config_.t_max_nm))
    {
        return false;
    }

    const uint16_t position = encodeSigned(command.position_rad, config_.p_max_rad, MAX_16BIT);
    const uint16_t velocity = encodeSigned(command.velocity_rad_s, config_.v_max_rad_s, MAX_12BIT);
    const uint16_t kp = static_cast<uint16_t>(command.kp / 500.0f * MAX_12BIT);
    const uint16_t kd = static_cast<uint16_t>(command.kd / 5.0f * MAX_12BIT);
    const uint16_t torque = encodeSigned(command.torque_nm, config_.t_max_nm, MAX_12BIT);

    // 这些极值组合与清错、使能、失能、保存零点指令的 8 字节完全相同。
    if (position == MAX_16BIT && velocity == MAX_12BIT && kp == MAX_12BIT &&
        kd == MAX_12BIT && torque >= 0xFFBU && torque <= 0xFFEU)
    {
        return false;
    }

    out = CanFrame{commandId(), 8U};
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
        !std::isfinite(speed_limit_rad_s) || speed_limit_rad_s < 0.0f)
    {
        return false;
    }

    out = CanFrame{commandId(), 8U};
    writeFloatLE(out.data, position_rad);
    writeFloatLE(out.data + 4, speed_limit_rad_s);
    return true;
}

bool DM4310::makeVelocityFrame(CanFrame& out, float velocity_rad_s) const
{
    if (!validConfig() || config_.mode != Mode::Velocity || !std::isfinite(velocity_rad_s))
    {
        return false;
    }

    out = CanFrame{commandId(), 4U};
    writeFloatLE(out.data, velocity_rad_s);
    return true;
}

bool DM4310::makePositionForceFrame(CanFrame& out, float position_rad,
                                    float speed_limit_rad_s, float current_fraction) const
{
    if (!validConfig() || config_.mode != Mode::PositionForce || !std::isfinite(position_rad) ||
        !inRange(speed_limit_rad_s, 0.0f, 100.0f) || !inRange(current_fraction, 0.0f, 1.0f))
    {
        return false;
    }

    out = CanFrame{commandId(), 8U};
    writeFloatLE(out.data, position_rad);
    const auto speed = static_cast<uint16_t>(
        std::clamp(std::round(speed_limit_rad_s * 100.0f), 0.0f, 10000.0f));
    const auto current = static_cast<uint16_t>(
        std::clamp(std::round(current_fraction * 10000.0f), 0.0f, 10000.0f));
    out.data[4] = static_cast<uint8_t>(speed & 0xFFU);
    out.data[5] = static_cast<uint8_t>(speed >> 8);
    out.data[6] = static_cast<uint8_t>(current & 0xFFU);
    out.data[7] = static_cast<uint8_t>(current >> 8);
    return true;
}

bool DM4310::makeReadParamFrame(CanFrame& out, Reg reg) const
{
    if (!validConfig() || !isKnownRegister(static_cast<uint8_t>(reg)))
    {
        return false;
    }

    out = CanFrame{SERVICE_ID, 8U};
    out.data[0] = static_cast<uint8_t>(config_.motor_id & 0xFFU);
    out.data[1] = static_cast<uint8_t>(config_.motor_id >> 8);
    out.data[2] = CMD_READ_PARAM;
    out.data[3] = static_cast<uint8_t>(reg);
    return true;
}

bool DM4310::makeWriteParamU32Frame(CanFrame& out, Reg reg, uint32_t value) const
{
    if (!validConfig() || !isKnownRegister(static_cast<uint8_t>(reg)) || !isUint32Register(reg))
    {
        return false;
    }

    out = CanFrame{SERVICE_ID, 8U};
    out.data[0] = static_cast<uint8_t>(config_.motor_id & 0xFFU);
    out.data[1] = static_cast<uint8_t>(config_.motor_id >> 8);
    out.data[2] = CMD_WRITE_PARAM;
    out.data[3] = static_cast<uint8_t>(reg);
    writeU32LE(out.data + 4, value);
    return true;
}

bool DM4310::makeWriteParamFloatFrame(CanFrame& out, Reg reg, float value) const
{
    if (!validConfig() || !isKnownRegister(static_cast<uint8_t>(reg)) ||
        isUint32Register(reg) || !std::isfinite(value))
    {
        return false;
    }

    out = CanFrame{SERVICE_ID, 8U};
    out.data[0] = static_cast<uint8_t>(config_.motor_id & 0xFFU);
    out.data[1] = static_cast<uint8_t>(config_.motor_id >> 8);
    out.data[2] = CMD_WRITE_PARAM;
    out.data[3] = static_cast<uint8_t>(reg);
    writeFloatLE(out.data + 4, value);
    return true;
}

bool DM4310::makeWriteModeFrame(CanFrame& out, Mode target_mode) const
{
    if (!isValidMode(target_mode))
    {
        return false;
    }
    return makeWriteParamU32Frame(out, Reg::CtrlMode, static_cast<uint32_t>(modeCode(target_mode)));
}

bool DM4310::makeSaveParamFrame(CanFrame& out) const
{
    if (!validConfig())
    {
        return false;
    }

    out = CanFrame{SERVICE_ID, 8U};
    out.data[0] = static_cast<uint8_t>(config_.motor_id & 0xFFU);
    out.data[1] = static_cast<uint8_t>(config_.motor_id >> 8);
    out.data[2] = CMD_SAVE_PARAM;
    out.data[3] = 0x01U;
    return true;
}

bool DM4310::isParamReplyFrame(const CanFrame& frame) const
{
    if (!validConfig() || frame.is_extended || frame.dlc != 8U)
    {
        return false;
    }
    if (frame.id != feedbackId() && frame.id != SERVICE_ID)
    {
        return false;
    }

    const uint16_t reply_id = static_cast<uint16_t>(
        static_cast<uint16_t>(frame.data[0]) | (static_cast<uint16_t>(frame.data[1]) << 8));
    if (reply_id != config_.motor_id)
    {
        return false;
    }

    const uint8_t cmd = frame.data[2];
    if (cmd != CMD_READ_PARAM && cmd != CMD_WRITE_PARAM && cmd != CMD_SAVE_PARAM)
    {
        return false;
    }

    return isKnownRegister(frame.data[3]);
}

bool DM4310::parseParamReplyFrame(const CanFrame& frame, ParamReply& out) const
{
    if (!isParamReplyFrame(frame))
    {
        return false;
    }

    const Reg reg = static_cast<Reg>(frame.data[3]);
    out = ParamReply{
        .motor_id = config_.motor_id,
        .reg = reg,
        .command = frame.data[2],
        .raw = readU32LE(frame.data + 4),
        .is_float = !isUint32Register(reg)
    };
    return true;
}

bool DM4310::parseFeedbackFrame(const CanFrame& frame)
{
    if (!validConfig() || frame.is_extended || frame.id != feedbackId() || frame.dlc != 8U ||
        isParamReplyFrame(frame) || (frame.data[0] & 0x0FU) != (config_.motor_id & 0x0FU))
    {
        return false;
    }

    const auto* data = frame.data;
    const uint16_t position = static_cast<uint16_t>((data[1] << 8) | data[2]);
    const uint16_t velocity = static_cast<uint16_t>((data[3] << 4) | (data[4] >> 4));
    const uint16_t torque = static_cast<uint16_t>(((data[4] & 0x0FU) << 8) | data[5]);
    feedback_.status = data[0] >> 4;
    feedback_.position_rad = decodeSigned(position, config_.p_max_rad, MAX_16BIT);
    feedback_.velocity_rad_s = decodeSigned(velocity, config_.v_max_rad_s, MAX_12BIT);
    feedback_.torque_nm = decodeSigned(torque, config_.t_max_nm, MAX_12BIT);
    feedback_.mos_temperature_c = data[6];
    feedback_.rotor_temperature_c = data[7];
    return true;
}
