#include "GM6020.hpp"

#include <algorithm>

uint32_t GM6020::commandId(ControlMode mode) const
{
    return mode == ControlMode::Voltage
        ? (id_ <= 4 ? 0x1FF : 0x2FF)
        : commandId();
}

CanFrame GM6020::newFrame() const
{
    return newFrame(ControlMode::Current);
}

CanFrame GM6020::newFrame(ControlMode mode) const
{
    return CanFrame{commandId(mode), 8};
}

bool GM6020::writeCurrentTo(CanFrame& frame, int16_t current_raw) const
{
    return writeValueTo(frame, ControlMode::Current,
                        std::clamp<int16_t>(current_raw, -16384, 16384));
}

bool GM6020::writeVoltageTo(CanFrame& frame, int16_t voltage_raw) const
{
    return writeValueTo(frame, ControlMode::Voltage,
                        std::clamp<int16_t>(voltage_raw, -25000, 25000));
}

bool GM6020::writeValueTo(CanFrame& frame, ControlMode mode, int16_t value_raw) const
{
    if (!hasValidId() || frame.is_extended ||
        frame.dlc != 8 || frame.id != commandId(mode))
    {
        return false;
    }

    const uint8_t offset = ((id_ - 1) % 4) * 2;
    const uint16_t value = static_cast<uint16_t>(value_raw);

    // 只修改本电机的两个字节。
    frame.data[offset] =
        static_cast<uint8_t>(value >> 8);

    frame.data[offset + 1] =
        static_cast<uint8_t>(value & 0xFF);

    return true;
}

bool GM6020::parseFeedbackFrame(const CanFrame& frame)
{
    if (!hasValidId()) {
        return false;
    }

    if (frame.is_extended ||
        frame.id != feedbackId() ||
        frame.dlc != 8) {
        return false;
    }

    const uint8_t* data = frame.data;
    const uint16_t angle_raw =
        static_cast<uint16_t>((data[0] << 8) | data[1]);
    if (angle_raw >= 8192U) {
        return false;
    }

    feedback_.angle_raw = angle_raw;

    feedback_.speed_rpm =
        static_cast<int16_t>((data[2] << 8) | data[3]);

    feedback_.current_raw =
        static_cast<int16_t>((data[4] << 8) | data[5]);

    feedback_.temperature = data[6];

    return true;
}

