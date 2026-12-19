#include "M2006.hpp"

#include <algorithm>

CanFrame M2006::newFrame() const
{
    return CanFrame{commandId(), 8};
}

bool M2006::writeCurrentTo(CanFrame& frame, int16_t current_raw) const
{
    if (!hasValidId()) {
        return false;
    }

    if (frame.is_extended ||
        frame.id != commandId() ||
        frame.dlc != 8) {
        return false;
    }

    const uint8_t offset = ((id_ - 1) % 4) * 2;
    const uint16_t value = static_cast<uint16_t>(
        std::clamp<int16_t>(current_raw, -MAX_CURRENT_RAW, MAX_CURRENT_RAW));

    // 只修改本电机的两个字节，保留同组其他电机的指令。
    frame.data[offset] = static_cast<uint8_t>(value >> 8);
    frame.data[offset + 1] = static_cast<uint8_t>(value & 0xFF);
    return true;
}

bool M2006::parseFeedbackFrame(const CanFrame& frame)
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
    const uint16_t angle_raw = static_cast<uint16_t>((data[0] << 8) | data[1]);
    if (angle_raw >= 8192U) {
        return false;
    }

    feedback_.angle_raw = angle_raw;
    feedback_.speed_rpm = static_cast<int16_t>((data[2] << 8) | data[3]);
    feedback_.current_raw = static_cast<int16_t>((data[4] << 8) | data[5]);

    // C610 无温度传感器，data[6..7] 为保留字节。
    return true;
}
