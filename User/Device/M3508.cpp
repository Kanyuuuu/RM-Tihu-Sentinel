#include "M3508.hpp"

#include <algorithm>

CanFrame M3508::newFrame() const
{
    return CanFrame{commandId(), 8};
}

bool M3508::writeCurrentTo(CanFrame& frame, int16_t current_raw) const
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
    const uint16_t value =
        static_cast<uint16_t>(std::clamp<int16_t>(current_raw, -16384, 16384));

    // 只修改本电机的两个字节，保留同组其他电机的指令。
    frame.data[offset] =
        static_cast<uint8_t>(value >> 8);

    frame.data[offset + 1] =
        static_cast<uint8_t>(value & 0xFF);

    return true;
}

bool M3508::parseFeedbackFrame(const CanFrame& frame)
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

    // data[7] 是保留字节，不作为错误码解析。
    return true;
}
