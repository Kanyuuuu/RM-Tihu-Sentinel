#include "./GM6020.hpp"



bool GM6020::packCommand(CanFrame& frame) const
{
    if (id_ < 1 || id_ > 7) {
        return false;
    }

    if (frame.is_extended ||
        frame.id != commandId() ||
        frame.dlc != 8) {
        return false;
    }

    // 1～4号占第0～3组，5～7号占另一帧的第0～2组。
    const uint8_t offset = ((id_ - 1) % 4) * 2;

    const uint16_t value =
        static_cast<uint16_t>(target_current_);

    // 只修改自己的两个字节。
    frame.data[offset] =
        static_cast<uint8_t>(value >> 8);
    frame.data[offset + 1] =
        static_cast<uint8_t>(value & 0xFF);

    return true;
}

bool GM6020::onFrame(const CanFrame& frame)
{
    if (id_ < 1 || id_ > 7) {
        return false;
    }

    if (frame.is_extended ||
        frame.id != 0x204u + id_ ||
        frame.dlc != 8) {
        return false;
    }

    const uint8_t* data = frame.data;

    feedback_.angle_raw =
        static_cast<uint16_t>((data[0] << 8) | data[1]);

    feedback_.speed_rpm =
        static_cast<int16_t>((data[2] << 8) | data[3]);

    feedback_.current_raw =
        static_cast<int16_t>((data[4] << 8) | data[5]);

    feedback_.temperature = data[6];

    return true;
}

