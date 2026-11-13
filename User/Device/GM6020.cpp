#include "GM6020.hpp"

void GM6020::setVoltageRaw(int16_t voltage)
{
    if (voltage > 25000) voltage = 25000;
    if (voltage < -25000) voltage = -25000;
    target_voltage_ = voltage;
}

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

bool GM6020::writeCommandTo(CanFrame& frame) const
{
    if (id_ < 1 || id_ > 7 ||
        frame.is_extended || frame.dlc != 8)
    {
        return false;
    }

    int16_t output = 0;

    if (frame.id == commandId(ControlMode::Current))
    {
        output = target_current_;
    }
    else if (frame.id == commandId(ControlMode::Voltage))
    {
        output = target_voltage_;
    }
    else
    {
        // 帧不属于本电机的控制组，保持原帧不变。
        return false;
    }

    const uint8_t offset = ((id_ - 1) % 4) * 2;
    const uint16_t value = static_cast<uint16_t>(output);

    // 只修改本电机的两个字节。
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

