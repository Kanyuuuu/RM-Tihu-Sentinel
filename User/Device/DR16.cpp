#include "User/Device/DR16.hpp"

namespace
{
bool channelValid(uint16_t value)
{
    return value >= DR16Receiver::CH_VALUE_MIN &&
           value <= DR16Receiver::CH_VALUE_MAX;
}

float normalizeChannel(uint16_t value)
{
    constexpr float center = DR16Receiver::CH_VALUE_OFFSET;
    constexpr float span = DR16Receiver::CH_VALUE_MAX - center;
    return (value - center) / span;
}

bool switchValid(uint8_t value)
{
    return value == DR16Receiver::SW_UP ||
           value == DR16Receiver::SW_MID ||
           value == DR16Receiver::SW_DOWN;
}

// 从两个字节读取小端 16 位数。
uint16_t readUint16LE(const uint8_t* data)
{
    return static_cast<uint16_t>(
        static_cast<uint16_t>(data[0]) |
        (static_cast<uint16_t>(data[1]) << 8)
    );
}
}

DR16Receiver::DR16Receiver()
    : rc_data{
          CH_VALUE_OFFSET,
          CH_VALUE_OFFSET,
          CH_VALUE_OFFSET,
          CH_VALUE_OFFSET,
          SW_UNKNOWN,
          SW_UNKNOWN,
          CH_VALUE_OFFSET
      },
      normalized_rc_data{},
      mouse_data{},
      key_data{}
{
}

bool DR16Receiver::parse(const uint8_t* data, uint16_t length)
{
    if (data == nullptr || length != FRAME_LENGTH)
    {
        return false;
    }

    // 先解析到局部变量，避免坏帧污染当前有效状态。
    RC next_rc{};
    Mouse next_mouse{};
    Keyboard next_key{};

    next_rc.ch0 =
        (uint32_t(data[0]) | (uint32_t(data[1]) << 8)) & 0x07FFU;

    next_rc.ch1 =
        ((uint32_t(data[1]) >> 3) | (uint32_t(data[2]) << 5)) & 0x07FFU;

    next_rc.ch2 =
        ((uint32_t(data[2]) >> 6) |
         (uint32_t(data[3]) << 2) |
         (uint32_t(data[4]) << 10)) & 0x07FFU;

    next_rc.ch3 =
        ((uint32_t(data[4]) >> 1) | (uint32_t(data[5]) << 7)) & 0x07FFU;

    next_rc.s1 = (data[5] >> 6) & 0x03U;
    next_rc.s2 = (data[5] >> 4) & 0x03U;

    if (!channelValid(next_rc.ch0) ||
        !channelValid(next_rc.ch1) ||
        !channelValid(next_rc.ch2) ||
        !channelValid(next_rc.ch3) ||
        !switchValid(next_rc.s1) ||
        !switchValid(next_rc.s2))
    {
        return false;
    }

    next_mouse.x = static_cast<int16_t>(readUint16LE(data + 6));
    next_mouse.y = static_cast<int16_t>(readUint16LE(data + 8));
    next_mouse.z = static_cast<int16_t>(readUint16LE(data + 10));
    next_mouse.press_l = data[12];
    next_mouse.press_r = data[13];

    if (next_mouse.press_l > 1U || next_mouse.press_r > 1U)
    {
        return false;
    }

    next_key.v = readUint16LE(data + 14);

    // DBUS 最后两字节为 DT7 左上角滚轮 ch4；兼容旧版全 0 保留帧，非零时校验合法范围。
    const uint16_t raw_ch4 = readUint16LE(data + 16);
    if (raw_ch4 != 0U && !channelValid(raw_ch4))
    {
        return false;
    }
    next_rc.ch4 = (raw_ch4 == 0U) ? CH_VALUE_OFFSET : raw_ch4;

    // 全部检查通过，提交这一帧。
    rc_data = next_rc;
    normalized_rc_data = {
        normalizeChannel(next_rc.ch0),
        normalizeChannel(next_rc.ch1),
        normalizeChannel(next_rc.ch2),
        normalizeChannel(next_rc.ch3),
        static_cast<SwitchState>(next_rc.s1),
        static_cast<SwitchState>(next_rc.s2),
        normalizeChannel(next_rc.ch4)
    };
    mouse_data = next_mouse;
    key_data = next_key;

    return true;
}
