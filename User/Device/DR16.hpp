#pragma once

#include <cstdint>

class DR16Receiver {
public:
    // --- 协议相关常量定义  ---
    static constexpr uint16_t CH_VALUE_MIN    = 364;
    static constexpr uint16_t CH_VALUE_OFFSET = 1024;
    static constexpr uint16_t CH_VALUE_MAX    = 1684;

    // 拨杆状态枚举 [cite: 370-375]
    enum SwitchState : uint8_t {
        SW_UP   = 1,
        SW_DOWN = 2,
        SW_MID  = 3,
        SW_UNKNOWN = 0
    };

    // 键盘按键掩码 [cite: 379-387]
    enum KeyMask : uint16_t {
        KEY_W     = (1 << 0),
        KEY_S     = (1 << 1),
        KEY_A     = (1 << 2),
        KEY_D     = (1 << 3),
        KEY_Q     = (1 << 4),
        KEY_E     = (1 << 5),
        KEY_SHIFT = (1 << 6),
        KEY_CTRL  = (1 << 7)
    };

    // 数据帧长度 [cite: 398]
    static constexpr uint8_t FRAME_LENGTH = 18;

    // --- 数据存储结构 [cite: 400-423] ---
    struct RC {
        uint16_t ch0; // 右摇杆左右 [cite: 346]
        uint16_t ch1; // 右摇杆上下
        uint16_t ch2; // 左摇杆左右
        uint16_t ch3; // 左摇杆上下
        uint8_t  s1;  // 左侧拨杆
        uint8_t  s2;  // 右侧拨杆
        uint16_t ch4; // 左上角滚轮（DBUS 字节 16~17，范围 364~1684，中位 1024）
    };

    // 摇杆与滚轮范围为 [-1, 1]，中位为 0，正负方向沿用协议原值。
    struct NormalizedRC {
        float right_x;
        float right_y;
        float left_x;
        float left_y;
        SwitchState s1;
        SwitchState s2;
        float wheel;  // 左上角滚轮归一化值 [-1, 1]，对应 ch4 - 1024
    };

    struct Mouse {
        int16_t x;
        int16_t y;
        int16_t z;
        uint8_t press_l;
        uint8_t press_r;
    };

    struct Keyboard {
        uint16_t v; // 按键值
    };

private:
    RC       rc_data;
    NormalizedRC normalized_rc_data;
    Mouse    mouse_data;
    Keyboard key_data;

public:
    DR16Receiver();

    // 核心解析函数：传入底层收到的 18 字节数组
    // 成功：更新内部状态并返回 true。
    // 失败：保留上一份有效状态，返回 false。
    bool parse(const uint8_t* data, uint16_t length);

    // --- 数据获取接口 (Getters) ---
    const RC& getRC() const { return rc_data; }
    const NormalizedRC& getNormalizedRC() const { return normalized_rc_data; }
    const Mouse& getMouse() const { return mouse_data; }
    const Keyboard& getKeyboard() const { return key_data; }

    // 快捷判断某个按键是否按下
    bool isKeyPressed(KeyMask key) const {
        return (key_data.v & key) != 0;
    }
};
