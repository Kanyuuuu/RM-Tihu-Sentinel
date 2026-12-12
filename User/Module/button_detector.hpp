#pragma once

#include <cstdint>

enum class ButtonEvent : uint8_t
{
    None = 0,
    ShortPress,  // 消抖后松手触发（按住时长 < long_press_ms）
    LongPress    // 持续按住达到 long_press_ms 时立刻触发一次，松手不重复触发短按
};

// 纯逻辑按键事件检测器（周期采样消抖 + 短按/长按识别，无 HAL 依赖）。
class ButtonDetector
{
public:
    explicit ButtonDetector(uint32_t debounce_ms = 40U, uint32_t long_press_ms = 1000U);

    // 每周期传入当前原始按下状态与毫秒时间戳，返回本拍产生的一次性语义事件。
    ButtonEvent update(bool raw_pressed, uint32_t now_ms);

    bool isPressed() const { return stable_pressed_; }
    void reset();

private:
    uint32_t debounce_ms_ = 40U;
    uint32_t long_press_ms_ = 1000U;

    bool initialized_ = false;
    bool stable_pressed_ = false;
    bool raw_candidate_ = false;
    bool long_press_emitted_ = false;
    uint32_t candidate_since_ms_ = 0U;
    uint32_t press_start_ms_ = 0U;
};
