#include "User/Module/button_detector.hpp"

ButtonDetector::ButtonDetector(uint32_t debounce_ms, uint32_t long_press_ms)
    : debounce_ms_(debounce_ms),
      long_press_ms_(long_press_ms > debounce_ms ? long_press_ms : (debounce_ms + 1U))
{
}

void ButtonDetector::reset()
{
    initialized_ = false;
    stable_pressed_ = false;
    raw_candidate_ = false;
    long_press_emitted_ = false;
    candidate_since_ms_ = 0U;
    press_start_ms_ = 0U;
}

ButtonEvent ButtonDetector::update(bool raw_pressed, uint32_t now_ms)
{
    if (!initialized_)
    {
        initialized_ = true;
        stable_pressed_ = raw_pressed;
        raw_candidate_ = raw_pressed;
        candidate_since_ms_ = now_ms;
        press_start_ms_ = now_ms;
        // 若上电瞬间按键已处于按下态，忽略此次松手避免误触发短按。
        long_press_emitted_ = raw_pressed;
        return ButtonEvent::None;
    }

    ButtonEvent event = ButtonEvent::None;

    if (raw_pressed != stable_pressed_)
    {
        if (raw_pressed != raw_candidate_)
        {
            raw_candidate_ = raw_pressed;
            candidate_since_ms_ = now_ms;
        }
        else if (now_ms - candidate_since_ms_ >= debounce_ms_)
        {
            stable_pressed_ = raw_pressed;
            if (stable_pressed_)
            {
                press_start_ms_ = now_ms;
                long_press_emitted_ = false;
            }
            else if (!long_press_emitted_)
            {
                event = ButtonEvent::ShortPress;
            }
        }
    }
    else
    {
        raw_candidate_ = stable_pressed_;
        candidate_since_ms_ = now_ms;
    }

    if (stable_pressed_ && !long_press_emitted_ &&
        (now_ms - press_start_ms_ >= long_press_ms_))
    {
        long_press_emitted_ = true;
        event = ButtonEvent::LongPress;
    }

    return event;
}
