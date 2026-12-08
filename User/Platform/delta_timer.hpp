#pragma once

#include <cstdint>

namespace platform
{
// 与 TIM2 实配分频一致的高精度计数器频率（100 kHz）。
inline constexpr uint32_t DEFAULT_HIGH_RES_TICK_HZ = 100000U;

constexpr float ticksToSeconds(
    uint32_t ticks,
    uint32_t tick_hz = DEFAULT_HIGH_RES_TICK_HZ) noexcept
{
    return static_cast<float>(ticks) / static_cast<float>(tick_hz);
}

// 纯算法高精度间隔计时器：首次调用或间隔达到超时阈值时返回 0.0f。
class TickDeltaTimer
{
public:
    explicit constexpr TickDeltaTimer(
        uint32_t timeout_ms,
        uint32_t tick_hz = DEFAULT_HIGH_RES_TICK_HZ) noexcept
        : tick_hz_(tick_hz),
          timeout_ticks_(timeout_ms * (tick_hz / 1000U))
    {
    }

    float step(uint32_t now_tick) noexcept
    {
        const uint32_t elapsed_ticks = now_tick - last_tick_;
        last_tick_ = now_tick;

        if (!ready_)
        {
            ready_ = true;
            return 0.0f;
        }

        if (elapsed_ticks >= timeout_ticks_)
        {
            return 0.0f;
        }

        return ticksToSeconds(elapsed_ticks, tick_hz_);
    }

    void reset() noexcept
    {
        ready_ = false;
    }

private:
    uint32_t tick_hz_;
    uint32_t timeout_ticks_;
    uint32_t last_tick_ = 0;
    bool ready_ = false;
};
}  // namespace platform
