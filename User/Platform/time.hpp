#pragma once

#include <cstdint>

#include "stm32f4xx_hal.h"
#include "FreeRTOS.h"
#include "task.h"
#include "tim.h"

namespace platform
{
inline constexpr uint32_t HIGH_RES_TICK_HZ = TIM2_COUNTER_HZ;

inline uint32_t nowMs() noexcept
{
    return HAL_GetTick();
}

// 调度器运行中让出 CPU，调度器未启动时回退 HAL_Delay。
inline void delayMs(uint32_t ms) noexcept
{
    if (ms == 0U)
    {
        return;
    }
    if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING)
    {
        // +1 tick 补偿当前不完整节拍，保证至少等待 ms 毫秒（与 HAL_Delay 下界语义一致）。
        vTaskDelay(pdMS_TO_TICKS(ms) + 1);
    }
    else
    {
        HAL_Delay(ms);
    }
}

inline uint32_t highResTick() noexcept
{
    return __HAL_TIM_GET_COUNTER(&htim2);
}

constexpr float ticksToSeconds(uint32_t ticks) noexcept
{
    return static_cast<float>(ticks) / static_cast<float>(HIGH_RES_TICK_HZ);
}

// 测量闭环间隔（秒）。首次调用或间隔达到超时阈值时返回 0.0f。
class DeltaTimer
{
public:
    explicit constexpr DeltaTimer(uint32_t timeout_ms) noexcept
        : timeout_ticks_(timeout_ms * (HIGH_RES_TICK_HZ / 1000U))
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

        return ticksToSeconds(elapsed_ticks);
    }

    float step() noexcept
    {
        return step(highResTick());
    }

    void reset() noexcept
    {
        ready_ = false;
    }

private:
    uint32_t timeout_ticks_;
    uint32_t last_tick_ = 0;
    bool ready_ = false;
};
}  // namespace platform
