#pragma once

#include <cstdint>

#include "stm32f4xx_hal.h"
#include "FreeRTOS.h"
#include "task.h"
#include "tim.h"

#include "User/Platform/delta_timer.hpp"

namespace platform
{
inline constexpr uint32_t HIGH_RES_TICK_HZ = TIM2_COUNTER_HZ;
static_assert(
    HIGH_RES_TICK_HZ == DEFAULT_HIGH_RES_TICK_HZ,
    "TIM2 counter frequency must match DEFAULT_HIGH_RES_TICK_HZ"
);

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

// 绑定硬件 TIM2 的闭环间隔计时器。首次调用或间隔达到超时阈值时返回 0.0f。
class DeltaTimer : public TickDeltaTimer
{
public:
    explicit constexpr DeltaTimer(uint32_t timeout_ms) noexcept
        : TickDeltaTimer(timeout_ms, HIGH_RES_TICK_HZ)
    {
    }

    using TickDeltaTimer::step;

    float step() noexcept
    {
        return TickDeltaTimer::step(highResTick());
    }
};
}  // namespace platform
