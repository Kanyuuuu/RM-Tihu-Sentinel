#pragma once

#include <cstdint>
#include <type_traits>

#include "stm32f4xx_hal.h"
#include "FreeRTOS.h"
#include "task.h"

namespace platform
{
// 与中断共享极短临界区时使用（操作 PRIMASK），离开作用域自动恢复原中断状态。
class IrqGuard
{
public:
    IrqGuard() noexcept : saved_primask_(__get_PRIMASK())
    {
        __disable_irq();
    }

    ~IrqGuard() noexcept
    {
        __set_PRIMASK(saved_primask_);
    }

    IrqGuard(const IrqGuard&) = delete;
    IrqGuard& operator=(const IrqGuard&) = delete;

private:
    uint32_t saved_primask_;
};

// FreeRTOS 任务间临界区守卫（操作 BASEPRI），支持嵌套，离开作用域自动退出。
class CriticalGuard
{
public:
    CriticalGuard() noexcept { taskENTER_CRITICAL(); }
    ~CriticalGuard() noexcept { taskEXIT_CRITICAL(); }

    CriticalGuard(const CriticalGuard&) = delete;
    CriticalGuard& operator=(const CriticalGuard&) = delete;
};

// 跨任务单槽最新值通道：生产者覆盖发布，消费者非阻塞 take（消费）或 peek（偷看）。
// 仅在任务上下文使用；要求 T 可平凡拷贝，保证临界区内只做定长内存拷贝。
template <typename T>
class LatestValue
{
    static_assert(
        std::is_trivially_copyable_v<T>,
        "LatestValue<T> requires a trivially copyable payload"
    );

public:
    void publish(const T& value) noexcept
    {
        CriticalGuard guard;
        value_ = value;
        published_ = true;
        unread_ = true;
    }

    // 有新值时写出到 out、清除待消费标记并返回 true；否则保持 out 不变并返回 false。
    bool take(T& out) noexcept
    {
        CriticalGuard guard;
        if (!unread_)
        {
            return false;
        }
        out = value_;
        unread_ = false;
        return true;
    }

    // 只要发布过值就写出到 out 并返回 true，不受 take() 影响；尚未发布过时返回 false。
    bool peek(T& out) const noexcept
    {
        CriticalGuard guard;
        if (!published_)
        {
            return false;
        }
        out = value_;
        return true;
    }

private:
    T value_{};
    bool published_ = false;
    bool unread_ = false;
};
}  // namespace platform
