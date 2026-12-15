#pragma once

#include <atomic>
#include <cstdint>

#include "stm32f4xx_hal.h"
#include "FreeRTOS.h"
#include "queue.h"

class BspUart
{
public:
    static constexpr uint16_t RX_SIZE = 32;
    static constexpr uint16_t QUEUE_LENGTH = 4;

    enum Event : uint32_t
    {
        TxComplete = 1U << 0,
        Error      = 1U << 1
    };

    // 回调运行在中断上下文。
    // error_code 仅在 Error 事件中有效。
    using EventCallback = void (*)(
        void* context,
        Event event,
        uint32_t error_code
    );

    struct RxData
    {
        uint8_t data[RX_SIZE];
        uint16_t length;

        // 接收事件处理时刻，使用 HAL_GetTick() 的毫秒时基。
        uint32_t received_at_ms;
    };

    explicit BspUart(UART_HandleTypeDef* huart)
        : huart_(huart)
    {
    }

    bool startReceive();
        // 阻塞发送，仅在任务中调用。
    // timeout_ms 使用毫秒，不是 FreeRTOS tick。
    bool transmit(
        const uint8_t* data,
        uint16_t length,
        uint32_t timeout_ms
    );
    // DMA 异步发送：忙时直接返回 false，不排队。
    // 发送结束前，调用者必须保持 data 有效且内容不变。
    bool transmitDma(const uint8_t* data, uint16_t length);

    // true 表示当前不能开始新的发送。
    bool txBusy() const;

    // wait_ticks 为 0 时不等待。
    bool receive(RxData& data, TickType_t wait_ticks = 0);

    // 单消费任务在提交本批数据前检查。若发生断流，丢弃队列积压，调用方须同时丢弃本批。
    [[nodiscard]] bool discardIfRxInterrupted();

    // 由接收回调调用；length 为 0 时标记断流并恢复接收，不入队。
    void onReceiveFromISR(uint16_t length);
    // 仅供 HAL/BSP 中断处理调用，上层通过 subscribe 注册。
    void dispatchFromISR(Event event, uint32_t error_code = 0);
    void onErrorFromISR();

    // 只在初始化期间注册，开启收发后不再修改订阅表。
    // context 指向的对象必须在订阅有效期间一直存在。
    bool subscribe(
        uint32_t event_mask,
        EventCallback callback,
        void* context
    );

private:
    bool startDma();

    UART_HandleTypeDef* huart_;

    // DMA 直接写入这个结构体的数据区。
    RxData rx_data_{};

    QueueHandle_t rx_queue_ = nullptr;
    StaticQueue_t queue_control_{};
    uint8_t queue_storage_[QUEUE_LENGTH * sizeof(RxData)]{};
    static_assert(std::atomic<bool>::is_always_lock_free);
    std::atomic<bool> rx_interrupted_{false};

    struct Subscriber
    {
        uint32_t event_mask;
        EventCallback callback;
        void* context;
    };

    static constexpr uint8_t MAX_SUBSCRIBERS = 4;

    Subscriber subscribers_[MAX_SUBSCRIBERS]{};
    uint8_t subscriber_count_ = 0;

};

BspUart& uart1();
BspUart& uart3();
BspUart& uart6();
