#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <span>

#include "FreeRTOS.h"
#include "queue.h"

class BspUsbVcp
{
public:
    static constexpr std::size_t RX_PACKET_SIZE = 64U;
    static constexpr std::size_t TX_BUFFER_SIZE = 64U;
    static constexpr UBaseType_t QUEUE_LENGTH = 8U;

    struct RxPacket
    {
        uint8_t data[RX_PACKET_SIZE];
        uint16_t length;
        uint32_t received_at_ms;
    };

    BspUsbVcp() = default;

    // 初始化静态接收队列并允许 USB 接收中断入队（零堆分配）。
    bool startReceive();

    // 非阻塞或超时读取一包 USB VCP 接收数据。
    bool receive(RxPacket& out, TickType_t wait_ticks = 0);

    // 单消费任务调用：若发生队列溢出断流，清空积压并返回 true。
    [[nodiscard]] bool discardIfRxInterrupted();

    // USB 设备已完成枚举且 CDC 类句柄有效时返回 true。
    bool isConfigured() const;

    // 单任务非阻塞发送：设备未就绪、忙或长度越界时直接返回 false。
    bool tryTransmit(std::span<const uint8_t> data);

    uint32_t rxOverflowCount() const;
    uint32_t rxBytesCount() const;

    // 仅供 USB CDC 接收回调（OTG_FS 中断上下文）调用。
    void onReceiveFromISR(const uint8_t* data, uint32_t length);

private:
    static_assert(std::atomic<bool>::is_always_lock_free);
    static_assert(std::atomic<uint32_t>::is_always_lock_free);

    QueueHandle_t rx_queue_ = nullptr;
    StaticQueue_t queue_control_{};
    uint8_t queue_storage_[QUEUE_LENGTH * sizeof(RxPacket)]{};

    // ISR 与 TX 均使用静态成员缓冲，避免占用中断栈或悬空任务栈指针。
    RxPacket isr_rx_packet_{};
    uint8_t tx_buf_[TX_BUFFER_SIZE]{};

    std::atomic<bool> rx_ready_{false};
    std::atomic<bool> rx_interrupted_{false};
    std::atomic<uint32_t> rx_overflow_count_{0U};
    std::atomic<uint32_t> rx_bytes_count_{0U};
};

BspUsbVcp& usbVcp();
