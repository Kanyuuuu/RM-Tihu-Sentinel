#include "User/BSP/bsp_uart.hpp"
#include "User/Platform/sync.hpp"

#include "usart.h"

namespace
{
// 构造时只保存句柄，不操作硬件。
// 实例在进入 main 前建立，避免首次在中断中构造。
BspUart uart1_instance{&huart1};
BspUart uart3_instance{&huart3};
BspUart uart6_instance{&huart6};

BspUart* findUart(UART_HandleTypeDef* huart)
{
    if (huart == &huart1)
    {
        return &uart1_instance;
    }

    if (huart == &huart3)
    {
        return &uart3_instance;
    }

    if (huart == &huart6)
    {
        return &uart6_instance;
    }

    return nullptr;
}
}

BspUart& uart1()
{
    return uart1_instance;
}

BspUart& uart3()
{
    return uart3_instance;
}

BspUart& uart6()
{
    return uart6_instance;
}

bool BspUart::startDma()
{
    if (HAL_UARTEx_ReceiveToIdle_DMA(
            huart_,
            rx_data_.data,
            RX_SIZE) != HAL_OK)
    {
        return false;
    }

    // 不使用半传输事件。
    __HAL_DMA_DISABLE_IT(huart_->hdmarx, DMA_IT_HT);

    return true;
}

bool BspUart::transmit(
    const uint8_t* data,
    uint16_t length,
    uint32_t timeout_ms)
{
    if (huart_ == nullptr ||
        data == nullptr ||
        length == 0 ||
        (huart_->Init.Mode & UART_MODE_TX) == 0)
    {
        return false;
    }

    return HAL_UART_Transmit(
        huart_,
        data,
        length,
        timeout_ms
    ) == HAL_OK;
}

bool BspUart::txBusy() const
{
    if (huart_ == nullptr)
    {
        return true;
    }

    if (huart_->gState != HAL_UART_STATE_READY)
    {
        return true;
    }

    return huart_->hdmatx != nullptr &&
           huart_->hdmatx->State == HAL_DMA_STATE_BUSY;
}

bool BspUart::transmitDma(
    const uint8_t* data,
    uint16_t length)
{
    if (huart_ == nullptr ||
        huart_->hdmatx == nullptr ||
        data == nullptr ||
        length == 0 ||
        (huart_->Init.Mode & UART_MODE_TX) == 0 ||
        huart_->hdmatx->Init.Mode != DMA_NORMAL)
    {
        return false;
    }

    // 此接口按字节发送，不处理无校验的 9 位数据模式。
    if (huart_->Init.WordLength == UART_WORDLENGTH_9B &&
        huart_->Init.Parity == UART_PARITY_NONE)
    {
        return false;
    }

    if (huart_->hdmatx->Init.MemDataAlignment != DMA_MDATAALIGN_BYTE ||
        huart_->hdmatx->Init.PeriphDataAlignment != DMA_PDATAALIGN_BYTE)
    {
        return false;
    }

    // 只保护短暂的启动过程，不等待发送完成。
    platform::CriticalGuard guard;

    return !txBusy() &&
           HAL_UART_Transmit_DMA(huart_, data, length) == HAL_OK;
}

bool BspUart::startReceive()
{
    // 没配置 RX DMA，或者使用了其他 DMA 模式，不启动。
    if (huart_ == nullptr ||
        huart_->hdmarx == nullptr ||
        (huart_->Init.Mode & UART_MODE_RX) == 0 ||
        huart_->hdmarx->Init.Mode != DMA_NORMAL)
    {
        return false;
    }

    if (rx_queue_ == nullptr)
    {
        rx_queue_ = xQueueCreateStatic(
            QUEUE_LENGTH,
            sizeof(RxData),
            queue_storage_,
            &queue_control_
        );

        configASSERT(rx_queue_ != nullptr);
    }

    platform::CriticalGuard guard;

    if (huart_->RxState == HAL_UART_STATE_BUSY_RX)
    {
        return true;
    }
    if (huart_->RxState == HAL_UART_STATE_READY &&
        huart_->hdmarx->State == HAL_DMA_STATE_READY)
    {
        return startDma();
    }

    return false;
}

bool BspUart::receive(RxData& data, TickType_t wait_ticks)
{
    if (rx_queue_ == nullptr)
    {
        return false;
    }

    // 如果上一次启动失败，在任务中重试。
    // 同时检查 DMA，避免它尚在错误中止过程中。
    {
        platform::CriticalGuard guard;

        if (huart_->RxState == HAL_UART_STATE_READY &&
            huart_->hdmarx->State == HAL_DMA_STATE_READY &&
            !startDma())
        {
            rx_interrupted_.store(true, std::memory_order_release);
        }
    }

    return xQueueReceive(
        rx_queue_,
        &data,
        wait_ticks
    ) == pdPASS;
}

bool BspUart::discardIfRxInterrupted()
{
    if (!rx_interrupted_.exchange(false, std::memory_order_acq_rel))
        return false;

    // 仅在任务上下文清队列。交换之后再次发生的丢帧会留到下次检查。
    if (rx_queue_ != nullptr)
        xQueueReset(rx_queue_);
    return true;
}

void BspUart::onReceiveFromISR(uint16_t length)
{
    if (rx_queue_ == nullptr)
    {
        return;
    }
    // length == 0 来自错误回调，不按接收事件过滤。
    if (length != 0 &&
        HAL_UARTEx_GetRxEventType(huart_) == HAL_UART_RXEVENT_HT)
    {
        return;
    }
    BaseType_t task_woken = pdFALSE;

    bool queued = false;
    if (length > 0 && length <= RX_SIZE)
    {
        rx_data_.received_at_ms = HAL_GetTick();
        rx_data_.length = length;

        queued = xQueueSendFromISR(rx_queue_, &rx_data_, &task_woken) == pdPASS;
    }

    // 队列满、UART 接收错误或 DMA 重启失败均标记断流。重启失败由任务在 receive() 中重试。
    if (!startDma() || !queued)
        rx_interrupted_.store(true, std::memory_order_release);

    portYIELD_FROM_ISR(task_woken);
}


bool BspUart::subscribe(
    uint32_t event_mask,
    EventCallback callback,
    void* context)
{
    constexpr uint32_t supported_events = TxComplete | Error;

    if (callback == nullptr ||
        event_mask == 0 ||
        (event_mask & ~supported_events) != 0)
    {
        return false;
    }

    // 同一个对象、同一个函数不要重复注册。
    // 如需多个事件，一次传入组合掩码。
    for (uint8_t i = 0; i < subscriber_count_; ++i)
    {
        if (subscribers_[i].callback == callback &&
            subscribers_[i].context == context)
        {
            return false;
        }
    }

    if (subscriber_count_ >= MAX_SUBSCRIBERS)
    {
        return false;
    }

    subscribers_[subscriber_count_] = {
        event_mask,
        callback,
        context
    };

    ++subscriber_count_;

    return true;
}

void BspUart::dispatchFromISR(
    Event event,
    uint32_t error_code)
{
    const uint32_t event_bit = static_cast<uint32_t>(event);

    for (uint8_t i = 0; i < subscriber_count_; ++i)
    {
        const auto& subscriber = subscribers_[i];

        if ((subscriber.event_mask & event_bit) != 0)
        {
            subscriber.callback(
                subscriber.context,
                event,
                error_code
            );
        }
    }
}

void BspUart::onErrorFromISR()
{
    // 必须先保存：重新启动接收可能会清除 HAL 错误码。
    const uint32_t error_code = huart_->ErrorCode;

    // 保留现有接收恢复逻辑，不提交错误数据。
    // 未开启接收时，该函数直接返回。
    onReceiveFromISR(0);

    // 即使未开启接收，发送模块也能收到错误通知。
    dispatchFromISR(Error, error_code);
}

extern "C" void HAL_UARTEx_RxEventCallback(
    UART_HandleTypeDef* huart,
    uint16_t size)
{
    if (auto* uart = findUart(huart))
    {
        uart->onReceiveFromISR(size);
    }
}

extern "C" void HAL_UART_TxCpltCallback(
    UART_HandleTypeDef* huart)
{
    if (auto* uart = findUart(huart))
    {
        uart->dispatchFromISR(BspUart::TxComplete);
    }
}

extern "C" void HAL_UART_ErrorCallback(
    UART_HandleTypeDef* huart)
{
    if (auto* uart = findUart(huart))
    {
        uart->onErrorFromISR();
    }
}
