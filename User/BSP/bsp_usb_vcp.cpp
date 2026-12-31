#include "User/BSP/bsp_usb_vcp.hpp"

#include <cstring>

#include "stm32f4xx_hal.h"

extern "C" {
#include "usbd_cdc.h"
#include "usbd_cdc_if.h"
#include "usbd_def.h"

extern USBD_HandleTypeDef hUsbDeviceFS;
}

namespace
{
BspUsbVcp usb_vcp_instance{};
}  // namespace

BspUsbVcp& usbVcp()
{
    return usb_vcp_instance;
}

bool BspUsbVcp::startReceive()
{
    if (rx_queue_ == nullptr)
    {
        rx_queue_ = xQueueCreateStatic(
            QUEUE_LENGTH,
            sizeof(RxPacket),
            queue_storage_,
            &queue_control_
        );
        configASSERT(rx_queue_ != nullptr);
    }

    rx_ready_.store(true, std::memory_order_release);
    return true;
}

bool BspUsbVcp::receive(RxPacket& out, TickType_t wait_ticks)
{
    if (rx_queue_ == nullptr)
    {
        return false;
    }

    return xQueueReceive(rx_queue_, &out, wait_ticks) == pdPASS;
}

bool BspUsbVcp::discardIfRxInterrupted()
{
    if (!rx_interrupted_.exchange(false, std::memory_order_acq_rel))
    {
        return false;
    }

    if (rx_queue_ != nullptr)
    {
        xQueueReset(rx_queue_);
    }
    return true;
}

bool BspUsbVcp::isConfigured() const
{
    return hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED &&
           hUsbDeviceFS.pClassData != nullptr;
}

bool BspUsbVcp::tryTransmit(std::span<const uint8_t> data)
{
    if (data.empty() || data.size() > TX_BUFFER_SIZE || !isConfigured())
    {
        return false;
    }

    auto* hcdc = static_cast<USBD_CDC_HandleTypeDef*>(hUsbDeviceFS.pClassData);
    if (hcdc == nullptr || hcdc->TxState != 0U)
    {
        return false;
    }

    std::memcpy(tx_buf_, data.data(), data.size());
    return CDC_Transmit_FS(tx_buf_, static_cast<uint16_t>(data.size())) == USBD_OK;
}

uint32_t BspUsbVcp::rxOverflowCount() const
{
    return rx_overflow_count_.load(std::memory_order_relaxed);
}

uint32_t BspUsbVcp::rxBytesCount() const
{
    return rx_bytes_count_.load(std::memory_order_relaxed);
}

void BspUsbVcp::onReceiveFromISR(const uint8_t* data, uint32_t length)
{
    if (!rx_ready_.load(std::memory_order_acquire) ||
        rx_queue_ == nullptr ||
        data == nullptr ||
        length == 0U)
    {
        return;
    }

    rx_bytes_count_.fetch_add(length, std::memory_order_relaxed);

    const uint32_t rx_ms = HAL_GetTick();
    BaseType_t task_woken = pdFALSE;
    uint32_t offset = 0U;

    while (offset < length)
    {
        const uint32_t remaining = length - offset;
        const uint16_t chunk = static_cast<uint16_t>(
            remaining > RX_PACKET_SIZE ? RX_PACKET_SIZE : remaining);
        std::memcpy(isr_rx_packet_.data, data + offset, chunk);
        isr_rx_packet_.length = chunk;
        isr_rx_packet_.received_at_ms = rx_ms;

        if (xQueueSendFromISR(rx_queue_, &isr_rx_packet_, &task_woken) != pdPASS)
        {
            rx_interrupted_.store(true, std::memory_order_release);
            rx_overflow_count_.fetch_add(1U, std::memory_order_relaxed);
            break;
        }
        offset += chunk;
    }

    portYIELD_FROM_ISR(task_woken);
}

extern "C" void bspUsbVcpOnRxFromISR(const uint8_t* data, uint32_t length)
{
    usbVcp().onReceiveFromISR(data, length);
}
