#pragma once
#include "User/BSP/bsp_uart.hpp"
#include <cstdint>
#include <cstring>

template<size_t ChannelCount>
class VofaTx
{
    static_assert(ChannelCount > 0U, "ChannelCount must greater than zero");
public:
    VofaTx()
    {
        // VOFA+ 浮点协议固定帧尾 0x00 0x00 0x80 0x7F
        frame_.tail[0] = 0x00U;
        frame_.tail[1] = 0x00U;
        frame_.tail[2] = 0x80U;
        frame_.tail[3] = 0x7FU;
    }

    // 绑定串口句柄
    void link(UART_HandleTypeDef* huart)
    {
        huart_ = huart;
    }

    // 设置单个通道，随时调用，不会丢弃数据
    void set(size_t idx, float val)
    {
        if (idx < ChannelCount)
        {
            shadow_[idx] = val;
        }
    }

    // 批量填充全部通道
    void set_all(const float buf[ChannelCount])
    {
        std::memcpy(shadow_, buf, sizeof(shadow_));
    }

    // ===== 在 HAL_UART_TxCpltCallback 中断内调用 =====
    void on_tx_complete()
    {
        tx_busy_ = false;
        need_swap_ = true;
    }

    // ===== 在 loop 循环内持续调用 =====
    // 检测触发器，满足条件抓取快照并启动DMA发送
    bool try_send()
    {
        if (huart_ == nullptr || tx_busy_)
        {
            return false;
        }

        bool trigger = false;
        __disable_irq();
        if (need_swap_)
        {
            trigger = true;
            need_swap_ = false;
        }
        __enable_irq();

        if (!trigger)
        {
            return false;
        }

        // 抓取影子缓冲区快照（存在理论撕裂风险）
        std::memcpy(frame_.data, shadow_, sizeof(shadow_));

        tx_busy_ = true;
        if (HAL_UART_Transmit_DMA(huart_,
            reinterpret_cast<uint8_t*>(&frame_),
            sizeof(frame_)) != HAL_OK)
        {
            tx_busy_ = false;
            return false;
        }
        return true;
    }

    bool is_busy() const
    {
        return tx_busy_;
    }

private:
    // 严格打包，禁止编译器插入对齐padding
    struct __attribute__((packed)) VofaFrame
    {
        float data[ChannelCount];
        uint8_t tail[4];
    };

    UART_HandleTypeDef* huart_ = nullptr;
    VofaFrame frame_{};

    float shadow_[ChannelCount]{};
    bool tx_busy_ = false;
    volatile bool need_swap_ = false;
};

