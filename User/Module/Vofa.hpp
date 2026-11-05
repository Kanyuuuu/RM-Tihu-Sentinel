#pragma once
#include "stm32f4xx_hal.h"
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>

template<std::size_t ChannelCount>
class VofaTx
{
    static_assert(ChannelCount > 0U, "ChannelCount must greater than zero");
    static_assert(sizeof(float) == 4U, "JustFloat requires 32-bit floats");
    static_assert(ChannelCount <= (0xFFFFU - 4U) / sizeof(float),
                  "VOFA frame exceeds the HAL UART transfer size");
    static_assert(std::atomic<bool>::is_always_lock_free,
                  "The UART callback requires lock-free busy state access");
public:
    VofaTx()
    {
        // VOFA+ 浮点协议固定帧尾 0x00 0x00 0x80 0x7F
        frame_.tail[0] = 0x00U;
        frame_.tail[1] = 0x00U;
        frame_.tail[2] = 0x80U;
        frame_.tail[3] = 0x7FU;
    }

    // 初始化时绑定专用发送串口；发送中不要更换句柄。
    void link(UART_HandleTypeDef* huart)
    {
        huart_ = huart;
    }

    // set、set_all、try_send 由同一个任务调用。
    // DMA 发送期间可以更新 shadow_，不会改动正在发送的 frame_。
    void set(std::size_t idx, float val)
    {
        if (idx < ChannelCount)
        {
            shadow_[idx] = val;
        }
    }

    // 批量填充全部通道
    void set_all(const float buf[ChannelCount])
    {
        if (buf != nullptr)
        {
            std::memcpy(shadow_, buf, sizeof(shadow_));
        }
    }

    // ===== 在 HAL_UART_TxCpltCallback 中断内调用 =====
    void on_tx_complete()
    {
        tx_busy_.store(false);
    }

    // 由任务控制发送周期；忙时立即返回 false，不等待 DMA。
    bool try_send()
    {
        if (huart_ == nullptr || tx_busy_.exchange(true))
        {
            return false;
        }

        // 先取得发送缓冲区所有权，再复制完整快照。
        std::memcpy(frame_.data, shadow_, sizeof(shadow_));

        if (HAL_UART_Transmit_DMA(huart_,
            reinterpret_cast<uint8_t*>(&frame_),
            static_cast<uint16_t>(sizeof(frame_))) != HAL_OK)
        {
            tx_busy_.store(false);
            return false;
        }
        return true;
    }

    bool is_busy() const
    {
        return tx_busy_.load();
    }

private:
    // 严格打包，禁止编译器插入对齐padding
    struct __attribute__((packed)) VofaFrame
    {
        float data[ChannelCount];
        uint8_t tail[4];
    };
    static_assert(sizeof(VofaFrame) == sizeof(float) * ChannelCount + 4U,
                  "JustFloat frame must not contain padding");

    UART_HandleTypeDef* huart_ = nullptr;
    VofaFrame frame_{};

    float shadow_[ChannelCount]{};
    std::atomic<bool> tx_busy_{false};
};


#define Channelnum 10

extern VofaTx<Channelnum> vofa;

