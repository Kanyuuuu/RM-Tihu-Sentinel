#pragma once

#include <cstring>
#include <cstdint>
#include <atomic>
#include "stm32f4xx_hal.h"


struct CanFrame {
    uint32_t id;
    uint8_t  data[8];
    uint8_t  dlc;
    bool     is_extended = false;

        // 构造函数
    CanFrame(uint32_t _id = 0, uint8_t _dlc = 8) : id(_id), dlc(_dlc) {
        memset(data, 0, 8);
    }
};

class BspCan
{
public:
    static void init_filter();
    explicit BspCan(CAN_HandleTypeDef* hcan);

    bool start();

    bool sendFrame(const CanFrame& frame, uint32_t timeout = 100);

    bool recvFrame(CanFrame& frame);

    void onRxInterrupt();

private:
    static constexpr uint32_t RX_SIZE = 128;
    CAN_HandleTypeDef* hcan_;

    CanFrame rx_buffer_[RX_SIZE]{};
    std::atomic<uint32_t> head_{0};
    std::atomic<uint32_t> tail_{0};
};

BspCan& can1();
BspCan& can2();
