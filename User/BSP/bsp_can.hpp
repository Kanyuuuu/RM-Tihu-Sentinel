#pragma once

#include <cstdint>
#include <atomic>
#include "stm32f4xx_hal.h"

class BspCan
{
public:
    static void init_filter();
    explicit BspCan(CAN_HandleTypeDef* hcan);

    bool start();

    bool write(const uint8_t* data, uint16_t length, uint32_t timeout = 100);

    bool readByte(uint8_t& byte);

private:
    static constexpr uint32_t RX_SIZE = 128;
    CAN_HandleTypeDef hcan_;

    std::atomic<uint32_t> head_{0};
    std::atomic<uint32_t> tail_{0};
};
