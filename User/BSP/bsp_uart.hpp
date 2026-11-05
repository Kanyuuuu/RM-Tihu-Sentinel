#pragma once

#include <cstdint>
#include <atomic>
#include "stm32f4xx_hal.h"


class BspUart
{
public:
    explicit BspUart(UART_HandleTypeDef* huart);

    bool start();

    bool write(const uint8_t* data, uint16_t length, uint32_t timeout = 100);

    bool readByte(uint8_t& byte);

private:
    static constexpr uint32_t RX_SIZE = 128;
    UART_HandleTypeDef huart_;
    uint8_t rx_byte_ = 0;
    uint8_t rx_buffer_[RX_SIZE] = {};

    std::atomic<uint32_t> head_{0};
    std::atomic<uint32_t> tail_{0};
};

BspUart& uart1();
BspUart& uart3();
BspUart& uart6();
