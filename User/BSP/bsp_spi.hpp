#pragma once

#include <cstdint>
#include "stm32f4xx_hal.h"

class SpiDevice
{
public:
    // spi：SPI 外设句柄
    // cs_port：片选 GPIO 端口
    // cs_pin：片选 GPIO 引脚
    SpiDevice(SPI_HandleTypeDef& spi,
              GPIO_TypeDef* cs_port,
              uint16_t cs_pin);

    // 一次完整的 SPI 事务。
    // tx：发送缓冲区
    // rx：接收缓冲区
    // length：收发的字节数
    // timeout_ms：超时时间，单位 ms
    HAL_StatusTypeDef transfer(const uint8_t* tx,
                               uint8_t* rx,
                               uint16_t length,
                               uint32_t timeout_ms);
    // 将片选设置为未选中状态。
    // 需要在 GPIO 初始化完成后调用。
    void deselect();

private:
    SPI_HandleTypeDef& spi_;
    GPIO_TypeDef* cs_port_;
    uint16_t cs_pin_;
        // 将片选设置为选中状态。
    // 需要在 GPIO 初始化完成后调用。
    void select();
};


extern SpiDevice accel_spi;
extern SpiDevice gyro_spi;


