#include "bsp_spi.hpp"
#include "spi.h"


SpiDevice::SpiDevice(SPI_HandleTypeDef& spi,
                     GPIO_TypeDef* cs_port,
                     uint16_t cs_pin)
    : spi_(spi),
      cs_port_(cs_port),
      cs_pin_(cs_pin)
{
}

void SpiDevice::deselect()
{
    HAL_GPIO_WritePin(cs_port_, cs_pin_, GPIO_PIN_SET);
}

void SpiDevice::select()
{
    HAL_GPIO_WritePin(cs_port_, cs_pin_, GPIO_PIN_RESET);
}

HAL_StatusTypeDef SpiDevice::transfer(const uint8_t* tx,
                                      uint8_t* rx,
                                      uint16_t length,
                                      uint32_t timeout_ms)
{
    if (cs_port_ == nullptr || tx == nullptr || rx == nullptr ||
        length == 0) {
        return HAL_ERROR;
    }

    // 片选有效：开始当前设备的事务。
    select();

    // SPI 同时发送和接收 length 个字节。
    HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(
        &spi_,
        const_cast<uint8_t*>(tx),
        rx,
        length,
        timeout_ms
    );

    deselect();

    return status;
}

SpiDevice accel_spi(hspi1, GPIOA, GPIO_PIN_4);
SpiDevice gyro_spi(hspi1, GPIOB, GPIO_PIN_0);

