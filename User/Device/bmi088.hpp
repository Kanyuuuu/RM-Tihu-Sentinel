#pragma once

#include <cstdint>
#include "User/BSP/bsp_spi.hpp"
#include "User/Device/imu_sensor.hpp"

class BMI088 : public ImuSensor
{
public:
    using ImuSensor::MotionData;
    using ImuSensor::Vector3;

    enum class InitResult : uint8_t
    {
        Ok,
        AccelSpiError,
        GyroSpiError,
        AccelIdMismatch,
        GyroIdMismatch,
        AccelConfigMismatch,
        GyroConfigMismatch
    };

    // 读取一次加速度和角速度，成功时更新内部数据。
    bool readMotion() override;

    const MotionData& motion() const override
    {
        return motion_;
    }

    BMI088(SpiDevice& accel_spi, SpiDevice& gyro_spi);

    // 检查 SPI 通信和两个芯片 ID。
    // 这一步还没有配置加速度、角速度和温度测量。
    InitResult init();

    uint8_t accelChipId() const
    {
        return accel_chip_id_;
    }

    uint8_t gyroChipId() const
    {
        return gyro_chip_id_;
    }

    // 从 BMI088 读取温度，成功时更新内部数据。
    bool readTemperature() override;

    // 最近一次成功读取的温度，单位：℃。
    float temperatureC() const override
    {
        return temperature_c_;
    }

    // 最近一次读取是否成功。
    bool temperatureValid() const
    {
        return temperature_valid_;
    }

private:
    bool readAccelRegister(uint8_t reg, uint8_t& value);
    bool readGyroRegister(uint8_t reg, uint8_t& value);
    bool writeAccelRegister(uint8_t reg, uint8_t value);
    bool writeGyroRegister(uint8_t reg, uint8_t value);

    SpiDevice& accel_spi_;
    SpiDevice& gyro_spi_;


    MotionData motion_{};
    uint8_t accel_chip_id_ = 0;
    uint8_t gyro_chip_id_ = 0;
    float temperature_c_ = 0.0f;
    bool temperature_valid_ = false;
};
