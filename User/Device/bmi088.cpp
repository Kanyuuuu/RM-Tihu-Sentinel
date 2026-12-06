#include "bmi088.hpp"

#include <numbers>

#include "User/Platform/time.hpp"

namespace
{
    constexpr uint8_t CHIP_ID_REG = 0x00;
    constexpr uint8_t ACCEL_CHIP_ID = 0x1E;
    constexpr uint8_t GYRO_CHIP_ID = 0x0F;

    constexpr uint8_t SPI_READ_BIT = 0x80;
    constexpr uint32_t SPI_TIMEOUT_MS = 10;

    constexpr uint8_t ACC_PWR_CONF_REG = 0x7C;
    constexpr uint8_t ACC_PWR_CTRL_REG = 0x7D;
    constexpr uint8_t ACC_TEMP_MSB_REG = 0x22;

    constexpr uint8_t ACC_CONF_REG = 0x40;
    constexpr uint8_t ACC_RANGE_REG = 0x41;

    constexpr uint8_t GYRO_RANGE_REG = 0x0F;
    constexpr uint8_t GYRO_BANDWIDTH_REG = 0x10;


    
    constexpr uint8_t ACC_DATA_REG = 0x12;
    constexpr uint8_t GYRO_DATA_REG = 0x02;

    // BMI088 数据为低字节在前、高字节在后。
    int16_t decodeInt16(uint8_t lsb, uint8_t msb)
    {
        const uint16_t value =
            static_cast<uint16_t>(lsb) |
            (static_cast<uint16_t>(msb) << 8);

        // 显式处理 16 位补码。
        const int32_t signed_value =
            (value & 0x8000U)
                ? static_cast<int32_t>(value) - 65536
                : static_cast<int32_t>(value);

        return static_cast<int16_t>(signed_value);
    }
}

BMI088::BMI088(SpiDevice& accel_spi, SpiDevice& gyro_spi)
    : accel_spi_(accel_spi),
      gyro_spi_(gyro_spi)
{
}

bool BMI088::readAccelRegister(uint8_t reg, uint8_t& value)
{
    // 加速度计读取：
    // 第 1 字节：读取命令和地址
    // 第 2 字节：芯片返回 dummy byte
    // 第 3 字节：芯片返回寄存器数据
    const uint8_t tx[3] = {
        static_cast<uint8_t>(reg | SPI_READ_BIT),
        0x00,
        0x00
    };

    uint8_t rx[3] = {};

    if (accel_spi_.transfer(tx, rx, 3, SPI_TIMEOUT_MS) != HAL_OK) {
        return false;
    }

    value = rx[2];
    return true;
}

bool BMI088::readGyroRegister(uint8_t reg, uint8_t& value)
{
    // 陀螺仪读取没有加速度计的额外 dummy byte。
    const uint8_t tx[2] = {
        static_cast<uint8_t>(reg | SPI_READ_BIT),
        0x00
    };

    uint8_t rx[2] = {};

    if (gyro_spi_.transfer(tx, rx, 2, SPI_TIMEOUT_MS) != HAL_OK) {
        return false;
    }

    value = rx[1];
    return true;
}

bool BMI088::writeAccelRegister(uint8_t reg, uint8_t value)
{
    const uint8_t tx[2] = {
        static_cast<uint8_t>(reg & 0x7F),
        value
    };

    uint8_t rx[2] = {};

    return accel_spi_.transfer(tx, rx, 2, SPI_TIMEOUT_MS) == HAL_OK;
}

bool BMI088::writeGyroRegister(uint8_t reg, uint8_t value)
{
    const uint8_t tx[2] = {
        static_cast<uint8_t>(reg & 0x7F),
        value
    };

    uint8_t rx[2] = {};

    return gyro_spi_.transfer(tx, rx, 2, SPI_TIMEOUT_MS) == HAL_OK;
}

bool BMI088::readTemperature()
{
    temperature_valid_ = false;
    // 加速度计 SPI 连续读取：
    // tx[0]：温度 MSB 寄存器地址 + 读标志
    // tx[1]：产生时钟，接收 dummy byte
    // tx[2]：产生时钟，接收 TEMP_MSB
    // tx[3]：产生时钟，接收 TEMP_LSB
    const uint8_t tx[4] = {
        static_cast<uint8_t>(ACC_TEMP_MSB_REG | SPI_READ_BIT),
        0x00,
        0x00,
        0x00
    };

    uint8_t rx[4] = {};

    if (accel_spi_.transfer(tx, rx, 4, SPI_TIMEOUT_MS) != HAL_OK) {
        return false;
    }

    const uint8_t temp_msb = rx[2];
    const uint8_t temp_lsb = rx[3];

    // 手册将 TEMP_MSB 为 0x80 的情况标为无效。
    if (temp_msb == 0x80) {
        return false;
    }

    // 将两个寄存器组合为 11 位数据。
    int16_t raw = static_cast<int16_t>(
        (static_cast<uint16_t>(temp_msb) << 3) |
        (temp_lsb >> 5)
    );

    // 11 位补码转换为有符号数。
    if (raw > 1023) {
        raw -= 2048;
    }

    temperature_c_ = static_cast<float>(raw) * 0.125f + 23.0f;
    temperature_valid_ = true;
    return true;
}

bool BMI088::readMotion()
{
    // 加速度计：
    // 地址 1 字节 + dummy 1 字节 + XYZ 数据 6 字节。
    const uint8_t accel_tx[8] = {
        static_cast<uint8_t>(ACC_DATA_REG | SPI_READ_BIT),
        0, 0, 0, 0, 0, 0, 0
    };

    uint8_t accel_rx[8] = {};

    if (accel_spi_.transfer(
            accel_tx, accel_rx, 8, SPI_TIMEOUT_MS) != HAL_OK) {
        return false;
    }

    // 陀螺仪：
    // 地址 1 字节 + XYZ 数据 6 字节。
    const uint8_t gyro_tx[7] = {
        static_cast<uint8_t>(GYRO_DATA_REG | SPI_READ_BIT),
        0, 0, 0, 0, 0, 0
    };

    uint8_t gyro_rx[7] = {};

    if (gyro_spi_.transfer(
            gyro_tx, gyro_rx, 7, SPI_TIMEOUT_MS) != HAL_OK) {
        return false;
    }

    const int16_t ax_raw = decodeInt16(accel_rx[2], accel_rx[3]);
    const int16_t ay_raw = decodeInt16(accel_rx[4], accel_rx[5]);
    const int16_t az_raw = decodeInt16(accel_rx[6], accel_rx[7]);

    const int16_t gx_raw = decodeInt16(gyro_rx[1], gyro_rx[2]);
    const int16_t gy_raw = decodeInt16(gyro_rx[3], gyro_rx[4]);
    const int16_t gz_raw = decodeInt16(gyro_rx[5], gyro_rx[6]);

    constexpr float GRAVITY = 9.80665f;
    constexpr float PI = std::numbers::pi_v<float>;

    // 当前配置：加速度计 ±6 g。
    constexpr float ACCEL_SCALE =
        6.0f * GRAVITY / 32768.0f;

    // 当前配置：陀螺仪 ±2000 °/s，转换为 rad/s。
    constexpr float GYRO_SCALE =
        (2000.0f / 32768.0f) * (PI / 180.0f);

    MotionData data{};

    data.accel.x = ax_raw * ACCEL_SCALE;
    data.accel.y = ay_raw * ACCEL_SCALE;
    data.accel.z = az_raw * ACCEL_SCALE;

    data.gyro.x = gx_raw * GYRO_SCALE;
    data.gyro.y = gy_raw * GYRO_SCALE;
    data.gyro.z = gz_raw * GYRO_SCALE;

    // 两次 SPI 都成功后，再整体更新数据。
    motion_ = data;
    return true;
}

BMI088::InitResult BMI088::init()
{
    accel_chip_id_ = 0;
    gyro_chip_id_ = 0;
    temperature_valid_ = false;

    // 确保两路片选都处于未选中状态。
    accel_spi_.deselect();
    gyro_spi_.deselect();

    // 给芯片上电及 SPI 模式切换留出时间。
    platform::delayMs(2);

    // 加速度计首次上电默认使用 I²C。
    // 这里进行一次虚读，利用 CS 上升沿切换到 SPI 模式；
    // 本次读到的数据不使用。
    uint8_t discarded = 0;
    if (!readAccelRegister(CHIP_ID_REG, discarded)) {
        return InitResult::AccelSpiError;
    }

    platform::delayMs(2);

    if (!readAccelRegister(CHIP_ID_REG, accel_chip_id_)) {
        return InitResult::AccelSpiError;
    }

    if (!readGyroRegister(CHIP_ID_REG, gyro_chip_id_)) {
        return InitResult::GyroSpiError;
    }

    if (accel_chip_id_ != ACCEL_CHIP_ID) {
        return InitResult::AccelIdMismatch;
    }

    if (gyro_chip_id_ != GYRO_CHIP_ID) {
        return InitResult::GyroIdMismatch;
    }

    // 退出省电模式，进入 active 模式。
    if (!writeAccelRegister(ACC_PWR_CONF_REG, 0x00)) {
        return InitResult::AccelSpiError;
    }

    platform::delayMs(2);

    // 开启加速度计。
    if (!writeAccelRegister(ACC_PWR_CTRL_REG, 0x04)) {
        return InitResult::AccelSpiError;
    }

    platform::delayMs(2);

    // 读回寄存器，检查配置是否实际写入。
    uint8_t pwr_conf = 0;
    uint8_t pwr_ctrl = 0;

    if (!readAccelRegister(ACC_PWR_CONF_REG, pwr_conf) ||
        !readAccelRegister(ACC_PWR_CTRL_REG, pwr_ctrl)) {
        return InitResult::AccelSpiError;
    }

    if (pwr_conf != 0x00 || pwr_ctrl != 0x04) {
        return InitResult::AccelConfigMismatch;
    }



    // 加速度计：Normal 滤波，200 Hz。
    if (!writeAccelRegister(ACC_CONF_REG, 0xA9)) {
        return InitResult::AccelSpiError;
    }
    platform::delayMs(2);

    // 加速度计：±6 g。
    if (!writeAccelRegister(ACC_RANGE_REG, 0x01)) {
        return InitResult::AccelSpiError;
    }
    platform::delayMs(2);

    // 陀螺仪：±2000 °/s。
    if (!writeGyroRegister(GYRO_RANGE_REG, 0x00)) {
        return InitResult::GyroSpiError;
    }
    platform::delayMs(2);

    // 陀螺仪：200 Hz 输出数据率，23 Hz 带宽。
    if (!writeGyroRegister(GYRO_BANDWIDTH_REG, 0x04)) {
        return InitResult::GyroSpiError;
    }
    platform::delayMs(2);

    // 读回配置，避免量程与换算系数不一致。
    uint8_t acc_conf = 0;
    uint8_t acc_range = 0;
    uint8_t gyro_range = 0;
    uint8_t gyro_bandwidth = 0;

    if (!readAccelRegister(ACC_CONF_REG, acc_conf) ||
        !readAccelRegister(ACC_RANGE_REG, acc_range)) {
        return InitResult::AccelSpiError;
    }

    if (acc_conf != 0xA9 || (acc_range & 0x03) != 0x01) {
        return InitResult::AccelConfigMismatch;
    }

    if (!readGyroRegister(GYRO_RANGE_REG, gyro_range) ||
        !readGyroRegister(GYRO_BANDWIDTH_REG, gyro_bandwidth)) {
        return InitResult::GyroSpiError;
    }

    // GYRO_BANDWIDTH 的 bit 7 为只读位，检查时屏蔽。
    if ((gyro_range & 0x07) != 0x00 ||
        (gyro_bandwidth & 0x07) != 0x04) {
        return InitResult::GyroConfigMismatch;
    }

    return InitResult::Ok;
}
