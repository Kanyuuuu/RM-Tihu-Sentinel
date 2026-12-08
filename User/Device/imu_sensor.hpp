#pragma once

// 无硬件依赖的 IMU 传感器最小读取接口，供 IMU 模块与主机测试共用。
class ImuSensor
{
public:
    struct Vector3
    {
        float x = 0.0f;
        float y = 0.0f;
        float z = 0.0f;
    };

    struct MotionData
    {
        Vector3 accel{};  // m/s²
        Vector3 gyro{};   // rad/s
    };

    virtual bool readMotion() = 0;
    virtual const MotionData& motion() const = 0;
    virtual bool readTemperature() = 0;
    virtual float temperatureC() const = 0;

protected:
    ~ImuSensor() = default;
};
