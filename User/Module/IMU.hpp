#pragma once

#include <cstdint>

#include "User/Device/bmi088.hpp"
#include "User/Algorithm/mahony.hpp"
#include "User/Control/pid.hpp"

class IMU
{
public:
    struct Vector3
    {
        float x = 0.0f;
        float y = 0.0f;
        float z = 0.0f;
    };

    // 模块对外提供的数据，可整体放入 mailbox。
    struct Data
    {
        uint32_t sequence = 0;
        uint32_t sample_time_ms = 0;

        Vector3 accel{};   // 加速度，m/s²
        Vector3 gyro{};    // 扣除零偏后的角速度，rad/s

        float roll = 0.0f;   // rad
        float pitch = 0.0f;  // rad
        float yaw = 0.0f;    // rad，相对初始航向

        float temperature_c = 0.0f;
        float heater_duty = 0.0f;  // 占空比，0.0～1.0

        uint32_t temperature_time_ms = 0;  // 最近一次成功读取的时刻
        bool temperature_valid = false;   // 最近一次温度读取是否成功

        bool motion_valid = false;
        bool gyro_bias_ready = false;
        bool attitude_valid = false;
        bool attitude_fault = false;
    };

    using HeaterOutput = void (*)(float duty);

    IMU(BMI088& device, HeaterOutput heater_output);

    // 供 IMU 任务取得数据副本，再发布到 mailbox。
    Data snapshot() const;
    // 读取一帧运动数据，返回本次读取是否成功。
    bool sampleMotion();

    // 每轮采样后调用一次，更新标定及校正后的角速度。
    void updateGyroBias(float target_temperature_c);

    // 供调试观察零偏，单位 rad/s。
    Vector3 gyroBias() const;

    // 每轮采样和零偏处理后调用一次。
    // timer_tick 为 100 kHz 自由运行计数器的当前值。
    void updateAttitude(uint32_t timer_tick);

    // 最近一次姿态更新的时间间隔，单位 s。
    float attitudeDt() const;

    // 每轮调用，内部按 1500 ms 间隔执行温控。
    void updateTemperature(float target_temperature_c);

private:
    BMI088& device_;          // 使用已有的传感器对象
    HeaterOutput heater_output_;
    Mahony attitude_{1.0f};   // 模块自己的姿态解算器
    PID temperature_pid_{0.05f, 0.002f, 0.0f, 0.0f, 0.5f};

    Data data_{};

    // 未扣除零偏的角速度，rad/s，供后续标定和解算使用。
    Vector3 gyro_raw_{};
    Vector3 gyro_sum_{};
    Vector3 gyro_bias_{};
    uint32_t gyro_bias_count_ = 0;

    bool attitude_initialized_ = false;
    uint32_t last_attitude_tick_ = 0;
    float attitude_dt_ = 0.0f;

    bool temperature_control_started_ = false;
    uint32_t last_temp_control_ms_ = 0;

};

