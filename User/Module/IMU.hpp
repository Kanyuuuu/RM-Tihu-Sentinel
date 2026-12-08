#pragma once

#include <cstdint>

#include "User/Algorithm/mahony.hpp"
#include "User/Control/pid.hpp"
#include "User/Device/imu_sensor.hpp"

class IMU
{
public:
    // 三维向量，具体单位由使用位置说明。
    struct Vector3
    {
        float x = 0.0f;
        float y = 0.0f;
        float z = 0.0f;
    };

    // 模块的测量结果、姿态结果和运行标志。
    // 内部流程使用这些状态；外部通过 snapshot() 取得副本。
    struct Data
    {
        // 采样尝试序号，包含失败的采样。
        uint32_t sequence = 0;

        // 最近一次成功读取运动数据的时刻，单位 ms。
        uint32_t sample_time_ms = 0;

        // 运动数据。
        Vector3 accel{};  // 加速度，m/s²
        Vector3 gyro{};   // 扣除零偏后的角速度，rad/s

        // 姿态结果，单位 rad。
        float roll = 0.0f;
        float pitch = 0.0f;
        float yaw = 0.0f;  // 相对初始航向

        // 温控结果。
        float temperature_c = 0.0f;
        float heater_duty = 0.0f;  // 当前控制器输出范围 0.0～0.5

        // 最近一次成功读取温度的时刻，单位 ms。
        uint32_t temperature_time_ms = 0;

        // 最近一次温度读取是否成功，以及是否达到恒温窗口。
        bool temperature_valid = false;
        bool temperature_stabilized = false;

        // 运动采样、标定及姿态解算状态。
        bool motion_valid = false;
        bool gyro_bias_ready = false;
        bool attitude_valid = false;
        bool attitude_fault = false;        // 当前是否处于姿态失步待重建状态
        uint32_t attitude_fault_count = 0;  // 累计姿态失步/重建次数
    };

    // 加热输出接口，参数为归一化占空比。
    using HeaterOutput = void (*)(float duty);

    // 构造时绑定依赖；传感器硬件初始化由所属任务完成。
    IMU(ImuSensor& device, HeaterOutput heater_output);

    // 周期执行：由所属任务依次调用。

    // 更新温控，内部按 100 ms 间隔执行。
    // target_temperature_c 单位为 ℃，now_ms 为当前毫秒时基。
    void updateTemperature(float target_temperature_c, uint32_t now_ms);

    // 读取运动数据，返回本次读取是否成功；成功时记录 now_ms 为采样时间。
    bool sampleMotion(uint32_t now_ms);

    // 采样后更新零偏标定及校正后的角速度。
    // target_temperature_c 为标定所需的目标温度，单位 ℃。
    void updateGyroBias(float target_temperature_c);

    // 采样和零偏处理后更新姿态。
    // timer_tick 为 100 kHz 自由运行计数器的当前值。
    void updateAttitude(uint32_t timer_tick);

    // 结果查询：由所属任务读取。
    // 跨任务使用时，通过队列等同步方式传递副本。
    Data snapshot() const;

    // 已估计的陀螺仪零偏，单位 rad/s。
    Vector3 gyroBias() const;

    // 最近一次计算的姿态时间间隔，单位 s。
    float attitudeDt() const;

private:
    // 外部依赖：传感器对象与加热输出接口。
    ImuSensor& device_;
    HeaterOutput heater_output_;

    // 拥有的算法与控制器。
    Mahony attitude_{1.0f};
    PID temperature_pid_{0.05f, 0.002f, 0.0f, 0.0f, 0.5f};

    // 采样与零偏标定状态。
    Vector3 gyro_raw_{};   // 未扣除零偏的角速度，rad/s
    Vector3 gyro_sum_{};   // 标定期间的角速度累计值
    Vector3 gyro_bias_{};  // 标定得到的零偏，rad/s
    uint32_t gyro_bias_count_ = 0;
    bool calibration_timer_started_ = false;
    uint32_t calibration_start_ms_ = 0;
    uint32_t latest_time_ms_ = 0;

    // 姿态解算运行状态。
    void enterAttitudeFault();
    bool attitude_initialized_ = false;
    uint32_t last_attitude_tick_ = 0;
    float attitude_dt_ = 0.0f;
    uint32_t consecutive_motion_misses_ = 0;

    // 温控运行状态。
    bool temperature_control_started_ = false;
    uint32_t last_temp_control_ms_ = 0;

    // 模块结果与运行标志。
    // 由更新函数维护，snapshot() 返回当前副本。
    Data data_{};
};

