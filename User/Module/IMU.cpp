#include "IMU.hpp"
#include "main.h"
#include <cmath>

IMU::IMU(BMI088& device, HeaterOutput heater_output)
    : device_(device),
      heater_output_(heater_output)
{
}

IMU::Data IMU::snapshot() const
{
    return data_;
}

bool IMU::sampleMotion()
{
    // 序号记录每次采样尝试，包括失败的情况。
    ++data_.sequence;

    data_.motion_valid = false;

    // 新一轮采样后，需要重新完成本帧姿态解算。
    data_.attitude_valid = false;

    if (!device_.readMotion())
    {
        return false;
    }

    const BMI088::MotionData& motion = device_.motion();

    // 记录读取完成时刻。
    data_.sample_time_ms = HAL_GetTick();

    data_.accel = {
        motion.accel.x,
        motion.accel.y,
        motion.accel.z
    };

    gyro_raw_ = {
        motion.gyro.x,
        motion.gyro.y,
        motion.gyro.z
    };

    data_.motion_valid = true;

    return true;
}


void IMU::updateGyroBias(float target_temperature_c)
{
    constexpr uint32_t SAMPLE_COUNT = 2000;

    if (!data_.gyro_bias_ready)
    {
        const bool can_collect =
            data_.motion_valid &&
            data_.temperature_valid &&
            std::fabs(
                data_.temperature_c - target_temperature_c
            ) <= 0.5f;

        if (!can_collect)
        {
            gyro_sum_ = {};
            gyro_bias_count_ = 0;
            return;
        }

        // 标定期间需要人为保持板子静止。
        gyro_sum_.x += gyro_raw_.x;
        gyro_sum_.y += gyro_raw_.y;
        gyro_sum_.z += gyro_raw_.z;
        ++gyro_bias_count_;

        if (gyro_bias_count_ < SAMPLE_COUNT)
        {
            return;
        }

        const float count =
            static_cast<float>(gyro_bias_count_);

        gyro_bias_ = {
            gyro_sum_.x / count,
            gyro_sum_.y / count,
            gyro_sum_.z / count
        };

        data_.gyro_bias_ready = true;
    }

    // 标定完成后，每次成功采样都更新校正角速度。
    if (data_.motion_valid)
    {
        data_.gyro = {
            gyro_raw_.x - gyro_bias_.x,
            gyro_raw_.y - gyro_bias_.y,
            gyro_raw_.z - gyro_bias_.z
        };
    }
}

IMU::Vector3 IMU::gyroBias() const
{
    return gyro_bias_;
}

void IMU::updateAttitude(uint32_t timer_tick)
{
    constexpr float TIMER_TICK_HZ = 100000.0f;

    data_.attitude_valid = false;

    if (!data_.motion_valid)
    {
        // 初始化之后丢失采样，期间的旋转无法补回。
        if (attitude_initialized_)
        {
            data_.attitude_fault = true;
        }

        return;
    }

    if (!data_.gyro_bias_ready || data_.attitude_fault)
    {
        return;
    }

    if (!attitude_initialized_)
    {
        // 零偏标定完成后，板子继续保持静止。
        if (!attitude_.initFromAccel(
                data_.accel.x,
                data_.accel.y,
                data_.accel.z))
        {
            return;
        }

        last_attitude_tick_ = timer_tick;
        attitude_initialized_ = true;
        attitude_dt_ = 0.0f;
    }
    else
    {
        // 无符号减法处理计数器正常回绕。
        const uint32_t elapsed_ticks =
            timer_tick - last_attitude_tick_;

        last_attitude_tick_ = timer_tick;

        attitude_dt_ =
            static_cast<float>(elapsed_ticks) / TIMER_TICK_HZ;

        if (attitude_dt_ <= 0.0f || attitude_dt_ > 0.05f)
        {
            data_.attitude_fault = true;
            return;
        }

        if (!attitude_.update(
                data_.accel.x,
                data_.accel.y,
                data_.accel.z,
                data_.gyro.x,
                data_.gyro.y,
                data_.gyro.z,
                attitude_dt_))
        {
            data_.attitude_fault = true;
            return;
        }
    }

    const Mahony::Euler angles = attitude_.euler();

    data_.roll = angles.roll;
    data_.pitch = angles.pitch;
    data_.yaw = angles.yaw;

    data_.attitude_valid = true;
}

float IMU::attitudeDt() const
{
    return attitude_dt_;
}

void IMU::updateTemperature(float target_temperature_c)
{
    constexpr uint32_t CONTROL_PERIOD_MS = 1500;

    const uint32_t now_ms = HAL_GetTick();

    // 首次调用建立计时基准。
    if (!temperature_control_started_)
    {
        last_temp_control_ms_ = now_ms;
        temperature_control_started_ = true;
        return;
    }

    if (now_ms - last_temp_control_ms_ < CONTROL_PERIOD_MS)
    {
        return;
    }

    const bool read_ok = device_.readTemperature();

    const uint32_t control_time_ms = HAL_GetTick();
    const float dt =
        static_cast<float>(
            control_time_ms - last_temp_control_ms_
        ) / 1000.0f;

    last_temp_control_ms_ = control_time_ms;

    data_.temperature_valid = read_ok;

    if (read_ok)
    {
        data_.temperature_c = device_.temperatureC();
        data_.temperature_time_ms = control_time_ms;

        data_.heater_duty = temperature_pid_.update(
            target_temperature_c,
            data_.temperature_c,
            dt
        );
    }
    else
    {
        data_.heater_duty = 0.0f;
        temperature_pid_.reset();
    }

    heater_output_(data_.heater_duty);
}

