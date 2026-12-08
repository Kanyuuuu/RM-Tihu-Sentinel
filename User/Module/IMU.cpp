#include "IMU.hpp"
#include "User/Platform/delta_timer.hpp"
#include <cmath>

namespace
{
constexpr float GRAVITY_MPS2 = 9.80665f;
constexpr uint32_t TEMP_CONTROL_PERIOD_MS = 100;
constexpr uint32_t BIAS_SAMPLE_COUNT = 400;         // 200 Hz × 2 s
constexpr float TEMP_READY_TOLERANCE_C = 0.5f;
constexpr uint32_t MAX_TEMP_WAIT_MS = 15000;        // 预热等待上限 15 s
constexpr float STILL_MAX_GYRO_RAD_S = 0.15f;       // 静止角速度模长上限
constexpr float STILL_ACCEL_TOL_MPS2 = 1.0f;        // 静止/准静态加速度距 1g 偏差上限
constexpr uint32_t MAX_CONSECUTIVE_MOTION_MISS = 3; // 连续丢采达到 3 帧触发失步重建

bool isAccelNearGravity(const IMU::Vector3& accel)
{
    const float norm_sq = accel.x * accel.x + accel.y * accel.y + accel.z * accel.z;
    if (!std::isfinite(norm_sq))
    {
        return false;
    }
    const float norm = std::sqrt(norm_sq);
    return std::fabs(norm - GRAVITY_MPS2) <= STILL_ACCEL_TOL_MPS2;
}

bool isStationary(const IMU::Vector3& accel, const IMU::Vector3& gyro_raw)
{
    const float gyro_norm_sq =
        gyro_raw.x * gyro_raw.x + gyro_raw.y * gyro_raw.y + gyro_raw.z * gyro_raw.z;
    if (!std::isfinite(gyro_norm_sq))
    {
        return false;
    }
    return gyro_norm_sq <= STILL_MAX_GYRO_RAD_S * STILL_MAX_GYRO_RAD_S &&
           isAccelNearGravity(accel);
}
}  // namespace

IMU::IMU(ImuSensor& device, HeaterOutput heater_output)
    : device_(device),
      heater_output_(heater_output)
{
}

IMU::Data IMU::snapshot() const
{
    return data_;
}

bool IMU::sampleMotion(uint32_t now_ms)
{
    // 序号记录每次采样尝试，包括失败的情况。
    ++data_.sequence;

    if (!calibration_timer_started_)
    {
        calibration_start_ms_ = now_ms;
        calibration_timer_started_ = true;
    }
    latest_time_ms_ = now_ms;

    data_.motion_valid = false;

    // 新一轮采样后，需要重新完成本帧姿态解算。
    data_.attitude_valid = false;

    if (!device_.readMotion())
    {
        ++consecutive_motion_misses_;
        return false;
    }

    consecutive_motion_misses_ = 0;

    const ImuSensor::MotionData& motion = device_.motion();

    // 记录采样时刻。
    data_.sample_time_ms = now_ms;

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
    data_.temperature_stabilized =
        data_.temperature_valid &&
        std::fabs(data_.temperature_c - target_temperature_c) <= TEMP_READY_TOLERANCE_C;

    if (!data_.gyro_bias_ready)
    {
        // 热车/高温环境（已高于目标温度上限）或预热达到 15 s 上限时直接放行静止标定，避免赛场重启永久死锁。
        const bool hot_already =
            data_.temperature_valid &&
            data_.temperature_c > target_temperature_c + TEMP_READY_TOLERANCE_C;
        const bool wait_timed_out =
            calibration_timer_started_ &&
            (latest_time_ms_ - calibration_start_ms_ >= MAX_TEMP_WAIT_MS);
        const bool temp_ready = data_.temperature_stabilized || hot_already || wait_timed_out;

        const bool can_collect =
            data_.motion_valid &&
            temp_ready &&
            isStationary(data_.accel, gyro_raw_);

        if (!can_collect)
        {
            gyro_sum_ = {};
            gyro_bias_count_ = 0;
            return;
        }

        gyro_sum_.x += gyro_raw_.x;
        gyro_sum_.y += gyro_raw_.y;
        gyro_sum_.z += gyro_raw_.z;
        ++gyro_bias_count_;

        if (gyro_bias_count_ < BIAS_SAMPLE_COUNT)
        {
            return;
        }

        const float count = static_cast<float>(gyro_bias_count_);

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

void IMU::enterAttitudeFault()
{
    ++data_.attitude_fault_count;
    data_.attitude_fault = true;
    data_.attitude_valid = false;
    attitude_.reset();
    attitude_initialized_ = false;
}

void IMU::updateAttitude(uint32_t timer_tick)
{
    data_.attitude_valid = false;

    if (!data_.motion_valid)
    {
        // 容忍偶发 1~2 帧丢采；连续丢失达到阈值后判定失步，重置滤波器等待自动重建。
        if (attitude_initialized_ &&
            consecutive_motion_misses_ >= MAX_CONSECUTIVE_MOTION_MISS)
        {
            enterAttitudeFault();
        }
        return;
    }

    if (!data_.gyro_bias_ready)
    {
        return;
    }

    if (!attitude_initialized_)
    {
        // 仅在加速度接近 1g（准静态）时初始化 Roll/Pitch，避免在撞击或急加速瞬间带歪初始倾角。
        if (!isAccelNearGravity(data_.accel) ||
            !attitude_.initFromAccel(
                data_.accel.x,
                data_.accel.y,
                data_.accel.z))
        {
            return;
        }

        last_attitude_tick_ = timer_tick;
        attitude_initialized_ = true;
        attitude_dt_ = 0.0f;
        data_.attitude_fault = false;
    }
    else
    {
        // 无符号减法处理计数器正常回绕。
        const uint32_t elapsed_ticks =
            timer_tick - last_attitude_tick_;

        last_attitude_tick_ = timer_tick;

        attitude_dt_ = platform::ticksToSeconds(elapsed_ticks);

        if (attitude_dt_ <= 0.0f || attitude_dt_ > 0.05f)
        {
            enterAttitudeFault();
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
            enterAttitudeFault();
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

void IMU::updateTemperature(float target_temperature_c, uint32_t now_ms)
{
    if (!calibration_timer_started_)
    {
        calibration_start_ms_ = now_ms;
        calibration_timer_started_ = true;
    }
    latest_time_ms_ = now_ms;

    // 首次调用建立计时基准。
    if (!temperature_control_started_)
    {
        last_temp_control_ms_ = now_ms;
        temperature_control_started_ = true;
        return;
    }

    if (now_ms - last_temp_control_ms_ < TEMP_CONTROL_PERIOD_MS)
    {
        return;
    }

    const bool read_ok = device_.readTemperature();

    const float dt =
        static_cast<float>(
            now_ms - last_temp_control_ms_
        ) / 1000.0f;

    last_temp_control_ms_ = now_ms;

    data_.temperature_valid = read_ok;

    if (read_ok)
    {
        data_.temperature_c = device_.temperatureC();
        data_.temperature_time_ms = now_ms;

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
