#pragma once

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <optional>
#include <span>

#include "User/Module/SwerveModule.hpp"

// 单轮调参只检查受控轴，整车要求所有轴同时在线并降至恢复温度。
class MotorThermalGuard
{
public:
    bool updateMotor(bool online, uint8_t temperature_c)
    {
        if (online && temperature_c >= chassis_config::safety::MOTOR_OVER_TEMP_C)
            latched_ = true;
        else if (online && temperature_c <= chassis_config::safety::MOTOR_TEMP_RECOVER_C)
            latched_ = false;
        return online && !latched_;
    }

    bool updateWheels(std::span<const SwerveModule> wheels, uint32_t now_ms)
    {
        bool all_online = !wheels.empty();
        uint8_t hottest = 0;
        for (const auto& wheel : wheels)
        {
            const bool steer_ok = wheel.isSteeringOnline(now_ms);
            const bool drive_ok = wheel.isDriveOnline(now_ms);
            all_online = all_online && steer_ok && drive_ok;
            if (steer_ok)
                hottest = std::max(hottest, wheel.steering().feedback().temperature);
            if (drive_ok)
                hottest = std::max(hottest, wheel.drive().feedback().temperature);
        }
        if (hottest >= chassis_config::safety::MOTOR_OVER_TEMP_C)
            latched_ = true;
        else if (all_online && hottest <= chassis_config::safety::MOTOR_TEMP_RECOVER_C)
            latched_ = false;
        return all_online && !latched_;
    }

    bool overTemperature() const { return latched_; }

private:
    bool latched_ = false;
};

struct ChassisOutputResult
{
    bool frames_packed = false;
    bool drive_submitted = false;
    bool steering_submitted = false;
    bool drive_pending = false;     // 本拍提交前发现旧周期帧仍挂起
    bool steering_pending = false;
    bool forced_zero = false;
};

struct MotorTxStatus
{
    std::optional<uint32_t> last_submit_ms{};
    uint32_t consecutive_failures = 0;  // 提交失败或上拍仍积压
};

// 保护期间仍独立提交两路零帧，正常提交不等于电调已收到。
class MotorOutputGuard
{
public:
    // 单轴台架可能只接一条总线，未调试轴始终发零，不参与故障与恢复判定。
    enum class Axes { Both, Drive, Steering };
    explicit MotorOutputGuard(Axes axes = Axes::Both) : axes_(axes) {}

    bool fault() const { return fault_; }
    uint32_t faultCount() const { return fault_count_; }
    const MotorTxStatus& drive() const { return drive_; }
    const MotorTxStatus& steering() const { return steering_; }

    ChassisOutputResult submit(ICanBus& drive_bus, ICanBus& steering_bus,
                               CanFrame& drive_frame, CanFrame& steering_frame,
                               uint32_t now_ms, bool packed)
    {
        using namespace chassis_config::safety;
        // 两路不能原子提交。即将达到阈值时先用零帧探测，防止后提交的一路失败时另一路仍出力。
        const bool probe = CAN_TX_FAILURE_LIMIT > 1U &&
                           worstStreak() >= CAN_TX_FAILURE_LIMIT - 1U;
        const bool force_zero = !packed || fault_ || probe;
        if (force_zero || axes_ == Axes::Drive)
            std::memset(steering_frame.data, 0, sizeof(steering_frame.data));
        if (force_zero || axes_ == Axes::Steering)
            std::memset(drive_frame.data, 0, sizeof(drive_frame.data));

        const auto steer = steering_bus.sendLatestFrame(steering_frame);
        const auto drive = drive_bus.sendLatestFrame(drive_frame);
        record(steering_, steer, now_ms);
        record(drive_, drive, now_ms);
        const auto streak = worstStreak();
        if (!packed || streak >= CAN_TX_FAILURE_LIMIT)
        {
            if (!fault_)
                ++fault_count_;
            fault_ = true;
        }

        if (fault_ && packed && streak == 0)
        {
            if (++recovery_cycles_ >= CAN_TX_RECOVERY_CYCLES)
            {
                fault_ = false;
                recovery_cycles_ = 0;
            }
        }
        else
        {
            recovery_cycles_ = 0;
        }
        return {packed, drive.submitted, steer.submitted,
                drive.replaced_pending, steer.replaced_pending, force_zero};
    }

private:
    uint32_t worstStreak() const
    {
        return std::max(axes_ == Axes::Steering ? 0U : drive_.consecutive_failures,
                        axes_ == Axes::Drive ? 0U : steering_.consecutive_failures);
    }

    static void record(MotorTxStatus& status, CanTxResult result, uint32_t now_ms)
    {
        if (result.submitted)
            status.last_submit_ms = now_ms;
        if (result.submitted && !result.replaced_pending)
            status.consecutive_failures = 0;
        else if (status.consecutive_failures < UINT32_MAX)
            ++status.consecutive_failures;
    }

    Axes axes_;
    MotorTxStatus drive_{};
    MotorTxStatus steering_{};
    uint32_t recovery_cycles_ = 0;
    uint32_t fault_count_ = 0;
    bool fault_ = false;
};
