#include "chassis_control_task.hpp"
#include "cmsis_os.h"

#include "User/RTOS/comm_service_task.hpp"

#include "User/Config/chassis_config.hpp"

#include "tim.h"

static constexpr bool STEERING_ON_CAN2 = false;

static BspCan& steeringBus()
{
    return STEERING_ON_CAN2 ? can2() : can1();
}

void ChassisControl::updateFeedback()
{
    const auto receive = [this](BspCan& bus,
                                bool read_drive,
                                bool read_steering) {
        constexpr uint32_t MAX_FRAMES_PER_CYCLE = 32;
        CanFrame frame;

        for (uint32_t count = 0;
             count < MAX_FRAMES_PER_CYCLE && bus.recvFrame(frame);
             ++count)
        {
            const uint32_t parsed_at_ms = HAL_GetTick();

            for (auto& module : modules)
            {
                if (read_steering && module.steering.onFrame(frame))
                {
                    module.steering_received = true;
                    module.steering_last_rx = parsed_at_ms;
                    break;
                }

                if (read_drive && module.drive.onFrame(frame))
                {
                    module.drive_received = true;
                    module.drive_last_rx = parsed_at_ms;
                    break;
                }
            }
        }
    };

    receive(can1(), true, !STEERING_ON_CAN2);

    if constexpr (STEERING_ON_CAN2)
    {
        receive(can2(), false, true);
    }
}

bool ChassisControl::allMotorsOnline() const
{
    constexpr uint32_t timeout_ms = 20;  // 暂定，后续根据反馈周期调整
    uint32_t now = HAL_GetTick();

    for (const auto& module : modules)
    {
        if (!module.steering_received ||
            now - module.steering_last_rx > timeout_ms)
        {
            return false;
        }

        if (!module.drive_received ||
            now - module.drive_last_rx > timeout_ms)
        {
            return false;
        }
    }

    return true;
}

void ChassisControl::stopMotors()
{
    CanFrame steering_frame{0x1FE, 8};  // 1～4 号 GM6020
    CanFrame drive_frame{0x200, 8};     // 1～4 号 M3508

    for (auto& module : modules)
    {
        module.steering.setCurrentRaw(0);
        module.steering.packCommand(steering_frame);

        module.drive.setCurrentRaw(0);
        module.drive.packCommand(drive_frame);
    }

    steeringBus().sendFrame(steering_frame);
    can1().sendFrame(drive_frame);
}

void ChassisControl::setEnabled(bool enabled)
{
    enabled_ = enabled;
}

void ChassisControl::setTargetVelocity(ChassisVelocity velocity)
{
    target_velocity_ = velocity;
}


/*
    底盘任务：
    1.读取电机当前反馈
    2.正运动学获取当前状态
    3.接收运动指令
    4.当前状态 vs 目标状态。做底盘位置闭环，输出速度量纲
    5.逆运动学解算速度，得到目标轮速＋角度（这一步包含舵向最小角度处理）
    6.驱动轮速度闭环+舵向轮位置闭环，输出目标电流raw值
    7.can发送电流raw值给电调闭电流环
*/

static constexpr uint32_t CHASSIS_PERIOD_MS = 2;
static volatile float chassis_test_drive_rpm[4]{};
static volatile float chassis_test_steering_rpm[4]{};
static volatile ChassisVelocity chassis_test_velocity{
    .vx = 0,
    .vy = 1,
    .wz = 0
};

void ChassisControl::update()
{
    updateFeedback();
    for (uint32_t i = 0; i < 4; ++i)
    {
        wheel_targets_[i] = solveSwerveWheel(
            target_velocity_,
            chassis_config::WHEEL_POSITIONS[i]
        );
    }

    // 失能时发送零电流，并清除闭环历史状态。
    if (!enabled_)
    {
        for (auto& module : modules)
        {
            module.drive_speed_pid.reset();
            module.steering_speed_pid.reset();
        }

        control_time_ready_ = false;
        stopMotors();
        return;
    }

    constexpr float TIMER_TICK_HZ = 100000.0f;
    const uint32_t now_tick = __HAL_TIM_GET_COUNTER(&htim2);

    if (!control_time_ready_)
    {
        last_control_tick_ = now_tick;
        control_time_ready_ = true;
        return;
    }

    const uint32_t elapsed_ticks = now_tick - last_control_tick_;
    last_control_tick_ = now_tick;
    const float dt_s = static_cast<float>(elapsed_ticks) / TIMER_TICK_HZ;

    CanFrame drive_frame{0x200, 8};
    CanFrame steering_frame{0x1FE, 8};
    bool drive_ready = false;
    bool steering_ready = false;

    for (uint32_t i = 0; i < 4; ++i)
    {
        auto& module = modules[i];

        if (module.drive_received)
        {
            const float current = module.drive_speed_pid.update(
                chassis_test_drive_rpm[i],
                static_cast<float>(module.drive.feedback().speed_rpm),
                dt_s
            );
            module.drive.setCurrentRaw(static_cast<int16_t>(current));

            if (module.drive.packCommand(drive_frame))
            {
                drive_ready = true;
            }
        }

        if (module.steering_received)
        {
            const float current = module.steering_speed_pid.update(
                chassis_test_steering_rpm[i],
                static_cast<float>(module.steering.feedback().speed_rpm),
                dt_s
            );
            module.steering.setCurrentRaw(static_cast<int16_t>(current));

            if (module.steering.packCommand(steering_frame))
            {
                steering_ready = true;
            }
        }
    }

    if (drive_ready)
    {
        can1().sendFrame(drive_frame);
    }

    if (steering_ready)
    {
        steeringBus().sendFrame(steering_frame);
    }
}


static ChassisControl chassis;
static volatile uint32_t chassis_no_delay_count = 0;

extern "C" void Chassis_Control_Task(void* argument)
{
    (void)argument;

    constexpr uint32_t PERIOD_TICKS = pdMS_TO_TICKS(CHASSIS_PERIOD_MS);
    uint32_t wake_tick = osKernelGetTickCount();

    for (;;)
    {

        ChassisCommand command{};
        const bool has_command = peekChassisCommand(command);

        const bool enabled =
            has_command &&
            command.enabled &&
            (HAL_GetTick() - command.received_at_ms <
             CHASSIS_COMMAND_TIMEOUT_MS);

        chassis.setEnabled(enabled);
        chassis.setTargetVelocity(
            enabled ? command.velocity : ChassisVelocity{}
        );

        chassis.update();

        wake_tick += PERIOD_TICKS;

        if (osDelayUntil(wake_tick) != osOK)
        {
            chassis_no_delay_count = chassis_no_delay_count + 1U;
            osDelay(PERIOD_TICKS);
            wake_tick = osKernelGetTickCount();
        }
    }
}
