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

SwerveModule::SwerveModule(const SwerveModuleConfig& module_config)
    : config(module_config),
      steering(module_config.steering_id),
      drive(module_config.drive_id)
{
}

void SwerveModule::resetTarget()
{
    target = {};
    target_ready = false;
}

void SwerveModule::resetControl()
{
    drive_speed_pid.reset();
    steering_speed_pid.reset();

    resetTarget();

    drive.setCurrentRaw(0);
    steering.setCurrentRaw(0);
    steering.setVoltageRaw(0);
}

void SwerveModule::setTarget(SwerveWheelTarget raw_target)
{
    // 没有反馈或反馈已经超时，不能使用它进行目标优化。
    const bool steering_online =
        steering_received &&
        (HAL_GetTick() - steering_last_rx <
         chassis_config::MOTOR_FEEDBACK_TIMEOUT_MS);

    // 这里只检查参数范围，不代表已经完成实物标定。
    const bool calibration_valid =
        config.steering_zero_raw < 8192 &&
        (config.steering_direction == 1 ||
         config.steering_direction == -1);

    if (!steering_online || !calibration_valid)
    {
        resetTarget();
        return;
    }

    constexpr float RAD_PER_COUNT =
        2.0f * 3.14159265358979323846f / 8192.0f;

    // 先转成有符号整数，再计算编码器与零位的差。
    const int32_t delta =
        static_cast<int32_t>(steering.feedback().angle_raw) -
        static_cast<int32_t>(config.steering_zero_raw);

    current_angle_rad = wrapAngleRad(
        static_cast<float>(config.steering_direction) *
        static_cast<float>(delta) * RAD_PER_COUNT
    );

    // 首次使能，或反馈恢复后，用当前角度初始化保持目标。
    if (!target_ready)
    {
        target = {0.0f, current_angle_rad};
        target_ready = true;
    }

    // 使用上一次目标角度进行停车保持，再覆盖为本周期目标。
    target = optimizeSwerveTarget(
        raw_target,
        current_angle_rad,
        target.angle_rad,
        chassis_config::WHEEL_STOP_SPEED_MPS
    );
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
             ++count)                                           // 条件：读到32帧之后的帧 或者 CAN的FIFO已经无帧可读 
        {
            const uint32_t parsed_at_ms = HAL_GetTick();

            for (auto& module : modules)
            {
                if (read_steering && module.steering.onFrame(frame))        // 此处是为了选择数据来自can1还是can2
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

    receive(can1(), true, !STEERING_ON_CAN2);   // 此处只用can1

    if constexpr (STEERING_ON_CAN2)                                             // can2宏定义失效
    {
        receive(can2(), false, true);
    }
}

bool ChassisControl::allMotorsOnline() const
{
    const uint32_t now_ms = HAL_GetTick();

    for (const auto& module : modules)
    {
        if (!module.drive_received ||
            !module.steering_received ||
            now_ms - module.drive_last_rx >=
                chassis_config::MOTOR_FEEDBACK_TIMEOUT_MS ||
            now_ms - module.steering_last_rx >=
                chassis_config::MOTOR_FEEDBACK_TIMEOUT_MS)
        {
            return false;
        }
    }

    return true;
}

void ChassisControl::stopMotors()
{
    // 恢复运行时重新建立控制时间基准。
    control_time_ready_ = false;

    auto steering_frame = modules[0].steering.newFrame();
    auto drive_frame = modules[0].drive.newFrame();

    for (auto& module : modules)
    {
        module.resetControl();

        module.steering.packCommand(steering_frame);
        module.drive.packCommand(drive_frame);
    }

    // 每个停止周期都提交零电流帧，
    // 而不是只在进入停止状态时提交一次。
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
static volatile float chassis_test_steering_rpm[4]{100, 50, 50, 50};
static volatile ChassisVelocity chassis_test_velocity{
    .vx = 0,
    .vy = 1,
    .wz = 0
};

void ChassisControl::update()
{
    updateFeedback();

    // 先处理失能，避免失能期间反复初始化模块目标。
    // if (!enabled_ || !allMotorsOnline())     // 后续可以加上如果有电机不在线,就不执行命令
    if (!enabled_)
    {
        control_time_ready_ = false;
        stopMotors();
        return;
    }

    for (auto& module : modules)
    {
        const auto raw_target = solveSwerveWheel(
            target_velocity_,
            module.config.position
        );                                          // 运动学逆解，将结果保存到对应舵轮模块，方便后续PID

        module.setTarget(raw_target);               // 此处包含了最小转向角优化处理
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

    auto drive_frame = modules[0].drive.newFrame();
    auto steering_frame = modules[0].steering.newFrame();
    bool drive_ready = false;
    bool steering_ready = false;

    for (uint32_t i = 0; i < 4; ++i)                // 遍历四个舵轮模块，对每个模块做速度闭环
    {
        auto& module = modules[i];  // 取出其中一个舵轮(转向轮+驱动轮)

        if (module.drive_received)                  // 如果驱动轮收到信号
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

        if (module.steering_received)               // 如果转向轮收到信号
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
        const bool has_command = peekChassisCommand(command); // 读取邮箱内最新的控制命令

        const bool enabled =
            has_command &&
            command.enabled &&
            (HAL_GetTick() - command.received_at_ms <
             CHASSIS_COMMAND_TIMEOUT_MS);                       //底盘使能的条件为：1.有命令 2.命令里使能底盘 3.命令未超时100ms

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
