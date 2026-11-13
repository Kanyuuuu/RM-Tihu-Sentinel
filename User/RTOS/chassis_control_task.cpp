#include "chassis_control_task.hpp"
#include "cmsis_os.h"

#include "User/RTOS/comm_service_task.hpp"

#include "User/Config/chassis_config.hpp"

#include "tim.h"

#if CHASSIS_CONTROL_MODE == CHASSIS_MODE_STEERING_SPEED

#include "User/Module/Vofa.hpp"

static_assert(
    chassis_config::STEERING_DEBUG_MODULE < 4,
    "Invalid debug module"
);

static_assert(
    Channelnum >= 16,
    "VOFA requires channels 10-15"
);

// 在调试器中修改这个变量。
// 单位为电机原始反馈坐标下的 RPM，初值为 0。
static volatile float steering_debug_target_rpm = 0.0f;

#endif

static constexpr bool STEERING_ON_CAN2 = false;

static BspCan& steeringBus()
{
    return STEERING_ON_CAN2 ? can2() : can1();
}

void ChassisControl::init()
{
    for (auto& module : modules)
    {
        if (!module.bindFeedbackMailboxes(
                steeringBus(),
                can1()))
        {
            // 电机配置与 mailbox 配置不匹配。
            Error_Handler();
            return;
        }
    }
}

void ChassisControl::updateFeedback()
{
    for (auto& module : modules)
    {
        module.updateFeedback();
    }
}

bool ChassisControl::allMotorsOnline() const
{
    const uint32_t now_ms = HAL_GetTick();

    for (const auto& module : modules)
    {
        if (!module.isOnline(now_ms))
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

    auto steering_frame = modules[0].steering().newFrame();
    auto drive_frame = modules[0].drive().newFrame();

    for (auto& module : modules)
    {
        module.resetControl();

        module.steering().writeCommandTo(steering_frame);
        module.drive().writeCommandTo(drive_frame);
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

void ChassisControl::update()
{
    updateFeedback();

#if CHASSIS_CONTROL_MODE == CHASSIS_MODE_STEERING_SPEED

    updateSteeringSpeedDebug();

#else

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
            module.position()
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

    auto drive_frame = modules[0].drive().newFrame();
    auto steering_frame = modules[0].steering().newFrame();
    bool drive_ready = false;
    bool steering_ready = false;

    // 本轮所有电机使用同一个时刻判断反馈是否超时。
    const uint32_t now_ms = HAL_GetTick();

    for (uint32_t i = 0; i < 4; ++i)
    {
        auto& module = modules[i];

        module.updateDriveControl(dt_s, now_ms);

        // 离线时也打包，将该电机对应的输出填为零。
        if (module.drive().writeCommandTo(drive_frame))
        {
            drive_ready = true;
        }

        module.updateSteeringControl(dt_s, now_ms);

        if (module.steering().writeCommandTo(steering_frame))
        {
            steering_ready = true;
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

#endif
}


static ChassisControl chassis;
static volatile uint32_t chassis_no_delay_count = 0;

extern "C" void Chassis_Control_Task(void* argument)
{
    (void)argument;
    // 初始化时明确绑定各电机的接收 mailbox。
    chassis.init();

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

#if CHASSIS_CONTROL_MODE == CHASSIS_MODE_STEERING_SPEED

void ChassisControl::updateSteeringSpeedDebug()
{
    auto& tested =
        modules[chassis_config::STEERING_DEBUG_MODULE];
    auto& pid = tested.steeringSpeedPid();

    float value = 0.0f;
    bool gains_changed = false;

    // VOFA 解析器已经拒绝 NaN 和无穷大。
    // 当前速度环只接受非负增益。
    if (vofa.takeCommand("steer.kp", value) &&
        value >= 0.0f && value != pid.kp)
    {
        pid.kp = value;
        gains_changed = true;
    }

    if (vofa.takeCommand("steer.ki", value) &&
        value >= 0.0f && value != pid.ki)
    {
        pid.ki = value;
        gains_changed = true;
    }

    if (vofa.takeCommand("steer.kd", value) &&
        value >= 0.0f && value != pid.kd)
    {
        pid.kd = value;
        gains_changed = true;
    }

    // 只有参数实际改变才复位，重复读取相同值不会清除积分。
    if (gains_changed)
    {
        pid.reset();
    }

    if (vofa.takeCommand("enable", value))
    {
        enabled_ = value >= 0.01f ? true : false;
    }

    int16_t command = 0;
    float target_rpm = 0.0f;

    if (!enabled_)
    {
        stopMotors();
    }
    else
    {
        constexpr float TIMER_TICK_HZ = 100000.0f;

        const uint32_t now_tick =
            __HAL_TIM_GET_COUNTER(&htim2);

        float dt_s = 0.0f;

        if (control_time_ready_)
        {
            dt_s = static_cast<float>(
                now_tick - last_control_tick_
            ) / TIMER_TICK_HZ;
        }

        last_control_tick_ = now_tick;
        control_time_ready_ = true;

        // 首次使能时 dt_s=0，速度控制入口会输出零电流。
        if (vofa.takeCommand("steer.rpm", value) &&
            value >= 0.0f && value != steering_debug_target_rpm)
        {
            steering_debug_target_rpm = value;
        }

        target_rpm = steering_debug_target_rpm;

        command = tested.updateSteeringSpeedControl(
            target_rpm,
            dt_s,
            HAL_GetTick()
        );

        // 创建数据区清零的控制帧。
        auto drive_frame = modules[0].drive().newFrame();
        auto steering_frame = modules[0].steering().newFrame();

        // 只填入被测电机给定，其他电机给定保持为零。
        tested.steering().writeCommandTo(steering_frame);

        can1().sendFrame(drive_frame);
        steeringBus().sendFrame(steering_frame);
    }

    const float values[] = {
        target_rpm,
        static_cast<float>(tested.steering().feedback().speed_rpm),
        static_cast<float>(command),
        pid.kp,
        pid.ki,
        pid.kd
    };

    // 10：本周期目标 RPM
    // 11：反馈 RPM
    // 12：电流给定 raw
    // 13：Kp
    // 14：Ki
    // 15：Kd
    (void)vofa.set_channels(10, values, 6);
}

#endif
