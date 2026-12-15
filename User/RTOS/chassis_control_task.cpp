#include "chassis_control_task.hpp"

#include <cmath>

#include "cmsis_os.h"
#include "main.h"

#include "User/App/board.hpp"
#include "User/Module/chassis.hpp"
#include "User/Platform/sync.hpp"
#include "User/RTOS/imu_task.hpp"
#if defined(CHASSIS_MOTION_TRACE) && defined(CHASSIS_ODOMETRY_TRACE)
#error "CHASSIS_MOTION_TRACE and CHASSIS_ODOMETRY_TRACE cannot be enabled simultaneously"
#endif
#ifdef CHASSIS_MOTION_TRACE
#include "User/Debug/chassis_motion_trace.hpp"
#endif
#ifdef CHASSIS_ODOMETRY_TRACE
#include "User/Debug/chassis_odometry_trace.hpp"
#endif
#include "User/Platform/time.hpp"
#include "User/RTOS/comm_service_task.hpp"

namespace
{
BspCan& busOf(chassis_config::modules::CanBus bus)
{
    return bus == chassis_config::modules::CanBus::Can1 ? board::can1() : board::can2();
}

Chassis chassis{
    busOf(chassis_config::modules::STEERING_BUS),
    busOf(chassis_config::modules::DRIVE_BUS),
    chassis_config::modules::MODULES
};

// 与 Chassis 平级静态组合（不占任务栈），使用独立计时器确保 NoForce 推车时照常计程。
ChassisOdometry odometry{chassis_config::odometry::CONFIG};
platform::TickDeltaTimer odom_timer{chassis_config::timing::CONTROL_INTERVAL_TIMEOUT_MS};
platform::LatestValue<OdometryState> odometry_mailbox;
platform::LatestValue<OdometryPose> odometry_reset_mailbox;
platform::LatestValue<ChassisStatus> chassis_status_mailbox;
platform::LatestValue<TaskHeartbeat> chassis_heartbeat_mailbox;

// 消费 VOFA 功率调试指令，运行期实时生效：
// power.en > 0.5 开启限功，<= 0.5 关闭；power.lim > 0 设定模拟上限（W），<= 0 恢复默认上限。
void updatePowerInputFromVofa(power_limiter::PowerInput& power_input)
{
    float value = 0.0f;
    if (board::vofa().takeCommand("power.en", value) && std::isfinite(value))
    {
        power_input.enabled = (value > 0.5f);
    }
    if (board::vofa().takeCommand("power.lim", value) && std::isfinite(value))
    {
        power_input.power_limit_w = (value > 0.0f) ? value : 0.0f;
    }
}

void processOdometryResetRequests()
{
    OdometryPose reset_pose{};
    if (odometry_reset_mailbox.take(reset_pose))
    {
        odometry.resetPose(reset_pose);
    }

    float vofa_odom_rst = 0.0f;
    if (board::vofa().takeCommand("odom.rst", vofa_odom_rst) &&
        std::isfinite(vofa_odom_rst) && vofa_odom_rst > 0.5f)
    {
        odometry.resetPose({});
    }
}
}
static volatile uint32_t chassis_no_delay_count = 0;

bool peekChassisOdometry(OdometryState& state)
{
    return odometry_mailbox.peek(state);
}

void requestChassisOdometryReset(const OdometryPose& pose)
{
    odometry_reset_mailbox.publish(pose);
}

bool peekChassisStatus(ChassisStatus& status)
{
    return chassis_status_mailbox.peek(status);
}

TaskHeartbeat readChassisHeartbeat()
{
    TaskHeartbeat hb{};
    (void)chassis_heartbeat_mailbox.peek(hb);
    return hb;
}

extern "C" void Chassis_Control_Task(void* argument)
{
    (void)argument;
    // 初始化时明确绑定各电机的接收 mailbox。
    if (!chassis.init())
    {
        Error_Handler();
        return;
    }

    constexpr uint32_t PERIOD_TICKS = pdMS_TO_TICKS(chassis_config::timing::CONTROL_PERIOD_MS);
    static_assert(PERIOD_TICKS > 0);
    uint32_t wake_tick = osKernelGetTickCount();

    ArbiterResult arbitrated{};
    power_limiter::PowerInput power_input{};
    power_input.enabled = chassis_config::power::ENABLED_BY_DEFAULT;

    for (;;)
    {
        // 接收仲裁后的底盘请求，保留原始来源时间戳与新鲜度标志。
        (void)takeChassisCommand(arbitrated);

        // 没有读到请求时，也继续执行控制周期。
        chassis.updateFeedback();

        // 在读取反馈与外部样本之后取时，避免新样本的时间戳晚于检查时刻。
        const HeadingSample heading = readImuHeading();
        const GimbalYawSample gimbal_yaw = readGimbalYaw();
        const uint32_t now_ms = platform::nowMs();
        const uint32_t now_tick = platform::highResTick();

        // 独立更新里程计与打滑检测（即使底盘处于 NoForce 无力状态也连续工作）。
        processOdometryResetRequests();
        const auto wheel_estimate = chassis.measuredVelocityEstimate(now_ms);
        const float odom_dt_s = odom_timer.step(now_tick);
        const auto& odom_state = odometry.update(wheel_estimate, heading, now_ms, odom_dt_s);
        odometry_mailbox.publish(odom_state);

        // 控制侧独立二次超时兜底，防止通信任务停滞时继续沿用旧命令。
        const uint32_t active_timeout_ms =
            (arbitrated.active_source == CommandSource::AutoNav)
                ? chassis_config::arbiter::AUTO_CMD_TIMEOUT_MS
                : chassis_config::timing::COMMAND_TIMEOUT_MS;
        if (arbitrated.command_fresh &&
            (now_ms - arbitrated.command.received_at_ms >= active_timeout_ms))
        {
            arbitrated.command_fresh = false;
        }

        updatePowerInputFromVofa(power_input);

        const auto currents = chassis.runControlCycle(ChassisCycleInput{
            .command = arbitrated.command,
            .command_fresh = arbitrated.command_fresh,
            .now_ms = now_ms,
            .now_tick = now_tick,
            .heading = heading,
            .gimbal_yaw = gimbal_yaw,
            .power = power_input,
            .wheel_estimate = wheel_estimate
        });
        const auto output = chassis.sendOutput(currents, now_ms);

        chassis.updateStatus(arbitrated.command, arbitrated.command_fresh, now_ms, output);
        const ChassisStatus current_status = chassis.status();
        chassis_status_mailbox.publish(current_status);
        chassis_heartbeat_mailbox.publish(TaskHeartbeat{.last_ms = now_ms, .seen = true});
#ifdef CHASSIS_MOTION_TRACE
        const auto wheel_vel = wheel_estimate
            ? std::optional<ChassisVelocity>{wheel_estimate->velocity}
            : std::nullopt;
        publishChassisMotion(current_status, heading, wheel_vel, now_ms);
#endif
#ifdef CHASSIS_ODOMETRY_TRACE
        publishChassisOdometry(odom_state);
#endif

        wake_tick += PERIOD_TICKS;

        if (osDelayUntil(wake_tick) != osOK)
        {
            chassis_no_delay_count = chassis_no_delay_count + 1U;
            osDelay(PERIOD_TICKS);
            wake_tick = osKernelGetTickCount();
        }
    }
}
