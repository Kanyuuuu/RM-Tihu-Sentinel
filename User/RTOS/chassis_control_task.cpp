#include "chassis_control_task.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

#include "cmsis_os.h"
#include "main.h"

#include "User/App/board.hpp"
#include "User/Module/chassis.hpp"
#include "User/Platform/sync.hpp"
#include "User/RTOS/imu_task.hpp"
#if (defined(CHASSIS_MOTION_TRACE) + defined(CHASSIS_ODOMETRY_TRACE) + defined(CHASSIS_YAW_TRACE) + defined(CHASSIS_STEER_TRACE) + defined(CHASSIS_SPIN_TRACE) + defined(CHASSIS_NAV26_TRACE)) > 1
#error "Only one chassis VOFA trace mode can be enabled at a time"
#endif
#ifdef CHASSIS_MOTION_TRACE
#include "User/Debug/chassis_motion_trace.hpp"
#endif
#ifdef CHASSIS_ODOMETRY_TRACE
#include "User/Debug/chassis_odometry_trace.hpp"
#endif
#ifdef CHASSIS_YAW_TRACE
#include "User/Debug/chassis_yaw_trace.hpp"
#endif
#ifdef CHASSIS_STEER_TRACE
#include "User/Debug/chassis_steer_trace.hpp"
#endif
#ifdef CHASSIS_SPIN_TRACE
#include "User/Debug/chassis_spin_trace.hpp"
#endif
#ifdef CHASSIS_NAV26_TRACE
#include "User/Debug/chassis_nav26_trace.hpp"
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

struct VofaPowerOverride
{
    bool en_override = false;
    bool enabled = chassis_config::power::ENABLED_BY_DEFAULT;
    bool lim_override = false;
    float power_limit_w = 0.0f;
};

// 消费 VOFA 功率调试指令，运行期实时生效（优先级高于上位机功率约束）：
// power.en > 0.5 强制开启限功，<= 0.5 强制关闭；power.lim > 0 覆盖上限（W），<= 0 撤销上限覆盖。
void updatePowerInputFromVofa(VofaPowerOverride& vofa_power)
{
    float value = 0.0f;
    if (board::vofa().takeCommand("power.en", value) && std::isfinite(value))
    {
        vofa_power.en_override = true;
        vofa_power.enabled = (value > 0.5f);
    }
    if (board::vofa().takeCommand("power.lim", value) && std::isfinite(value))
    {
        if (value > 0.0f)
        {
            vofa_power.lim_override = true;
            vofa_power.power_limit_w = value;
        }
        else
        {
            vofa_power.lim_override = false;
            vofa_power.power_limit_w = 0.0f;
        }
    }
}

// 消费 VOFA 航向保持调试指令，运行期实时生效：
// yaw.hold: <=0.5 关，(0.5, 1.5) 仅直行锁，>=1.5 原地+直行全程锁；
// yaw.kp/ki/kd 仅接受有限非负值；yaw.step（单位 deg）仅在 yaw.hold=2 且已锁角时生效，其余状态直接丢弃防积压。
void updateHeadingHoldFromVofa(uint8_t& vofa_heading_hold_mode, Chassis& target_chassis)
{
    float value = 0.0f;
    if (board::vofa().takeCommand("yaw.hold", value) && std::isfinite(value))
    {
        if (value >= 1.5f)
        {
            vofa_heading_hold_mode = 2U;
        }
        else if (value > 0.5f)
        {
            vofa_heading_hold_mode = 1U;
        }
        else
        {
            vofa_heading_hold_mode = 0U;
        }
        target_chassis.setHeadingHoldStationary(vofa_heading_hold_mode == 2U);
    }

    const PID& pid = target_chassis.headingHoldPid();
    float kp = pid.kp;
    float ki = pid.ki;
    float kd = pid.kd;
    bool gains_changed = false;

    if (board::vofa().takeCommand("yaw.kp", value) && std::isfinite(value) && value >= 0.0f)
    {
        kp = value;
        gains_changed = true;
    }
    if (board::vofa().takeCommand("yaw.ki", value) && std::isfinite(value) && value >= 0.0f)
    {
        ki = value;
        gains_changed = true;
    }
    if (board::vofa().takeCommand("yaw.kd", value) && std::isfinite(value) && value >= 0.0f)
    {
        kd = value;
        gains_changed = true;
    }
    if (gains_changed)
    {
        (void)target_chassis.setHeadingHoldGains(kp, ki, kd);
    }

    if (board::vofa().takeCommand("yaw.step", value) &&
        std::isfinite(value) && vofa_heading_hold_mode == 2U)
    {
        constexpr float DEG_TO_RAD = std::numbers::pi_v<float> / 180.0f;
        (void)target_chassis.nudgeLockedHeading(value * DEG_TO_RAD);
    }
}

struct VofaSpinOverride
{
    bool wz_override = false;
    float wz_rad_s = 0.0f;
    bool variable_spin = false;
    bool ref_override = false;
    SpinReference reference = SpinReference::EntryYaw;
};

// 消费 VOFA 小陀螺平移调试指令，运行期实时生效：
// spin.wz: 0 恢复遥控默认值，非零覆盖基准转速并限幅 ±MAX_SPEED_RAD_S；
// spin.comp: 相位滞后前馈时间（ms，非负，上限 MAX_YAW_COMP_TIME_S）；
// spin.var: >0.5 开启变速小陀螺，<=0.5 关闭；
// spin.ref: <=0.5 EntryYaw（默认），(0.5, 1.5) WorldYaw，>=1.5 重锚当前航向为 WorldYaw 零点。
void updateSpinTuningFromVofa(VofaSpinOverride& vofa_spin,
                              Chassis& target_chassis,
                              const HeadingSample& heading,
                              uint32_t now_ms)
{
    using namespace chassis_config::spin;
    float value = 0.0f;
    if (board::vofa().takeCommand("spin.wz", value) && std::isfinite(value))
    {
        if (std::fabs(value) <= 1.0e-3f)
        {
            vofa_spin.wz_override = false;
            vofa_spin.wz_rad_s = 0.0f;
        }
        else
        {
            vofa_spin.wz_override = true;
            vofa_spin.wz_rad_s = std::clamp(value, -MAX_SPEED_RAD_S, MAX_SPEED_RAD_S);
        }
    }

    if (board::vofa().takeCommand("spin.comp", value) && std::isfinite(value) && value >= 0.0f)
    {
        (void)target_chassis.setSpinYawCompTime(value * 0.001f);
    }

    if (board::vofa().takeCommand("spin.var", value) && std::isfinite(value))
    {
        vofa_spin.variable_spin = (value > 0.5f);
    }

    if (board::vofa().takeCommand("spin.ref", value) && std::isfinite(value))
    {
        if (value >= 1.5f)
        {
            if (heading.fresh(now_ms, HEADING_TIMEOUT_MS))
            {
                (void)target_chassis.anchorSpinWorldYaw(heading.yaw_rad);
            }
            vofa_spin.ref_override = true;
            vofa_spin.reference = SpinReference::WorldYaw;
        }
        else if (value > 0.5f)
        {
            vofa_spin.ref_override = true;
            vofa_spin.reference = SpinReference::WorldYaw;
        }
        else
        {
            vofa_spin.ref_override = false;
            vofa_spin.reference = SpinReference::EntryYaw;
        }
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

uint32_t readChassisNoDelayCount()
{
    return chassis_no_delay_count;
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
    VofaPowerOverride vofa_power{};
    uint8_t vofa_heading_hold_mode = 0U;
    VofaSpinOverride vofa_spin{};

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

        updatePowerInputFromVofa(vofa_power);
        updateHeadingHoldFromVofa(vofa_heading_hold_mode, chassis);
        updateSpinTuningFromVofa(vofa_spin, chassis, heading, now_ms);

        // 上位机功率约束样本新鲜时作为基底；VOFA 手动指令拥有更高调试覆盖权。
        const protocol::HostPowerSample host_power = readHostPowerInput();
        power_limiter::PowerInput cycle_power{};
        if (host_power.fresh(now_ms, chassis_config::power::HOST_TIMEOUT_MS))
        {
            cycle_power = host_power.input;
        }
        else
        {
            cycle_power.enabled = chassis_config::power::ENABLED_BY_DEFAULT;
        }
        if (vofa_power.en_override)
        {
            cycle_power.enabled = vofa_power.enabled;
        }
        if (vofa_power.lim_override)
        {
            cycle_power.power_limit_w = vofa_power.power_limit_w;
        }

        // 仅在本拍副本上叠加 VOFA 调试开关，不改写仲裁缓存，关闭时立即恢复原命令语义。
        ChassisCommand cycle_command = arbitrated.command;
        cycle_command.heading_hold = cycle_command.heading_hold || (vofa_heading_hold_mode != 0U);
        if (cycle_command.mode == ChassisMode::Spin)
        {
            if (vofa_spin.wz_override)
            {
                cycle_command.spin_speed_rad_s = vofa_spin.wz_rad_s;
            }
            cycle_command.variable_spin = cycle_command.variable_spin || vofa_spin.variable_spin;
            if (vofa_spin.ref_override)
            {
                cycle_command.spin_reference = vofa_spin.reference;
            }
        }

        const auto currents = chassis.runControlCycle(ChassisCycleInput{
            .command = cycle_command,
            .command_fresh = arbitrated.command_fresh,
            .now_ms = now_ms,
            .now_tick = now_tick,
            .heading = heading,
            .gimbal_yaw = gimbal_yaw,
            .power = cycle_power,
            .wheel_estimate = wheel_estimate
        });
        const auto output = chassis.sendOutput(currents, now_ms);

        chassis.updateStatus(cycle_command, arbitrated.command_fresh, now_ms, output);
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
#ifdef CHASSIS_YAW_TRACE
        const auto wheel_vel = wheel_estimate
            ? std::optional<ChassisVelocity>{wheel_estimate->velocity}
            : std::nullopt;
        publishChassisYaw(
            current_status,
            heading,
            wheel_vel,
            chassis.headingHoldPid(),
            vofa_heading_hold_mode,
            cycle_command.velocity.wz,
            now_ms);
#endif
#ifdef CHASSIS_STEER_TRACE
        publishChassisSteer(chassis.steeringAngles(now_ms));
#endif
#ifdef CHASSIS_SPIN_TRACE
        const auto wheel_vel = wheel_estimate
            ? std::optional<ChassisVelocity>{wheel_estimate->velocity}
            : std::nullopt;
        publishChassisSpin(
            current_status,
            heading,
            wheel_vel,
            chassis.maxSteeringErrorRad(now_ms),
            now_ms);
#endif
#ifdef CHASSIS_NAV26_TRACE
        const auto wheel_vel = wheel_estimate
            ? std::optional<ChassisVelocity>{wheel_estimate->velocity}
            : std::nullopt;
        publishChassisNav26(readNav26DebugSnapshot(), wheel_vel, now_ms);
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
