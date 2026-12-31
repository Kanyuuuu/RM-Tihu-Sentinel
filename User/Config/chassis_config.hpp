#pragma once

#include <array>
#include <cstdint>
#include <numbers>
#include "User/Algorithm/chassis_odometry.hpp"
#include "User/Algorithm/swerve_kinematics.hpp"
#include "User/Control/pid.hpp"
#include "User/Control/power_limiter.hpp"
#include "User/Device/M3508.hpp"
#include "User/Module/safety_monitor.hpp"

namespace chassis_config
{
namespace geometry
{
// 沿用当前工程的尺寸占位值，实车装配后确认。
inline constexpr float WHEELBASE_M = 0.318f;
inline constexpr float TRACK_WIDTH_M = 0.318f;

// 尚未确定，0 表示未配置。
// 后续接入速度换算前必须检查 > 0。
inline constexpr float WHEEL_RADIUS_M = 0.048f;

// 沿用当前 M3508 驱动中的原装减速箱参数。
inline constexpr float DRIVE_GEAR_RATIO = M3508::GEAR_RATIO_P19;

inline constexpr float HALF_LENGTH_M = WHEELBASE_M * 0.5f;
inline constexpr float HALF_WIDTH_M = TRACK_WIDTH_M * 0.5f;
}

namespace control
{
// 全局默认基准 PID（SwerveModuleConfig 未显式填写某环时自动沿用此处）。
// 转子 RPM → 电流协议原始值。
inline constexpr PidDefaults DRIVE_SPEED{21.0f, 1.0f, 0.0f, 10000.0f};
inline constexpr PidDefaults STEERING_SPEED{25.0f, 10.0f, 0.0f, 10000.0f};
// 舵角 rad → 舵向角速度 rad/s。
inline constexpr PidDefaults STEERING_ANGLE{60.0f, 0.0f, 0.2f, 30.0f};
inline constexpr float WHEEL_STOP_SPEED_MPS = 0.01f;
inline constexpr float MAX_WHEEL_SPEED_MPS = 2.5f;  // 四轮统一等比缩放上限，m/s（对齐 M3508 19:1 + 48 mm 轮 24 V 负载上限）
inline constexpr float STEERING_FLIP_HYSTERESIS_RAD =
    5.0f * std::numbers::pi_v<float> / 180.0f;      // 90° 就近翻转滞回带（5°）
// 驱动速度随舵角误差的余弦衰减阶数（1: cos, 2: cos², 3: cos³；默认 3 抑制大误差搓胎与横偏）。
inline constexpr uint8_t DRIVE_ALIGNMENT_COS_POWER = 3;
static_assert(DRIVE_ALIGNMENT_COS_POWER >= 1 && DRIVE_ALIGNMENT_COS_POWER <= 4);
inline constexpr float LINEAR_ACCEL_MPS2 = 3.0f;    // 平移合成加速度上限，m/s²
inline constexpr float YAW_ACCEL_RAD_S2 = 6.0f;     // 旋转角加速度上限，rad/s²
}
}  // namespace chassis_config

// 一个安装位置对应一条配置，不保存运行状态。
struct SwerveModuleConfig
{
    // 模块相对底盘中心的位置，车体系，单位 m。
    WheelPosition position;

    uint8_t steering_id;
    uint8_t drive_id;

    // 轮组朝向车头时的舵向编码器读数。
    uint16_t steering_zero_raw;

    // 编码器增大对应轮组逆时针：+1；反之：-1。
    int8_t steering_direction;

    // 电机正转对应轮组定义的正向行驶：+1；反之：-1。
    int8_t drive_direction;

    // 各轮独立三环 PID（未显式覆写时自动使用 chassis_config::control 默认基准）。
    PidDefaults drive_speed_pid = chassis_config::control::DRIVE_SPEED;
    PidDefaults steering_speed_pid = chassis_config::control::STEERING_SPEED;
    PidDefaults steering_angle_pid = chassis_config::control::STEERING_ANGLE;
};

namespace chassis_config
{
namespace modules
{
enum class CanBus { Can1, Can2 };
inline constexpr CanBus DRIVE_BUS = CanBus::Can2;
inline constexpr CanBus STEERING_BUS = CanBus::Can1;

// 索引固定为左前、右前、右后、左后。
// ID 是通信地址，不由索引推算；三环 PID 默认共用 chassis_config::control 基准，需单轮微调时再按需覆写。
inline constexpr std::array<SwerveModuleConfig, 4> MODULES = {{
    // 0：左前
    {
        .position = {+geometry::HALF_LENGTH_M, +geometry::HALF_WIDTH_M},
        .steering_id = 4,
        .drive_id = 4,
        .steering_zero_raw = 3772,
        .steering_direction = -1,
        .drive_direction = +1
    },

    // 1：右前
    {
        .position = {+geometry::HALF_LENGTH_M, -geometry::HALF_WIDTH_M},
        .steering_id = 3,
        .drive_id = 3,
        .steering_zero_raw = 3069,
        .steering_direction = -1,
        .drive_direction = -1
    },

    // 2：右后
    {
        .position = {-geometry::HALF_LENGTH_M, -geometry::HALF_WIDTH_M},
        .steering_id = 2,
        .drive_id = 2,
        .steering_zero_raw = 3680,
        .steering_direction = -1,
        .drive_direction = -1
    },

    // 3：左后
    {
        .position = {-geometry::HALF_LENGTH_M, +geometry::HALF_WIDTH_M},
        .steering_id = 1,
        .drive_id = 1,
        .steering_zero_raw = 4441,
        .steering_direction = -1,
        .drive_direction = +1
    }
}};
}

namespace tuning
{
// 3508 输出轴角度 deg → 输出轴 RPM。
inline constexpr PidDefaults DRIVE_ANGLE{16.0f, 0.0f, 0.45f, 300.0f};
inline constexpr unsigned MODULE_INDEX = 1;  // 0 左前、1 右前、2 右后、3 左后
inline constexpr float DRIVE_MAX_ROTOR_RPM = 10000.0f;
inline constexpr float STEERING_MAX_ROTOR_RPM = 300.0f;
inline constexpr float CLOCK_STICK_DEADZONE = 0.08f;
}

namespace remote
{
inline constexpr float MAX_LINEAR_MPS = 3.0f;
inline constexpr float MAX_YAW_RAD_S = 10.5f;
inline constexpr float STICK_DEADZONE = 0.05f;  // 死区阈值，死区外线性重映射到 [0, 1]
}

namespace spin
{
inline constexpr float BASE_SPEED_RAD_S = 2.0f;
inline constexpr float SPEED_TRIM_RAD_S = 1.0f;
inline constexpr float MAX_SPEED_RAD_S = 10.0f;         // 小陀螺目标角速度安全上限（含 VOFA 覆盖与变速峰值），rad/s
inline constexpr float ACCEL_RAD_S2 = 2.0f;
inline constexpr float STICK_DEADZONE = 0.03f;
inline constexpr uint32_t HEADING_TIMEOUT_MS = 30;
inline constexpr float YAW_COMP_TIME_S = 0.0f;          // 小陀螺航向相位滞后前馈时间，秒（实车可调）
inline constexpr float MAX_YAW_COMP_TIME_S = 0.15f;     // 小陀螺航向相位滞后前馈时间上限，秒
static_assert(MAX_SPEED_RAD_S > 0.0f && MAX_YAW_COMP_TIME_S >= 0.0f);
// 变速小陀螺正弦调制参数：瞬时目标转速在 [1 - RATIO, 1 + RATIO] * |base| 内波动，保持同向不过零。
inline constexpr float VARIABLE_AMP_RATIO = 0.35f;      // 相对基准转速的调制幅值比例
inline constexpr float VARIABLE_MAX_AMP_RAD_S = 1.5f;   // 调制幅值绝对上限，rad/s
inline constexpr float VARIABLE_FREQ_HZ = 0.4f;         // 调制频率，Hz（周期 2.5 s）
inline constexpr float MIN_VARIABLE_BASE_RAD_S = 0.5f;  // 基准转速低于此值时不叠加变速扰动
}

namespace follow
{
// 底盘跟随云台外环：角误差 rad → 底盘目标角速度 rad/s（优先用 IMU gyro_z 做微分阻尼）。
inline constexpr PidDefaults YAW_PID{5.0f, 0.0f, 0.15f, 5.5f};
inline constexpr float DEADZONE_RAD =
    1.5f * std::numbers::pi_v<float> / 180.0f;          // 跟随角死区，防止零点微抖
inline constexpr uint32_t YAW_TIMEOUT_MS = 50;          // 云台相对偏航角样本独立超时时间，ms
}

namespace arbiter
{
// 上位机自动导航命令独立超时时间，ms。
inline constexpr uint32_t AUTO_CMD_TIMEOUT_MS = 100;
// 赛场无遥控全自动哨兵许可（默认 false 保守安全，待实车联调上位机导航时按需显式开启）。
inline constexpr bool ALLOW_AUTO_WITHOUT_REMOTE = false;
}

namespace nav26
{
// WHUT-RMers/26Navigation 直连 USB VCP 测试期协议软限幅与回报参数。
inline constexpr float MAX_LINEAR_MPS = 2.0f;
inline constexpr float MAX_YAW_RAD_S = 6.0f;
inline constexpr uint32_t FEEDBACK_PERIOD_MS = 20U;   // 50 Hz 上行保活
inline constexpr uint16_t DEFAULT_ROBOT_HP = 400U;
inline constexpr uint8_t DEFAULT_ROBOT_ID = 107U;     // 107 = 蓝方哨兵
inline constexpr uint8_t DEFAULT_GAME_PROGRESS = 4U;  // 4 = 比赛中
inline constexpr uint8_t DEFAULT_HP_REASON = 0U;
inline constexpr uint32_t RX_ERROR_HOLD_MS = 300U;    // 发生 CRC/帧错/溢出后红灯保持时长

// DT7 左上角滚轮 CH4 锁存移交参数：正拨到底保持 100 ms 进入上位机控制，锁存期间屏蔽摇杆防误碰，仅由 s2 急停 / 切 s1 / 反拨 CH4 / 断联退出。
inline constexpr float WHEEL_ENGAGE_THRESHOLD = 0.7f;
inline constexpr float WHEEL_RELEASE_THRESHOLD = -0.5f;
inline constexpr float WHEEL_NEUTRAL_THRESHOLD = 0.2f;
inline constexpr uint32_t WHEEL_ENGAGE_HOLD_MS = 100U;
inline constexpr float STICK_CENTER_THRESHOLD = 0.15f;
}

namespace heading_hold
{
// 直线行驶 IMU 航向保持外环：航向误差 rad → 纠偏角速度 rad/s（仅命令显式开启 heading_hold 时介入）。
inline constexpr PidDefaults YAW_PID{3.0f, 0.0f, 0.15f, 1.5f};
inline constexpr float DEADZONE_RAD =
    1.5f * std::numbers::pi_v<float> / 180.0f;          // 航向纠偏死区
inline constexpr float WZ_CMD_DEADZONE_RAD_S = 0.05f;   // 旋转指令大于此值时立即释放航向锁
inline constexpr float SETTLE_GYRO_RAD_S = 0.10f;       // 松杆后等 |gyro_z| 沉降至此值以内再锁存航向
inline constexpr float LINEAR_ACTIVE_MPS = 0.05f;       // 线速度高于此值才视为直行并锁存航向
}

namespace x_lock
{
// 高速切入 X-Lock 时先减速至此阈值以下再掰 45° X 型，防止高速急甩或打齿。
inline constexpr float ENTER_LINEAR_MPS = 0.15f;
inline constexpr float ENTER_YAW_RAD_S = 0.30f;
// 指令与实测速度同时满足阈值的连续控制周期数。
inline constexpr uint32_t XLOCK_CONFIRM_CYCLES = 3U;
static_assert(XLOCK_CONFIRM_CYCLES > 0U);
}

namespace safety
{
inline constexpr uint8_t MOTOR_OVER_TEMP_C = 85;     // 触发过温停机保护阈值，℃
inline constexpr uint8_t MOTOR_TEMP_RECOVER_C = 75;  // 过温保护恢复阈值（滞回防抽搐），℃
static_assert(MOTOR_TEMP_RECOVER_C < MOTOR_OVER_TEMP_C);

// 任一路连续提交失败或上拍电流帧仍积压时停机。两路连续正常提交零帧后才恢复。
inline constexpr uint32_t CAN_TX_FAILURE_LIMIT = 3U;
inline constexpr uint32_t CAN_TX_RECOVERY_CYCLES = 3U;
static_assert(CAN_TX_FAILURE_LIMIT > 0U && CAN_TX_RECOVERY_CYCLES > 0U);

inline constexpr uint32_t MONITOR_PERIOD_MS = 20;    // Safety_Monitor_Task 周期（50 Hz）
inline constexpr uint32_t KEY_DEBOUNCE_MS = 40;      // 板载 KEY 按键消抖时间，ms
inline constexpr uint32_t KEY_LONG_PRESS_MS = 1000;  // 长按切换全局静音阈值，ms

inline constexpr SafetyMonitorConfig MONITOR_CONFIG = {
    .startup_grace_ms = 3000U,
    .task_heartbeat_timeout_ms = 300U,
    .alarm_burst_limit = 2U,
    .buzzer_enabled_by_default = true,
    .buzzer_volume_duty = 0.25f  // 柔和音量占空比（与大疆原厂 41/84 ≈ 0.488 相比桌面不刺耳）
};
}

namespace power
{
// 开机默认是否启用驱动功率限制：平时地面调参默认关闭，模拟赛场通过 VOFA（power.en=1）随开随关；
// 后续接入裁判系统后，可在任务层约定收到有效裁判系统功率帧时自动启用保护。
inline constexpr bool ENABLED_BY_DEFAULT = false;
// 上位机转发功率约束样本超时时间（ms），超时后回退默认功率配置。
inline constexpr uint32_t HOST_TIMEOUT_MS = 300U;

// 情况 A：4 台转向 GM6020 独立供电不计入底盘功率检测，仅对 4 台 M3508 驱动电机限功。
// 以下为基于大疆手册的初始参数，实车接入裁判系统后按实测功率做回归标定。
inline constexpr power_limiter::DrivePowerConfig CONFIG = {
    .drive_model = {
        .max_current_a = 20.0f,
        .kt_nm_per_a = 0.3f / M3508::GEAR_RATIO_P19,
        .k1_viscous = 1.0e-5f,
        .k2_copper_ohm = 0.30f
    },
    .static_power_w = 3.0f,
    .default_power_limit_w = 100.0f,
    .fallback_limit_scale = 0.90f,
    .target_buffer_j = 35.0f,
    .buffer_kp_w_per_j = 2.0f,
    .max_surplus_boost_w = 20.0f,
    .min_available_power_w = 20.0f
};
}

namespace odometry
{
// 2D 轮-惯耦合里程计与双残差打滑检测初始配置（可按实车录波微调）。
inline constexpr OdometryConfig CONFIG = {
    .heading_timeout_ms = spin::HEADING_TIMEOUT_MS,
    .slip_wz_base_threshold_rad_s = 0.6f,
    .slip_wz_rel_ratio = 0.25f,
    .slip_kinematic_base_mps = 0.25f,
    .slip_kinematic_rel_ratio = 0.15f,
    .slip_recover_ratio = 0.6f,
    .slip_confirm_time_s = 0.02f,
    .slip_recover_time_s = 0.05f
};
}

namespace timing
{
inline constexpr uint32_t CONTROL_PERIOD_MS = 2;
inline constexpr uint32_t CONTROL_INTERVAL_TIMEOUT_MS = 20;
inline constexpr uint32_t COMMAND_TIMEOUT_MS = 100;
inline constexpr uint32_t MOTOR_FEEDBACK_TIMEOUT_MS = 20;
}
}
