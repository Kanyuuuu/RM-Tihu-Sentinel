#include "User/App/app_entry.h"
#include "cmsis_os.h"
#include "tim.h"
#include "User/Config/dm4310_debug_config.hpp"
#include "User/Debug/motor_tuning_sample.hpp"
#include "User/Device/DR16.hpp"
#include "User/RTOS/vofa_task.hpp"

#include <cstdint>
#include <numbers>
#include <optional>

struct Dm4310Watch
{
    volatile float target_rpm = 0;      // VOFA 已使能时也可通过 Live Watch 给定
    float actual_rpm = 0;
    float torque_command_nm = 0;
    float actual_torque_nm = 0;
    float position_rad = 0;
    uint8_t mos_temperature_c = 0;
    uint8_t rotor_temperature_c = 0;
    uint8_t status = 0xFF;              // 0xFF 等待首次反馈，0 失能，1 使能
    bool ready = false;
    bool remote_online = false;
    bool request_enabled = false;
    uint32_t rx_valid = 0;
    uint32_t rx_rejected = 0;
    uint32_t tx_failed = 0;
    uint32_t last_rx_ms = 0;
};

Dm4310Watch dm4310_watch{};

namespace
{
using namespace dm4310_debug_config;
DM4310 motor{MOTOR};
PID speed_pid{SPEED_PI};
constexpr auto names = tuning_input::DRIVE_SPEED;

void readRemote()
{
    static std::optional<uint32_t> last_rx_ms;
    BspUart::RxData data{};
    for (uint16_t i = 0; i < BspUart::QUEUE_LENGTH && uart3().receive(data); ++i)
    {
        if (dr16.parse(data.data, data.length))
            last_rx_ms = data.received_at_ms;
    }
    if (last_rx_ms && HAL_GetTick() - *last_rx_ms >= REMOTE_TIMEOUT_MS)
        last_rx_ms.reset();
    dm4310_watch.remote_online = last_rx_ms.has_value();
}

void updateGains()
{
    const float kp = tuning_input::readGain(names.kp, speed_pid.kp);
    const float ki = tuning_input::readGain(names.ki, speed_pid.ki);
    const float kd = tuning_input::readGain(names.kd, speed_pid.kd);
    if (kp != speed_pid.kp || ki != speed_pid.ki || kd != speed_pid.kd)
    {
        speed_pid.kp = kp;
        speed_pid.ki = ki;
        speed_pid.kd = kd;
        speed_pid.reset();
        dm4310_watch.torque_command_nm = 0.0f;
    }
}

// 返回相邻有效反馈的间隔。收到首帧前或本轮没有新样本时不积分。
uint32_t readFeedback(CanRxSlot& slot)
{
    CanRxFrame rx{};
    if (!slot.dequeue(rx))
        return 0;
    if (!motor.parseFeedbackFrame(rx.frame))
    {
        ++dm4310_watch.rx_rejected;
        return 0;
    }

    const uint32_t dt_ms = dm4310_watch.status == 0xFF ? 0 : rx.received_at_ms - dm4310_watch.last_rx_ms;
    const auto& feedback = motor.feedback();
    dm4310_watch.status = feedback.status;
    dm4310_watch.actual_rpm = feedback.velocity_rad_s * (30.0f / std::numbers::pi_v<float>);
    dm4310_watch.actual_torque_nm = feedback.torque_nm;
    dm4310_watch.position_rad = feedback.position_rad;
    dm4310_watch.mos_temperature_c = feedback.mos_temperature_c;
    dm4310_watch.rotor_temperature_c = feedback.rotor_temperature_c;
    dm4310_watch.last_rx_ms = rx.received_at_ms;
    ++dm4310_watch.rx_valid;
    return dt_ms;
}

bool nextFrame(CanFrame& tx, uint32_t dt_ms, bool online, tuning_input::SpeedRequest request)
{
    const auto status = dm4310_watch.status;
    if (request.enabled && status == 1)
    {
        if (dt_ms != 0)
            dm4310_watch.torque_command_nm = speed_pid.update(
                request.rpm, dm4310_watch.actual_rpm, dt_ms * 0.001f);
        return motor.makeMitFrame(tx, {.torque_nm = dm4310_watch.torque_command_nm});
    }

    speed_pid.reset();
    dm4310_watch.torque_command_nm = 0;
    if (request.enabled)
        return motor.makeActionFrame(tx, DM4310::Action::Enable);
    if (status == 0xFF || (online && status == 0))
        return motor.makeStatusRequest(tx);
    return motor.makeActionFrame(tx, DM4310::Action::Disable);
}

void controlCycle(BspCan& can, CanRxSlot& slot)
{
    static bool tx_ok = true;
    const uint8_t previous_status = dm4310_watch.status;
    const uint32_t dt_ms = readFeedback(slot);
    readRemote();
    updateGains();

    const auto& rc = dr16.getNormalizedRC();
    const auto input = tuning_input::read(names.rpm, rc.right_y * MAX_RPM);
    const uint8_t status = dm4310_watch.status;
    const bool online = status != 0xFF && HAL_GetTick() - dm4310_watch.last_rx_ms <= FEEDBACK_TIMEOUT_MS;
    const bool permitted = dm4310_watch.remote_online && rc.s2 == DR16Receiver::SW_MID &&
                           online && status <= 1 && dt_ms <= FEEDBACK_TIMEOUT_MS &&
                           !(previous_status == 1 && status == 0) && tx_ok;
    const float previous_rpm = dm4310_watch.target_rpm;
    auto request = tuning_input::readSpeedRequest(input, permitted, MAX_RPM,
        {dm4310_watch.request_enabled, previous_rpm});
    if (input.changed)
    {
        speed_pid.reset();
        dm4310_watch.torque_command_nm = 0.0f;
    }

    CanFrame tx;
    tx_ok = nextFrame(tx, dt_ms, online, request) && can.sendFrame(tx);
    if (!tx_ok)
    {
        ++dm4310_watch.tx_failed;
        request = {};
        dm4310_watch.torque_command_nm = 0.0f;
        speed_pid.reset();
    }
    dm4310_watch.request_enabled = request.enabled;
    if (request.rpm != previous_rpm)
        dm4310_watch.target_rpm = request.rpm;
    publishMotorTuning({
        .target = request.rpm,
        .measured = dm4310_watch.actual_rpm,
        .feedback_effort = dm4310_watch.actual_torque_nm,
        .target_rpm = request.rpm,
        .feedback_rpm = dm4310_watch.actual_rpm,
        .command_effort = dm4310_watch.torque_command_nm,
        .active = request.enabled && status == 1,
        .source = input.source,
        .online = online
    }, speed_pid);
}
}

void appSetup()
{
    // FreeRTOS 的运行时间统计使用 TIM2。
    if (HAL_TIM_Base_Start(&htim2) != HAL_OK || BspCan::startBuses() != BspCan::StartResult::Ok)
        Error_Handler();
    initVofaUart();
    tuning_input::registerCommand(dm4310_debug_config::DEFAULT_INPUT_SOURCE);
    tuning_input::registerSpeedCommands(names);
}

extern "C" void Chassis_Control_Task(void*)
{
    using namespace dm4310_debug_config;
    BspCan& can = bus();
    CanRxSlot* slot = can.openMailbox(motor.feedbackId());
    dm4310_watch.ready = slot != nullptr && motor.validConfig();
    if (!dm4310_watch.ready)
        osThreadExit();
    if (!uart3().startReceive())
        Error_Handler();

    constexpr uint32_t period_ticks = pdMS_TO_TICKS(PERIOD_MS);
    static_assert(period_ticks > 0);
    uint32_t wake_tick = osKernelGetTickCount();

// 电机使能
CanFrame en_frame(0x01, 8);
const uint8_t en_data[8] = {
    0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFC
};
memcpy(en_frame.data, en_data, 8);

// 电机运动：MIT 模式，目标速度 50 RPM
CanFrame work_frame(0x01, 8);

const uint8_t work_data[8] = {
    0x7F, 0xFF, 0x96, 0x40,
    0x00, 0x19, 0x97, 0xFF
};

memcpy(work_frame.data, work_data, 8);

// 电机失能
CanFrame stop_frame(0x01, 8);
const uint8_t stop_data[8] = {
    0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFD
};
memcpy(stop_frame.data, stop_data, 8);
    can.sendFrame(en_frame);
    for (;;)
    {
        can.sendFrame(work_frame);
        // controlCycle(can, *slot);
        wake_tick += period_ticks;
        if (osDelayUntil(wake_tick) != osOK)
            wake_tick = osKernelGetTickCount();
    }
}
