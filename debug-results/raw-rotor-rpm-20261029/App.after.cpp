#include "main.h"
#include "App.h"
#include "usart.h"

#include "User/BSP/bsp_uart.hpp"

#include "User/Device/GM6020.hpp"
#include "User/Device/M3508.hpp"
#include "User/Device/vofa.hpp"

#include <cstdint>
#include <stdio.h>

#include "cmsis_os.h"


#include "User/Control/pid.hpp"
#include <atomic>

static constexpr float M3508_GEAR_RATIO = 3591.0f / 187.0f;

// 输入：C620反馈的转子原始rpm；输出：电流指令原始值。
// 输入单位放大减速比后，增益除以同一减速比，保持原来的控制强度。
static PID speed_pid{
    250.0f / M3508_GEAR_RATIO,
    1600.0f / M3508_GEAR_RATIO,
    0.0f,
    3000.0f};

// 转子rpm；约等于原来的减速箱输出轴20rpm。
static constexpr float TARGET_ROTOR_RPM = 384.06418f;
static std::atomic<int16_t> current_cmd_debug{0};



static GM6020 motor4{4};
static M3508 motor1{2};
static VofaTx<6> vofa;

void setup()
{
    BspCan::init_filter();
    vofa.link(&huart6);

    (void)can1();
    (void)can2();
}


void loop()
{

}

static void motorControlStep()
{
    static bool have_feedback = false;
    static uint32_t last_feedback_ms = 0;

    CanFrame rx;

    while (can1().recvFrame(rx))
    {
        taskENTER_CRITICAL();
        const bool matched = motor1.onFrame(rx);
        taskEXIT_CRITICAL();

        if (matched) {
            have_feedback = true;
            last_feedback_ms = HAL_GetTick();
        }
    }

    float current_raw = 0.0f;

    // 尚未收到反馈，或超过20ms未解析到当前电机反馈时，发送零电流。
    if (have_feedback &&
        HAL_GetTick() - last_feedback_ms <= 20U)
    {
        current_raw = speed_pid.update(
            TARGET_ROTOR_RPM,
            static_cast<float>(motor1.feedback().speed_rpm),
            0.001f);
    }
    else
    {
        speed_pid.reset();
    }

    const int16_t command = static_cast<int16_t>(current_raw);

    motor1.setCurrentRaw(command);
    current_cmd_debug.store(command);

    CanFrame tx{motor1.commandId(), 8};

    if (motor1.packCommand(tx)) {
        can1().sendFrame(tx);
    }
}

extern "C" void StartPidTask(void *argument)
{
  uint32_t previousWakeTime = osKernelGetTickCount(); 

  for(;;)
  {
    motorControlStep();
    previousWakeTime += pdMS_TO_TICKS(1);
    osDelayUntil(previousWakeTime);
  }
}

extern "C" void StartVofaTask(void *argument)
{
    uint32_t wake_tick = osKernelGetTickCount();

    for (;;)
    {
        M3508::Feedback fb;

        // 只在临界区复制反馈，串口发送放在外面。
        taskENTER_CRITICAL();
        fb = motor1.feedback();
        taskEXIT_CRITICAL();

        vofa.set(0, static_cast<float>(current_cmd_debug.load()));
        vofa.set(1, static_cast<float>(fb.speed_rpm)); // 转子 rpm
        vofa.set(2, fb.speed_rpm / M3508_GEAR_RATIO); // 减速箱输出轴rpm，仅用于显示
        vofa.set(3, static_cast<float>(fb.current_raw));
        vofa.set(4, static_cast<float>(fb.temperature));
        vofa.set(5, TARGET_ROTOR_RPM); // 转子目标rpm，与通道1对比

        vofa.try_send();

        wake_tick += pdMS_TO_TICKS(5);
        osDelayUntil(wake_tick);
    }
}

extern "C"
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart == &huart3)
    {

    }
}

extern "C"
void HAL_UART_TxCpltCallback(UART_HandleTypeDef* huart)
{
    if (huart == &huart6) {
        vofa.on_tx_complete();
    }
}
