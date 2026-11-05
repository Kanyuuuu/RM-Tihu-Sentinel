#include "main.h"
#include "App.h"
#include "stm32f4xx_hal_tim.h"
#include "usart.h"
#include "tim.h"

#include "User/BSP/bsp_uart.hpp"

#include "User/Device/GM6020.hpp"
#include "User/Device/M3508.hpp"
#include "User/Device/bmi088.hpp"

#include "User/Module/Vofa.hpp"

#include "User/RTOS/imu_task.hpp"

#include <cstdint>
#include <stdio.h>

#include "cmsis_os.h"


#include "User/Control/pid.hpp"
#include <atomic>

static constexpr float M3508_GEAR_RATIO = 3591.0f / 187.0f;

// 输入：C620反馈的转子原始rpm；输出：电流指令原始值。
// 当前仅电机+原装减速箱、无外部负载的实测参数；周期1ms，积分乘dt。
PID speed_pid{5.0f, 20.0f, 0.0f, 3000.0f};

// 转子rpm；约等于原来的减速箱输出轴20rpm。
static constexpr float TARGET_ROTOR_RPM = 200.f;
static std::atomic<int16_t> current_cmd_debug{0};

static GM6020 motor4{4};
static M3508 motor1{2};

BMI088& bmi088()
{
    static BMI088 instance(accel_spi, gyro_spi);
    return instance;
}

BMI088::InitResult imu_init_result =
    BMI088::InitResult::AccelSpiError;

// 调试时观察。
volatile uint8_t imu_accel_id = 0;
volatile uint8_t imu_gyro_id = 0;

void setup()
{
    BspCan::init_filter();
    vofa.link(&huart6);

    (void)can1();
    (void)can2();

    imu_init_result = bmi088().init();

    imu_accel_id = bmi088().accelChipId();
    imu_gyro_id = bmi088().gyroChipId();

    HAL_TIM_Base_Start(&htim10);
    HAL_TIM_PWM_Start(&htim10, TIM_CHANNEL_1);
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


extern "C" void Safety_Monitor_Task(void *argument)
{
    uint32_t wake_tick = osKernelGetTickCount();

    for(;;)
    {
        wake_tick += pdMS_TO_TICKS(10);
        osDelayUntil(wake_tick);
    }
}

extern "C" void StartVofaTask(void *argument)
{
    uint32_t wake_tick = osKernelGetTickCount();

    for (;;)
    {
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
