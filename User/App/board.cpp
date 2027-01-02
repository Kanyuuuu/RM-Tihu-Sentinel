#include "User/App/board.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "iwdg.h"
#include "main.h"
#include "spi.h"
#include "tim.h"

#include "User/BSP/bsp_spi.hpp"
#include "User/Platform/crash_handler.hpp"

namespace board
{
namespace
{
// C 板片选引脚与公共实例全部收口在装配根中。
SpiDevice accel_spi{hspi1, CS1_Accel_GPIO_Port, CS1_Accel_Pin};
SpiDevice gyro_spi{hspi1, CS1_Gyro_GPIO_Port, CS1_Gyro_Pin};
BMI088 imu_sensor{accel_spi, gyro_spi};
DR16Receiver dr16_receiver{};
Vofa vofa_channel{};
uint32_t last_buzzer_arr = 65535U;

void initDwt()
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL &= ~DWT_CTRL_CYCCNTENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    __DSB();
    __ISB();
}
}

BspCan& can1()
{
    return ::can1();
}

BspCan& can2()
{
    return ::can2();
}

BspUart& remoteUart()
{
    return ::uart3();
}

BspUart& vofaUart()
{
    return ::uart1();
}

BspUsbVcp& usbVcp()
{
    return ::usbVcp();
}

BMI088& imuSensor()
{
    return imu_sensor;
}

DR16Receiver& remote()
{
    return dr16_receiver;
}

RemoteUpdate pollRemote()
{
    auto& uart = remoteUart();
    RemoteUpdate update{};
    BspUart::RxData data{};
    bool estop_seen = false;
    for (uint16_t i = 0; i < BspUart::QUEUE_LENGTH && uart.receive(data, 0); ++i)
    {
        // 急停优先。一旦读到 S2 上/下档，本批剩余帧只排空，须等下一批有效命令才能恢复。
        if (!estop_seen && dr16_receiver.parse(data.data, data.length))
        {
            update.received_at_ms = data.received_at_ms;
            estop_seen = dr16_receiver.getNormalizedRC().s2 != DR16Receiver::SW_MID;
        }
    }

    // 批末检查，覆盖在排空过程中发生的溢出，防止积压的行驶命令生效。
    if (uart.discardIfRxInterrupted())
    {
        dr16_receiver = {};
        return {.interrupted = true};
    }
    return update;
}

Vofa& vofa()
{
    return vofa_channel;
}

bool initBasePeripherals()
{
    // 调试器暂停核心时冻结 IWDG，避免单步断点调试期间触发看门狗复位。
    __HAL_DBGMCU_FREEZE_IWDG();
    crashHandlerInitOnBoot();
    initDwt();

    // TIM2 是控制闭环和 FreeRTOS 运行统计共用的自由运行计数器。
    if (HAL_TIM_Base_Start(&htim2) != HAL_OK)
    {
        return false;
    }

    if (BspCan::startBuses() != BspCan::StartResult::Ok)
    {
        return false;
    }

    if (!vofa_channel.link(vofaUart()))
    {
        return false;
    }

    return vofaUart().subscribe(
        BspUart::TxComplete,
        &Vofa::uartEvent,
        &vofa_channel
    );
}

void startImuHeater()
{
    HAL_TIM_Base_Start(&htim10);
    HAL_TIM_PWM_Start(&htim10, TIM_CHANNEL_1);
}

void setImuHeaterDuty(float duty)
{
    const uint32_t period = __HAL_TIM_GET_AUTORELOAD(&htim10) + 1U;
    const uint32_t compare = static_cast<uint32_t>(duty * static_cast<float>(period));
    __HAL_TIM_SET_COMPARE(&htim10, TIM_CHANNEL_1, compare);
}

void setRgbLed(bool r, bool g, bool b)
{
    HAL_GPIO_WritePin(LED_R_GPIO_Port, LED_R_Pin, r ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LED_G_GPIO_Port, LED_G_Pin, g ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LED_B_GPIO_Port, LED_B_Pin, b ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void startBuzzer()
{
    last_buzzer_arr = __HAL_TIM_GET_AUTORELOAD(&htim4);
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, 0U);
    HAL_TIM_Base_Start(&htim4);
    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3);
}

void setBuzzer(float freq_hz, float volume_duty)
{
    if (!std::isfinite(freq_hz) || freq_hz <= 0.0f ||
        !std::isfinite(volume_duty) || volume_duty <= 0.0f)
    {
        __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, 0U);
        return;
    }

    // TIM4 已按 84 MHz / 84 = 1 MHz 分频配置，与大疆官方 C 板基准一致。
    constexpr float BUZZER_TICK_HZ = 1000000.0f;
    const float clamped_freq = std::clamp(freq_hz, 20.0f, 20000.0f);
    const float clamped_duty = std::clamp(volume_duty, 0.0f, 0.5f);

    const uint32_t period_ticks = static_cast<uint32_t>(
        std::lround(BUZZER_TICK_HZ / clamped_freq));
    const uint32_t arr = (period_ticks > 1U) ? (period_ticks - 1U) : 1U;
    const uint32_t ccr = static_cast<uint32_t>(
        std::lround(static_cast<float>(arr + 1U) * clamped_duty));

    if (arr != last_buzzer_arr)
    {
        __HAL_TIM_SET_AUTORELOAD(&htim4, arr);
        if (__HAL_TIM_GET_COUNTER(&htim4) > arr)
        {
            __HAL_TIM_SET_COUNTER(&htim4, 0U);
        }
        last_buzzer_arr = arr;
    }
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, ccr);
}

bool isUserKeyPressed()
{
    return HAL_GPIO_ReadPin(KEY_GPIO_Port, KEY_Pin) == GPIO_PIN_RESET;
}

void feedWatchdog()
{
    (void)HAL_IWDG_Refresh(&hiwdg);
}
}  // namespace board
