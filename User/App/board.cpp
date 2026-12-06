#include "User/App/board.hpp"

#include <cstdint>

#include "main.h"
#include "spi.h"
#include "tim.h"

#include "User/BSP/bsp_spi.hpp"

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
    return ::uart6();
}

BMI088& imuSensor()
{
    return imu_sensor;
}

DR16Receiver& remote()
{
    return dr16_receiver;
}

Vofa& vofa()
{
    return vofa_channel;
}

bool initBasePeripherals()
{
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
}  // namespace board
