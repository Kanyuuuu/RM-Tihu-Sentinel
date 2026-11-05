#include "bsp_imu_heater.hpp"

#include "tim.h"

void setImuHeaterDuty(float duty)
{
    const uint32_t period =
        __HAL_TIM_GET_AUTORELOAD(&htim10) + 1U;

    const uint32_t compare =
        static_cast<uint32_t>(duty * static_cast<float>(period));

    __HAL_TIM_SET_COMPARE(&htim10, TIM_CHANNEL_1, compare);
}
