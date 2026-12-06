#include "cmsis_os.h"
#include "imu_task.hpp"
#include "task.h"

#include "User/BSP/bsp_imu_heater.hpp"

#include "User/Module/IMU.hpp"
#include "User/Module/Vofa.hpp"

#include "tim.h"

static constexpr float TARGET_TEMP_C = 40.0f;
static constexpr float RAD_TO_DEG = 57.2957795f;

static IMU imu_module{bmi088(), setImuHeaterDuty};

namespace
{
HeadingSample latest_heading{};
}

HeadingSample readImuHeading()
{
    taskENTER_CRITICAL();
    const auto sample = latest_heading;
    taskEXIT_CRITICAL();
    return sample;
}

extern "C" void IMU_Task(void* argument)
{
    (void)argument;
    
    BMI088::InitResult imu_init_result =
        BMI088::InitResult::AccelSpiError;

    imu_init_result = bmi088().init();

    if (imu_init_result != BMI088::InitResult::Ok)
    {
        setImuHeaterDuty(0.0f);

        for (;;)
        {
            osDelay(1000);
        }
    }

    uint32_t wake_tick = osKernelGetTickCount();

    for (;;)
    {
        imu_module.updateTemperature(TARGET_TEMP_C);
        imu_module.sampleMotion();

        const uint32_t motion_tick =
            __HAL_TIM_GET_COUNTER(&htim2);

        imu_module.updateGyroBias(TARGET_TEMP_C);
        imu_module.updateAttitude(motion_tick);

        const IMU::Data imu_data = imu_module.snapshot();
        const HeadingSample sample{imu_data.yaw, imu_data.gyro.z, imu_data.sample_time_ms,
                                   imu_data.attitude_valid};
        taskENTER_CRITICAL();
        latest_heading = sample;
        taskEXIT_CRITICAL();

        // // 保留必要的调试显示，角度单位为度。
        // vofa.set(0, imu_data.temperature_c);
        // vofa.set(1, TARGET_TEMP_C);
        // vofa.set(3, imu_data.roll * RAD_TO_DEG);
        // vofa.set(4, imu_data.pitch * RAD_TO_DEG);
        // vofa.set(5, imu_data.yaw * RAD_TO_DEG);
        // vofa.set(8, imu_data.attitude_valid ? 1.0f : 0.0f);

        wake_tick += pdMS_TO_TICKS(5);
        osDelayUntil(wake_tick);
    }
}

