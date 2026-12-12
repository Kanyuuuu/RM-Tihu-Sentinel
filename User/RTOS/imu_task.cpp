#include "cmsis_os.h"
#include "imu_task.hpp"

#include "User/App/board.hpp"
#include "User/Module/IMU.hpp"
#include "User/Platform/sync.hpp"
#include "User/Platform/time.hpp"

static constexpr float TARGET_TEMP_C = 40.0f;
static constexpr float RAD_TO_DEG = 57.2957795f;

static IMU imu_module{board::imuSensor(), board::setImuHeaterDuty};

namespace
{
platform::LatestValue<HeadingSample> latest_heading;
platform::LatestValue<ImuHealth> latest_imu_health;
platform::LatestValue<TaskHeartbeat> imu_heartbeat_mailbox;

ImuHealth classifyImuHealth(const IMU::Data& data)
{
    if (data.attitude_fault)
    {
        return ImuHealth::Fault;
    }
    return data.attitude_valid ? ImuHealth::Ready : ImuHealth::Calibrating;
}
}

HeadingSample readImuHeading()
{
    HeadingSample sample{};
    latest_heading.peek(sample);
    return sample;
}

ImuHealth readImuHealth()
{
    ImuHealth health = ImuHealth::Calibrating;
    (void)latest_imu_health.peek(health);
    return health;
}

TaskHeartbeat readImuHeartbeat()
{
    TaskHeartbeat hb{};
    (void)imu_heartbeat_mailbox.peek(hb);
    return hb;
}

extern "C" void IMU_Task(void* argument)
{
    (void)argument;
    
    BMI088::InitResult imu_init_result =
        BMI088::InitResult::AccelSpiError;

    imu_init_result = board::imuSensor().init();

    if (imu_init_result != BMI088::InitResult::Ok)
    {
        board::setImuHeaterDuty(0.0f);
        latest_imu_health.publish(ImuHealth::InitFailed);

        // IMU 硬件初始化失败时仍保持任务心跳，让安全监控报紫灯+故障音而不触发看门狗无限重启。
        for (;;)
        {
            imu_heartbeat_mailbox.publish(TaskHeartbeat{
                .last_ms = platform::nowMs(),
                .seen = true
            });
            osDelay(pdMS_TO_TICKS(100));
        }
    }

    constexpr uint32_t PERIOD_TICKS = pdMS_TO_TICKS(5);
    static_assert(PERIOD_TICKS > 0);
    uint32_t wake_tick = osKernelGetTickCount();

    for (;;)
    {
        imu_module.updateTemperature(TARGET_TEMP_C, platform::nowMs());
        imu_module.sampleMotion(platform::nowMs());

        const uint32_t motion_tick = platform::highResTick();

        imu_module.updateGyroBias(TARGET_TEMP_C);
        imu_module.updateAttitude(motion_tick);

        const IMU::Data imu_data = imu_module.snapshot();
        const HeadingSample sample{imu_data.yaw, imu_data.gyro.z, imu_data.sample_time_ms,
                                   imu_data.attitude_valid};
        latest_heading.publish(sample);
        latest_imu_health.publish(classifyImuHealth(imu_data));
        imu_heartbeat_mailbox.publish(TaskHeartbeat{
            .last_ms = platform::nowMs(),
            .seen = true
        });

        // // 保留必要的调试显示，角度单位为度。
        // vofa.set(0, imu_data.temperature_c);
        // vofa.set(1, TARGET_TEMP_C);
        // vofa.set(3, imu_data.roll * RAD_TO_DEG);
        // vofa.set(4, imu_data.pitch * RAD_TO_DEG);
        // vofa.set(5, imu_data.yaw * RAD_TO_DEG);
        // vofa.set(8, imu_data.attitude_valid ? 1.0f : 0.0f);

        wake_tick += PERIOD_TICKS;
        if (osDelayUntil(wake_tick) != osOK)
        {
            osDelay(PERIOD_TICKS);
            wake_tick = osKernelGetTickCount();
        }
    }
}

