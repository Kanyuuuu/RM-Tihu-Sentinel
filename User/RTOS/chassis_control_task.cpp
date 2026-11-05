#include "chassis_control_task.hpp"

void ChassisControl::updateFeedback()
{
    CanFrame frame;

    while (can1().recvFrame(frame))
    {
        for (auto& module : modules)
        {
            if (module.steering.onFrame(frame))
            {
                module.steering_received = true;
                module.steering_last_rx = HAL_GetTick();
            }

            if (module.drive.onFrame(frame))
            {
                module.drive_received = true;
                module.drive_last_rx = HAL_GetTick();
            }
        }
    }
}

bool ChassisControl::allMotorsOnline() const
{
    constexpr uint32_t timeout_ms = 20;  // 暂定，后续根据反馈周期调整
    uint32_t now = HAL_GetTick();

    for (const auto& module : modules)
    {
        if (!module.steering_received ||
            now - module.steering_last_rx > timeout_ms)
        {
            return false;
        }

        if (!module.drive_received ||
            now - module.drive_last_rx > timeout_ms)
        {
            return false;
        }
    }

    return true;
}

void ChassisControl::stopMotors()
{
    CanFrame steering_frame{0x1FE, 8};  // 1～4 号 GM6020
    CanFrame drive_frame{0x200, 8};     // 1～4 号 M3508

    for (auto& module : modules)
    {
        module.steering.setCurrentRaw(0);
        module.steering.packCommand(steering_frame);

        module.drive.setCurrentRaw(0);
        module.drive.packCommand(drive_frame);
    }

    can1().sendFrame(steering_frame);
    can1().sendFrame(drive_frame);
}

void ChassisControl::setTargetVelocity(ChassisVelocity velocity)
{
    target_velocity_ = velocity;
}


/*
    底盘任务：
    1.读取电机当前反馈
    2.正运动学获取当前状态
    3.接收运动指令
    4.当前状态 vs 目标状态。做底盘位置闭环，输出速度量纲
    5.逆运动学解算速度，得到目标轮速＋角度（这一步包含舵向最小角度处理）
    6.驱动轮速度闭环+舵向轮位置闭环，输出目标电流raw值
    7.can发送电流raw值给电调闭电流环
*/

void ChassisControl::update()
{
    // 先更新八个电机的反馈
    updateFeedback();

    // 有电机离线，就不继续计算底盘控制
    if (!enabled_ || !allMotorsOnline())
    {
        stopMotors();
        return;
    }

    chassis.setTargetVelocity({0.5f, 0.0f, 0.0f});  // 示例：向前 0.5 m/s

}


extern "C" void Chassis_Control_Task(void *argument)
{
    uint32_t wake_tick = osKernelGetTickCount();

    for(;;)
    {
        wake_tick += pdMS_TO_TICKS(2);
        osDelayUntil(wake_tick);
    }
}

