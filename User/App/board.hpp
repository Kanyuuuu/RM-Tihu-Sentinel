#pragma once

#include "User/BSP/bsp_can.hpp"
#include "User/BSP/bsp_uart.hpp"
#include "User/Device/DR16.hpp"
#include "User/Device/bmi088.hpp"
#include "User/Module/Vofa.hpp"

namespace board
{
// 板级外设总线（按板子实际用途命名）
BspCan& can1();
BspCan& can2();
BspUart& remoteUart();  // USART3 (DBUS / DR16)
BspUart& vofaUart();    // USART6 (VOFA+)

// 板级公共设备与模块实例（文件作用域静态构造，无延迟初始化竞态）
BMI088& imuSensor();
DR16Receiver& remote();
Vofa& vofa();

// 统一启动所有 App 共用的基础外设（DWT、TIM2、CAN1/2、VOFA 串口绑定与回调订阅）。
[[nodiscard]] bool initBasePeripherals();

// IMU 加热片（TIM10 CH1），占空比范围为 0.0f～0.5f。
void startImuHeater();
void setImuHeaterDuty(float duty);
}  // namespace board
