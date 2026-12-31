#pragma once

#include <optional>

#include "User/BSP/bsp_can.hpp"
#include "User/BSP/bsp_uart.hpp"
#include "User/BSP/bsp_usb_vcp.hpp"
#include "User/Device/DR16.hpp"
#include "User/Device/bmi088.hpp"
#include "User/Module/Vofa.hpp"

namespace board
{
// 板级外设总线（按板子实际用途命名）
BspCan& can1();
BspCan& can2();
BspUart& remoteUart();  // USART3 (DBUS / DR16)
BspUart& vofaUart();    // USART1 (VOFA+)
BspUsbVcp& usbVcp();    // USB OTG FS CDC (26Navigation 上位机)

// 板级公共设备与模块实例（文件作用域静态构造，无延迟初始化竞态）
BMI088& imuSensor();
DR16Receiver& remote();
Vofa& vofa();

struct RemoteUpdate
{
    std::optional<uint32_t> received_at_ms{};
    bool interrupted = false;
};

// 由当前固件唯一的遥控消费任务调用。断流须撤销旧许可，无新帧时由调用方保留原接收时刻。
[[nodiscard]] RemoteUpdate pollRemote();

// 统一启动所有 App 共用的基础外设（DWT、TIM2、CAN1/2、VOFA 串口绑定与回调订阅）。
[[nodiscard]] bool initBasePeripherals();

// IMU 加热片（TIM10 CH1），占空比范围为 0.0f～0.5f。
void startImuHeater();
void setImuHeaterDuty(float duty);

// 板载 RGB 指示灯（PH12/PH11/PH10，高电平点亮）。
void setRgbLed(bool r, bool g, bool b);

// 板载无源蜂鸣器（TIM4 CH3 / PD14，1 MHz 计数时钟）；freq_hz <= 0 或 volume <= 0 时静音。
void startBuzzer();
void setBuzzer(float freq_hz, float volume_duty);

// 板载用户按键 KEY（PA0，按下接地为低电平）。
bool isUserKeyPressed();

// 刷新硬件独立看门狗 IWDG。
void feedWatchdog();
}  // namespace board
