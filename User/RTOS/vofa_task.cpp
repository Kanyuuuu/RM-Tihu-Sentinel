#include "vofa_task.hpp"

#include "cmsis_os.h"
#include "User/Module/Vofa.hpp"

void initVofaUart()
{
    // 绑定：VOFA 使用 USART6 发送。
    const bool linked = vofa.link(uart6());
    configASSERT(linked);

    // 订阅：USART6 发送完成后通知 VOFA。
    const bool subscribed = uart6().subscribe(
        BspUart::TxComplete,
        &Vofa<Channelnum>::uartEvent,
        &vofa
    );
    configASSERT(subscribed);
}

extern "C" void StartVofaTask(void* argument)
{
    (void)argument;

    // 显式启动 USART6 的调试命令接收。
    const bool rx_started = uart6().startReceive();
    configASSERT(rx_started);

    BspUart::RxData data{};
    uint32_t wake_tick = osKernelGetTickCount();

    for (;;)
    {
        // 非阻塞读取，每轮最多处理一个队列容量的数据块。
        for (uint16_t i = 0; i < BspUart::QUEUE_LENGTH; ++i)
        {
            if (!uart6().receive(data, 0))
            {
                break;
            }

            // 组帧和命令解析由 VOFA 模块完成。
            vofa.feed(data.data, data.length);
        }
        // 尝试发送最新显示数据。
        vofa.try_send();

        wake_tick += pdMS_TO_TICKS(5);
        osDelayUntil(wake_tick);
    }
}
