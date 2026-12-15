#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <span>

#include "User/BSP/bsp_uart.hpp"

class Vofa
{
public:
    static constexpr std::size_t CHANNEL_COUNT = 12;

    static_assert(
        CHANNEL_COUNT > 0U,
        "CHANNEL_COUNT must be greater than zero"
    );

    static_assert(
        sizeof(float) == 4U,
        "JustFloat requires 32-bit floats"
    );

    static_assert(
        CHANNEL_COUNT <= (0xFFFFU - 4U) / sizeof(float),
        "VOFA frame exceeds the HAL UART transfer size"
    );

    static_assert(
        std::atomic<bool>::is_always_lock_free,
        "The UART callback requires lock-free busy state access"
    );

    // 命令标识。
    using CommandId = uint8_t;
    static constexpr CommandId INVALID_COMMAND = 0xFF;

    // 初始化。
    Vofa();

    // 绑定发送串口，绑定后不允许更换。
    // 仅绑定对象，不注册回调、不启动收发。
    bool link(BspUart& uart);

    // 初始化期间注册命令。
    // name 必须长期有效，建议直接传字符串字面量。
    // 重复注册返回已有编号，不清除已有数据。
    CommandId registerCommand(const char* name);

    // 命令接收：仅由一个接收任务调用。
    // 支持分批接收一条命令，以及一次接收多条命令。时间戳取每行首字节所在块的接收时刻。
    // 返回本批数据中成功接受的命令数量。
    std::size_t feed(const uint8_t* data, std::size_t length, uint32_t received_at_ms = 0);

    // 仅由接收任务在 UART 断流后调用，丢弃残行直至下一个换行符。
    void discardUntilNewline();

    // 阶跃调试任务消费接收中断事件，撤销先前的启动许可。
    bool takeRxInterruption() { return rx_interrupted_.exchange(false); }

    // 命令读取：每个命令约定一个消费任务。
    // 成功时一并读取最新值和可选的接收时间，清除待消费标志；无新值时不改写输出。
    bool takeCommand(CommandId id, float& value, uint32_t* received_at_ms = nullptr);
    bool takeCommand(const char* name, float& value, uint32_t* received_at_ms = nullptr);

    // 波形数据设置：每个通道约定一个写入任务。
    // 单次 set 只保证一个通道的更新完整。
    void set(std::size_t idx, float val);

    // 一次更新连续的一组通道。
    // 参数无效或越界时返回 false，不修改任何通道。
    bool setChannels(std::size_t first, std::span<const float> values);

    // 波形发送：仅由一个发送任务调用。
    // 尝试提交当前数据，忙时返回 false，不等待 DMA。
    bool trySend();

    // 查询模块记录的发送忙状态。
    bool isBusy() const;

    // UART 中断回调入口，由初始化代码显式注册。
    // context 必须指向有效的 Vofa 对象。
    static void uartEvent(
        void* context,
        BspUart::Event event,
        uint32_t error_code
    );

private:
    // 命令存储容量，与波形通道数量独立。
    static constexpr std::size_t MAX_COMMANDS = 16;

    // 单条命令的注册信息和最新接收结果。
    struct CommandEntry
    {
        const char* name = nullptr;
        float value = 0.0f;
        uint32_t received_at_ms = 0;
        bool pending = false;
    };

    // JustFloat 发送帧：浮点数据后紧跟四字节帧尾。
    struct __attribute__((packed)) VofaFrame
    {
        float data[CHANNEL_COUNT];
        uint8_t tail[4];
    };
    static_assert(
        sizeof(VofaFrame) == sizeof(float) * CHANNEL_COUNT + 4U,
        "JustFloat frame must not contain padding"
    );

    // 内部命令处理。
    CommandId findCommand(const char* name) const;
    bool parseCommand();

    // 外部依赖：已绑定的发送串口。
    BspUart* uart_ = nullptr;

    // 命令注册表及最新结果。
    // 同一命令再次到达时覆盖旧值，不累计历史命令。
    CommandEntry commands_[MAX_COMMANDS]{};
    CommandId command_count_ = 0;

    // 接收组帧状态：由接收任务维护。
    char line_[64]{};
    std::size_t line_length_ = 0;
    uint32_t line_started_ms_ = 0;
    bool discard_line_ = false;
    std::atomic<bool> rx_interrupted_{false};

    // 最新波形数据：由各通道所属任务更新。
    float shadow_[CHANNEL_COUNT]{};

    // 本次发送快照：DMA 发送期间保持内容稳定。
    VofaFrame frame_{};

    // 发送状态：发送任务与 UART 回调共同维护。
    std::atomic<bool> tx_busy_{false};
};
