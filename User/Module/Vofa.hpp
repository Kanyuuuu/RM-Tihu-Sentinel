#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

#include "User/BSP/bsp_uart.hpp"

template<std::size_t ChannelCount>
class Vofa
{
    static_assert(
        ChannelCount > 0U,
        "ChannelCount must be greater than zero"
    );

    static_assert(
        sizeof(float) == 4U,
        "JustFloat requires 32-bit floats"
    );

    static_assert(
        ChannelCount <= (0xFFFFU - 4U) / sizeof(float),
        "VOFA frame exceeds the HAL UART transfer size"
    );

    static_assert(
        std::atomic<bool>::is_always_lock_free,
        "The UART callback requires lock-free busy state access"
    );

public:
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
    // 支持分批接收一条命令，以及一次接收多条命令。
    // 返回本批数据中成功接受的命令数量。
    std::size_t feed(const uint8_t* data, std::size_t length);

    // 命令读取：每个命令约定一个消费任务。
    // 成功时返回最新值，并清除该命令的待消费标志。
    // 没有新值时返回 false，不修改 value。
    bool takeCommand(CommandId id, float& value);
    bool takeCommand(const char* name, float& value);

    // 波形数据设置：每个通道约定一个写入任务。
    // 单次 set 只保证一个通道的更新完整。
    void set(std::size_t idx, float val);

    // 一次更新连续的一组通道。
    // values 至少包含 count 个 float，调用期间保持有效且不被修改。
    // 参数无效时返回 false，不修改任何通道。
    bool set_channels(
        std::size_t first,
        const float* values,
        std::size_t count
    );

    // 波形发送：仅由一个发送任务调用。
    // 尝试提交当前数据，忙时返回 false，不等待 DMA。
    bool try_send();

    // 查询模块记录的发送忙状态。
    bool is_busy() const;

    // UART 中断回调入口，由初始化代码显式注册。
    // context 必须指向当前模板类型的有效对象。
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
        bool pending = false;
    };

    // JustFloat 发送帧：浮点数据后紧跟四字节帧尾。
    struct __attribute__((packed)) VofaFrame
    {
        float data[ChannelCount];
        uint8_t tail[4];
    };
    static_assert(
        sizeof(VofaFrame) == sizeof(float) * ChannelCount + 4U,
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
    bool discard_line_ = false;

    // 最新波形数据：由各通道所属任务更新。
    float shadow_[ChannelCount]{};

    // 本次发送快照：DMA 发送期间保持内容稳定。
    VofaFrame frame_{};

    // 发送状态：发送任务与 UART 回调共同维护。
    std::atomic<bool> tx_busy_{false};
};

// 当前工程的波形通道数量。
#define Channelnum 16

// 当前通道配置的模板实现由 Vofa.cpp 提供。
extern template class Vofa<Channelnum>;

extern Vofa<Channelnum> vofa;
