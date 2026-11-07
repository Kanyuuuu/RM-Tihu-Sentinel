#pragma once

#include "User/BSP/bsp_uart.hpp"

#include <atomic>
#include <cstddef>
#include <cstdint>

template<std::size_t ChannelCount>
class Vofa
{
    static_assert(ChannelCount > 0U, "ChannelCount must greater than zero");
    static_assert(sizeof(float) == 4U, "JustFloat requires 32-bit floats");
    static_assert(ChannelCount <= (0xFFFFU - 4U) / sizeof(float),
                  "VOFA frame exceeds the HAL UART transfer size");
    static_assert(std::atomic<bool>::is_always_lock_free,
                  "The UART callback requires lock-free busy state access");
public:
    Vofa();

    // 仅绑定发送接口，不订阅事件，也不启动发送。
    // 初始化时调用，绑定后不允许更换串口。
    bool link(BspUart& uart);

    using CommandId = uint8_t;
    static constexpr CommandId INVALID_COMMAND = 0xFF;

    // 仅在初始化阶段注册。
    // name 必须长期有效，建议直接传字符串字面量。
    // 重复注册返回已有编号，不清除已有数据。
    CommandId registerCommand(const char* name);

    // 仅由一个接收任务调用。
    // 支持一条命令分批到达，以及一批数据包含多条命令。
    // 返回本批数据中成功接受的命令数量。
    std::size_t feed(const uint8_t* data, std::size_t length);

    // 仅在任务中调用，每个命令约定一个消费任务。
    // 返回 true 表示取到新值；返回 false 时不修改 value。
    bool takeCommand(CommandId id, float& value);

    bool takeCommand(const char* name, float& value);

    // 仅在任务中调用；每个通道约定一个写入任务。
    // 单次 set 只保证一个通道的更新完整。
    void set(std::size_t idx, float val);

    // 一次更新连续的一组通道，不影响其他通道。
    // values 至少包含 count 个 float，
    // 调用期间必须保持有效且不被其他执行上下文修改。
    // 参数无效时返回 false，不修改任何通道。
    bool set_channels(std::size_t first,
                      const float* values,
                      std::size_t count);

    // 只能由一个发送任务调用；忙时返回 false，不等待 DMA。
    bool try_send();

    bool is_busy() const;

    // 公有静态入口，供初始化代码显式注册。
    // context 必须指向当前模板类型的有效对象。
    static void uartEvent(
        void* context,
        BspUart::Event event,
        uint32_t error_code);

private:

    static constexpr std::size_t MAX_COMMANDS = 16;

    struct CommandEntry
    {
        const char* name = nullptr;
        float value = 0.0f;
        bool pending = false;
    };

    CommandEntry commands_[MAX_COMMANDS]{};
    CommandId command_count_ = 0;

    char line_[64]{};
    std::size_t line_length_ = 0;
    bool discard_line_ = false;

    CommandId findCommand(const char* name) const;

    bool parseCommand();

    // 严格打包，禁止编译器插入对齐padding
    struct __attribute__((packed)) VofaFrame
    {
        float data[ChannelCount];
        uint8_t tail[4];
    };
    static_assert(sizeof(VofaFrame) == sizeof(float) * ChannelCount + 4U,
                  "JustFloat frame must not contain padding");

    BspUart* uart_ = nullptr;
    VofaFrame frame_{};

    float shadow_[ChannelCount]{};
    std::atomic<bool> tx_busy_{false};
};


#define Channelnum 25

// 当前通道配置的模板实现由 Vofa.cpp 提供。
extern template class Vofa<Channelnum>;

extern Vofa<Channelnum> vofa;
