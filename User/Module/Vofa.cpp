#include "User/Module/Vofa.hpp"
#include "User/Platform/sync.hpp"

#include <cstring>
#include <cstdlib>
#include <cmath>

template<std::size_t ChannelCount>
Vofa<ChannelCount>::Vofa()
{
    // VOFA+ 浮点协议固定帧尾 0x00 0x00 0x80 0x7F
    frame_.tail[0] = 0x00U;
    frame_.tail[1] = 0x00U;
    frame_.tail[2] = 0x80U;
    frame_.tail[3] = 0x7FU;
}

template<std::size_t ChannelCount>
void Vofa<ChannelCount>::uartEvent(
    void* context,
    BspUart::Event event,
    uint32_t error_code)
{
    (void)error_code;

    auto* self = static_cast<Vofa*>(context);

    if (event == BspUart::TxComplete)
    {
        self->tx_busy_.store(false);
    }
}

template<std::size_t ChannelCount>
bool Vofa<ChannelCount>::link(BspUart& uart)
{
    if (uart_ != nullptr)
    {
        return uart_ == &uart;
    }

    uart_ = &uart;
    return true;
}

template<std::size_t ChannelCount>
bool Vofa<ChannelCount>::is_busy() const
{
    return tx_busy_.load();
}

template<std::size_t ChannelCount>
void Vofa<ChannelCount>::set(std::size_t idx, float val)
{
    (void)set_channels(idx, &val, 1);
}

template<std::size_t ChannelCount>
bool Vofa<ChannelCount>::set_channels(
    std::size_t first,
    const float* values,
    std::size_t count)
{
    if (values == nullptr || count == 0 ||
        first >= ChannelCount || count > ChannelCount - first)
    {
        return false;
    }

    {
        platform::CriticalGuard guard;
        std::memcpy(shadow_ + first, values, count * sizeof(float));
    }

    return true;
}

template<std::size_t ChannelCount>
bool Vofa<ChannelCount>::try_send()
{
    if (uart_ == nullptr)
    {
        return false;
    }

    if (tx_busy_.load())
    {
        // 硬件仍在发送，不能覆盖 frame_。
        if (uart_->txBusy())
        {
            return false;
        }

        // 硬件已不再发送：
        // 可能正常结束，也可能因错误终止。
        tx_busy_.store(false);
    }

    if (tx_busy_.exchange(true))
    {
        return false;
    }

    // 与各任务的通道更新互斥，取得完整发送快照。
    {
        platform::CriticalGuard guard;
        std::memcpy(frame_.data, shadow_, sizeof(shadow_));
    }

    if (!uart_->transmitDma(
            reinterpret_cast<const uint8_t*>(&frame_),
            static_cast<uint16_t>(sizeof(frame_))))
    {
        tx_busy_.store(false);
        return false;
    }
    return true;
}

template<std::size_t ChannelCount>
auto Vofa<ChannelCount>::registerCommand(const char* name) -> CommandId
{
    if (name == nullptr || name[0] == '\0')
        return INVALID_COMMAND;

    // 标签最长 31 字符，只允许字母、数字、下划线和点。
    for (std::size_t length = 0; name[length] != '\0'; ++length)
    {
        const char c = name[length];

        if (length >= 31 ||
            !((c >= 'a' && c <= 'z') ||
                (c >= 'A' && c <= 'Z') ||
                (c >= '0' && c <= '9') ||
                c == '_' || c == '.'))
        {
            return INVALID_COMMAND;
        }
    }

    const CommandId existing = findCommand(name);
    if (existing != INVALID_COMMAND)
        return existing;

    if (command_count_ >= MAX_COMMANDS)
        return INVALID_COMMAND;

    const CommandId id = command_count_++;
    commands_[id].name = name;
    return id;
}

template<std::size_t ChannelCount>
std::size_t Vofa<ChannelCount>::feed(
    const uint8_t* data,
    std::size_t length)
{
    if (data == nullptr)
        return 0;

    std::size_t accepted = 0;

    for (std::size_t i = 0; i < length; ++i)
    {
        const char c = static_cast<char>(data[i]);

        if (c == '\n')
        {
            if (!discard_line_)
            {
                // 兼容 Windows 风格的 \r\n。
                if (line_length_ > 0 &&
                    line_[line_length_ - 1] == '\r')
                {
                    --line_length_;
                }

                line_[line_length_] = '\0';

                if (parseCommand())
                    ++accepted;
            }

            line_length_ = 0;
            discard_line_ = false;
        }
        else if (!discard_line_)
        {
            if (line_length_ >= sizeof(line_) - 1 ||
                (c != '\r' &&
                    (data[i] < 0x20 || data[i] > 0x7E)))
            {
                // 超长或包含非法字节：
                // 丢弃到下一次换行，避免把后半段当成新命令。
                discard_line_ = true;
            }
            else
            {
                line_[line_length_++] = c;
            }
        }
    }

    return accepted;
}

template<std::size_t ChannelCount>
bool Vofa<ChannelCount>::takeCommand(CommandId id, float& value)
{
    if (id >= command_count_)
        return false;

    platform::CriticalGuard guard;

    auto& command = commands_[id];
    const bool available = command.pending;

    if (available)
    {
        value = command.value;
        command.pending = false;
    }

    return available;
}

template<std::size_t ChannelCount>
bool Vofa<ChannelCount>::takeCommand(const char* name, float& value)
{
    return takeCommand(findCommand(name), value);
}

template<std::size_t ChannelCount>
auto Vofa<ChannelCount>::findCommand(const char* name) const -> CommandId
{
    if (name != nullptr)
    {
        for (CommandId i = 0; i < command_count_; ++i)
        {
            if (std::strcmp(commands_[i].name, name) == 0)
                return i;
        }
    }

    return INVALID_COMMAND;
}

template<std::size_t ChannelCount>
bool Vofa<ChannelCount>::parseCommand()
{
    char* separator = std::strchr(line_, '=');
    if (separator == nullptr)
        return false;

    // 将这一行分成标签和数值两段。
    *separator = '\0';

    const CommandId id = findCommand(line_);
    if (id == INVALID_COMMAND)
        return false;

    const char* number = separator + 1;
    char* end = nullptr;
    const float value = std::strtof(number, &end);

    // 拒绝空数值、未解析完的内容以及 NaN、无穷大。
    if (end == number || *end != '\0' || !std::isfinite(value))
        return false;

    // 查找和数值转换已经完成，仅保护结果的发布。
    {
        platform::CriticalGuard guard;
        commands_[id].value = value;
        commands_[id].pending = true;
    }

    return true;
}

// 为当前通道配置生成模板成员实现。
template class Vofa<Channelnum>;

// 全局对象。
Vofa<Channelnum> vofa;
