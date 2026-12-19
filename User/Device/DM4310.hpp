#pragma once

#include <bit>
#include <cstdint>

#include "User/BSP/can_bus.hpp"

// 达妙一体化关节通用经典 CAN 驱动（支持 DM4310 / DM4340 / DM6006 / DM8009 等全系）。
// 协议依据：达妙官方 dm-motor-sdk-master 协议层与电机手册。
// 每台电机使用本总线上独占的 Master ID；控制与参数操作均零阻塞、零动态分配。
class DM4310
{
public:
    static constexpr uint16_t SERVICE_ID = 0x7FFU;

    // 与驱动器 CTRL_MODE 寄存器一致。枚举值即控制帧 CAN ID 的偏移量。
    enum class Mode : uint16_t
    {
        Mit = 0x000,
        PositionVelocity = 0x100,
        Velocity = 0x200,
        PositionForce = 0x300
    };

    // 写入 CTRL_MODE 寄存器（RID = 10）使用的模式码（1~4）。
    enum class ModeCode : uint8_t
    {
        Mit = 1U,
        PositionVelocity = 2U,
        Velocity = 3U,
        PositionForce = 4U
    };

    // 常用参数寄存器地址（RID，依据达妙官方 SDK damiao_types.hpp）。
    enum class Reg : uint8_t
    {
        UvValue = 0U,
        KtValue = 1U,
        OtValue = 2U,
        OcValue = 3U,
        Acc = 4U,
        Dec = 5U,
        MaxSpd = 6U,
        MstId = 7U,
        EscId = 8U,
        Timeout = 9U,
        CtrlMode = 10U,
        Damp = 11U,
        Inertia = 12U,
        HwVer = 13U,
        SwVer = 14U,
        Sn = 15U,
        Npp = 16U,
        Rs = 17U,
        Ls = 18U,
        Flux = 19U,
        Gr = 20U,
        PMax = 21U,
        VMax = 22U,
        TMax = 23U,
        IBw = 24U,
        KpAsr = 25U,
        KiAsr = 26U,
        KpApr = 27U,
        KiApr = 28U,
        OvValue = 29U,
        GRef = 30U,
        Deta = 31U,
        VBw = 32U,
        IqC1 = 33U,
        VlC1 = 34U,
        CanBr = 35U,
        SubVer = 36U,
        UOff = 50U,
        VOff = 51U,
        K1 = 52U,
        K2 = 53U,
        MOff = 54U,
        Dir = 55U,
        PM = 80U,
        XOut = 81U
    };

    struct Limits
    {
        float p_max_rad = 12.5f;
        float v_max_rad_s = 30.0f;
        float t_max_nm = 10.0f;
    };

    // 常用达妙型号出厂默认映射量程（与官方 kLimitTable 一致）。
    struct Preset
    {
        static constexpr Limits DM4310{12.5f, 30.0f, 10.0f};
        static constexpr Limits DM4310_48V{12.5f, 50.0f, 10.0f};
        static constexpr Limits DM4340{12.5f, 10.0f, 28.0f};
        static constexpr Limits DM4340_48V{12.5f, 20.0f, 28.0f};
        static constexpr Limits DM6006{12.5f, 45.0f, 12.0f};
        static constexpr Limits DM8006{12.5f, 45.0f, 20.0f};
        static constexpr Limits DM8009{12.5f, 45.0f, 54.0f};
        static constexpr Limits DMH6215{12.5f, 45.0f, 10.0f};
        static constexpr Limits DMG6220{12.5f, 45.0f, 10.0f};
    };

    struct Config
    {
        uint16_t motor_id = 0xFFFF;        // 必填，使用驱动器的 ESC_ID
        uint16_t master_id = 0;            // MST_ID
        Mode mode = Mode::Mit;
        // 协议映射量程。请与驱动器 PMAX / VMAX / TMAX 的实际设置一致。
        float p_max_rad = 12.5f;
        float v_max_rad_s = 30.0f;
        float t_max_nm = 10.0f;
    };

    static constexpr Config makeConfig(
        uint16_t motor_id, uint16_t master_id, Mode mode, Limits limits = Preset::DM4310)
    {
        return Config{
            .motor_id = motor_id,
            .master_id = master_id,
            .mode = mode,
            .p_max_rad = limits.p_max_rad,
            .v_max_rad_s = limits.v_max_rad_s,
            .t_max_nm = limits.t_max_nm
        };
    }

    struct MitCommand
    {
        float position_rad = 0;
        float velocity_rad_s = 0;
        float kp = 0;
        float kd = 0;
        float torque_nm = 0;               // 前馈扭矩
    };

    enum class Action : uint8_t
    {
        ClearFault = 0xFB,
        Enable = 0xFC,
        Disable = 0xFD,
        SaveZero = 0xFE
    };

    // 达妙反馈帧 D[0] 高四位状态码（依据官方手册）。
    enum class Status : uint8_t
    {
        Disabled = 0x0U,
        Enabled = 0x1U,
        OverVoltage = 0x8U,
        UnderVoltage = 0x9U,
        OverCurrent = 0xAU,
        MosOverTemp = 0xBU,
        RotorOverTemp = 0xCU,
        CommLoss = 0xDU,
        Overload = 0xEU
    };

    static constexpr bool isFaultStatus(uint8_t status_raw)
    {
        return status_raw > static_cast<uint8_t>(Status::Enabled);
    }

    struct Feedback
    {
        uint8_t status = 0;                // D[0] 高四位：0 失能，1 使能，>=8 为驱动故障码
        float position_rad = 0;
        float velocity_rad_s = 0;
        float torque_nm = 0;
        uint8_t mos_temperature_c = 0;
        uint8_t rotor_temperature_c = 0;

        bool isEnabled() const { return status == static_cast<uint8_t>(Status::Enabled); }
        bool isDisabled() const { return status == static_cast<uint8_t>(Status::Disabled); }
        bool isFault() const { return isFaultStatus(status); }
    };

    struct ParamReply
    {
        uint16_t motor_id = 0;
        Reg reg = Reg::UvValue;
        uint8_t command = 0;               // 0x33 读 / 0x55 写 / 0xAA 保存
        uint32_t raw = 0;
        bool is_float = false;

        float asFloat() const { return std::bit_cast<float>(raw); }
    };

    static constexpr bool isUint32Register(Reg reg)
    {
        const uint8_t v = static_cast<uint8_t>(reg);
        return (v >= 7U && v <= 10U) || (v >= 13U && v <= 16U) || (v >= 35U && v <= 36U);
    }

    static constexpr ModeCode modeCode(Mode mode)
    {
        switch (mode)
        {
        case Mode::PositionVelocity:
            return ModeCode::PositionVelocity;
        case Mode::Velocity:
            return ModeCode::Velocity;
        case Mode::PositionForce:
            return ModeCode::PositionForce;
        default:
            return ModeCode::Mit;
        }
    }

    explicit constexpr DM4310(Config config) : config_(config) {}
    bool validConfig() const;
    constexpr uint32_t feedbackId() const { return config_.master_id; }
    constexpr Mode mode() const { return config_.mode; }

    // 仅构造待发送帧。配置、模式或参数无效时返回 false 并保留 out。
    [[nodiscard]] bool makeActionFrame(CanFrame& out, Action action) const;
    // 单独读取状态时使用。正常控制帧本身已触发反馈。
    [[nodiscard]] bool makeStatusRequest(CanFrame& out) const;
    [[nodiscard]] bool makeMitFrame(CanFrame& out, const MitCommand& command) const;
    [[nodiscard]] bool makePositionVelocityFrame(CanFrame& out, float position_rad,
                                                 float speed_limit_rad_s) const;
    [[nodiscard]] bool makeVelocityFrame(CanFrame& out, float velocity_rad_s) const;
    // 限速 0～100 rad/s，电流上限为最大相电流的比例（0～1）。
    [[nodiscard]] bool makePositionForceFrame(CanFrame& out, float position_rad,
                                              float speed_limit_rad_s, float current_fraction) const;

    // 0x7FF 寄存器在线读写（仅写 RAM，不磨损 Flash；只有显式调用 makeSaveParamFrame 才落盘）。
    [[nodiscard]] bool makeReadParamFrame(CanFrame& out, Reg reg) const;
    [[nodiscard]] bool makeWriteParamU32Frame(CanFrame& out, Reg reg, uint32_t value) const;
    [[nodiscard]] bool makeWriteParamFloatFrame(CanFrame& out, Reg reg, float value) const;
    [[nodiscard]] bool makeWriteModeFrame(CanFrame& out, Mode target_mode) const;
    [[nodiscard]] bool makeSaveParamFrame(CanFrame& out) const;

    // 识别并解析归属本电机的参数读写应答帧（DM4310 实测通过 master_id 回包，也兼容 0x7FF）。
    bool isParamReplyFrame(const CanFrame& frame) const;
    bool parseParamReplyFrame(const CanFrame& frame, ParamReply& out) const;

    // 在控制或查询后的状态回包上调用。自动过滤参数应答帧，防止污染 feedback_ 角度。
    bool parseFeedbackFrame(const CanFrame& frame);
    const Feedback& feedback() const { return feedback_; }

private:
    constexpr uint32_t commandId() const
    {
        return config_.motor_id + static_cast<uint16_t>(config_.mode);
    }

    Config config_;
    Feedback feedback_{};
};

// 达妙全系列通用别名（与 DM4310 共享同一协议实现）。
using DamiaoMotor = DM4310;
