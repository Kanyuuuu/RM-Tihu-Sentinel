#pragma once

#include <cstdint>
#include <cstring>
#include <array>

// ==========================================
// 1. 单个 C620/M3508 电机类（纯物理状态与控制）
// ==========================================
class C620Motor {
private:
    uint8_t  id = 1;                     // 电机 ID (1 - 8)
    int16_t  target_current = 0;         // 目标控制电流，直接对应转矩的大小 (-16384 ~ 16384) 

    // 从电调接收的实时反馈数据 [cite: 165, 166]
    uint16_t angle = 0;                  // 转子机械角度 (0 ~ 8191) [cite: 172]
    int16_t  speed_rpm = 0;              // 转子转速 (rpm) [cite: 172]
    int16_t  actual_current = 0;         // 实际转矩电流 [cite: 172]
    uint8_t  temperature = 0;            // 电机温度 (°C) [cite: 172]
    uint8_t  error_code = 0;             // 电机错误码 [cite: 172]

public:
    C620Motor() = default;
    C620Motor(uint8_t motor_id) : id(motor_id) {}

    // 设置目标电流（数值越大，电机力矩越大。正负代表方向） 
    void setTargetCurrent(int16_t current) {
        if (current > 16384) current = 16384;       // 限幅防止溢出 
        else if (current < -16384) current = -16384; 
        this->target_current = current;
    }

    // 更新电机反馈信息（大端解析，高8位在前，低8位在后） [cite: 172]
    void updateFeedback(const uint8_t* rx_data) {
        this->angle          = (uint16_t)((rx_data[0] << 8) | rx_data[1]); 
        this->speed_rpm      = (int16_t)((rx_data[2] << 8) | rx_data[3]);  
        this->actual_current = (int16_t)((rx_data[4] << 8) | rx_data[5]);  
        this->temperature    = rx_data[6];                                 
        this->error_code     = rx_data[7];                                 
    }

    // 获取电机当前状态
    uint8_t  getId() const { return id; }
    int16_t  getTargetCurrent() const { return target_current; }
    uint16_t getRawAngle() const { return angle; }
    float    getAngleDegrees() const { return (angle * 360.0f) / 8192.0f; } // 0~8191 对应 0~360° [cite: 172]
    int16_t  getSpeedRpm() const { return speed_rpm; }
    float    getActualCurrentAmps() const { return (actual_current * 20.0f) / 16384.0f; } // 转换为实际安培数 
    uint8_t  getTemperature() const { return temperature; }
    uint8_t  getErrorCode() const { return error_code; }
};

// ==========================================
// 2. 电机组管理类（负责 CAN 数据帧打包和分发）
// ==========================================
class CANMotorGroup {
private:
    std::array<C620Motor, 8> motors; // 静态分配 8 个电机对象，编译时即确定内存
    void* hcan_;
public:
    static void initCANFilter(void* hcan);
    CANMotorGroup(void *hcan) : hcan_(hcan) {
        for (uint8_t i = 0; i < 8; ++i) {
            motors[i] = C620Motor(i + 1); // 分配 1-8 号 ID [cite: 134]
        }
    }

    // 获取特定电机对象
    C620Motor& getMotor(uint8_t id) {
        return motors[id - 1];
    }

    // 打包 ID 1~4 的控制指令（CAN ID: 0x200） [cite: 154]
    void packTxFrame_1_4(uint8_t* tx_data) {
        std::memset(tx_data, 0, 8);
        for (int i = 0; i < 4; ++i) {
            int16_t current = motors[i].getTargetCurrent();
            tx_data[i * 2]     = (uint8_t)(current >> 8);   // 高 8 位 [cite: 159]
            tx_data[i * 2 + 1] = (uint8_t)(current & 0xFF); // 低 8 位 [cite: 159]
        }
    }

    // 打包 ID 5~8 的控制指令（CAN ID: 0x1FF） [cite: 160]
    void packTxFrame_5_8(uint8_t* tx_data) {
        std::memset(tx_data, 0, 8);
        for (int i = 4; i < 8; ++i) {
            int16_t current = motors[i].getTargetCurrent();
            int offset = (i - 4) * 2;
            tx_data[offset]     = (uint8_t)(current >> 8);   // 高 8 位 [cite: 164]
            tx_data[offset + 1] = (uint8_t)(current & 0xFF); // 低 8 位 [cite: 164]
        }
    }
    void sendControlFrames();

    // 接收解析：0x201 ~ 0x208 映射到对应的电机 [cite: 167]
    void handleRxInterrupt(uint32_t std_id, const uint8_t* rx_data) {
        if (std_id >= 0x201 && std_id <= 0x208) {
            uint8_t motor_id = std_id - 0x200; // 0x201 对应 ID 1，依此类推 [cite: 167]
            motors[motor_id - 1].updateFeedback(rx_data);
        }
    }
};

extern CANMotorGroup motor_group;

