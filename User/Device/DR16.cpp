#include "User/Device/DR16.hpp"
#include "stdio.h"
DR16Receiver::DR16Receiver() {
    // 初始化数据为默认安全状态 (摇杆归中)
    rc_data.ch0 = CH_VALUE_OFFSET;
    rc_data.ch1 = CH_VALUE_OFFSET;
    rc_data.ch2 = CH_VALUE_OFFSET;
    rc_data.ch3 = CH_VALUE_OFFSET;
    rc_data.s1  = SW_UNKNOWN;
    rc_data.s2  = SW_UNKNOWN;
    mouse_data  = {0, 0, 0, 0, 0};
    key_data.v  = 0;
}

void DR16Receiver::parse(const uint8_t* pData) {
    if (pData == nullptr) {
        return; //[cite: 560-563]
    }

    // 解析遥控器通道和拨杆 (复杂的位操作，严格按照官方协议) [cite: 564-567]
    rc_data.ch0 = ((int16_t)pData[0] | ((int16_t)pData[1] << 8)) & 0x07FF;
    rc_data.ch1 = (((int16_t)pData[1] >> 3) | ((int16_t)pData[2] << 5)) & 0x07FF;
    rc_data.ch2 = (((int16_t)pData[2] >> 6) | ((int16_t)pData[3] << 2) | ((int16_t)pData[4] << 10)) & 0x07FF;
    rc_data.ch3 = (((int16_t)pData[4] >> 1) | ((int16_t)pData[5] << 7)) & 0x07FF;
    
    rc_data.s1  = ((pData[5] >> 4) & 0x000C) >> 2; 
    rc_data.s2  = ((pData[5] >> 4) & 0x0003);

    // 解析鼠标数据 [cite: 568-577]
    mouse_data.x = ((int16_t)pData[6]) | ((int16_t)pData[7] << 8);
    mouse_data.y = ((int16_t)pData[8]) | ((int16_t)pData[9] << 8);
    mouse_data.z = ((int16_t)pData[10]) | ((int16_t)pData[11] << 8);
    mouse_data.press_l = pData[12];
    mouse_data.press_r = pData[13];

    // 解析键盘数据 [cite: 578]
    // 官方手册示例中高8位有时未使用，保险起见拼接14和15字节
    key_data.v = ((uint16_t)pData[14]) | ((uint16_t)pData[15] << 8); 
}


/*
// 在你的主控 cpp 文件中实例化
DR16Receiver dr16;

// 假设这是底层串口通过 DMA 接收完成后的回调函数 (或空闲中断)
// 例如在 HAL 库中可能是 HAL_UARTEx_RxEventCallback
extern "C" void On_DR16_UART_Rx_Complete(uint8_t* rx_buffer) {
    // 只要底层收齐了 18 个字节，直接丢给 C++ 类解析
    dr16.parse(rx_buffer);
}

// 你的控制主循环中：
void control_loop() {
    // 优雅地获取数据
    uint16_t forward_speed = dr16.getRC().ch1; // 获取右摇杆上下通道
    
    // 判断是否按下 W 键
    if (dr16.isKeyPressed(DR16Receiver::KEY_W)) {
        // 执行前进逻辑
    }
    
    // 判断左侧拨杆是否打到最上面
    if (dr16.getRC().s2 == DR16Receiver::SW_UP) {
        // 开启摩擦轮等...
    }
}
*/

DR16Receiver dr16;

extern "C"
{
    void dr16_rx_cb_handler(uint8_t* rx_buffer)
    {
        dr16.parse(rx_buffer);
        printf("ch0 = %04d\n"
            "ch1 = %04d\n"
            "ch2 = %04d\n"
            "ch3 = %04d\n"
            , dr16.getRC().ch0,
             dr16.getRC().ch1,
         dr16.getRC().ch2,
         dr16.getRC().ch3
        );

    }

}



