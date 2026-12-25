#pragma once
#include "User/App/board.hpp"
#include "User/Module/chassis.hpp"
#include <iterator>
#include <numbers>

inline void publishChassisSteer(const SteeringAnglesSnapshot& snap)
{
    constexpr float RAD_TO_DEG = 180.0f / std::numbers::pi_v<float>;
    const float channels[] = {
        snap.target_rad[0] * RAD_TO_DEG,    // CH0 0号左前（ID4）理论解算舵角，deg
        snap.measured_rad[0] * RAD_TO_DEG,  // CH1 0号左前（ID4）实测舵角，deg
        snap.target_rad[1] * RAD_TO_DEG,    // CH2 1号右前（ID3）理论解算舵角，deg
        snap.measured_rad[1] * RAD_TO_DEG,  // CH3 1号右前（ID3）实测舵角，deg
        snap.target_rad[2] * RAD_TO_DEG,    // CH4 2号右后（ID2）理论解算舵角，deg
        snap.measured_rad[2] * RAD_TO_DEG,  // CH5 2号右后（ID2）实测舵角，deg
        snap.target_rad[3] * RAD_TO_DEG,    // CH6 3号左后（ID1）理论解算舵角，deg
        snap.measured_rad[3] * RAD_TO_DEG,  // CH7 3号左后（ID1）实测舵角，deg
        snap.error_rad[0] * RAD_TO_DEG,     // CH8 0号左前 最短舵角误差，deg
        snap.error_rad[1] * RAD_TO_DEG,     // CH9 1号右前 最短舵角误差，deg
        snap.error_rad[2] * RAD_TO_DEG,     // CH10 2号右后 最短舵角误差，deg
        snap.error_rad[3] * RAD_TO_DEG      // CH11 3号左后 最短舵角误差，deg
    };
    static_assert(std::size(channels) == Vofa::CHANNEL_COUNT);
    board::vofa().setChannels(0, channels);
}
