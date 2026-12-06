#pragma once
#include "User/Device/DR16.hpp"
#include "User/Module/chassis_command.hpp"

namespace chassis_remote
{
ChassisCommand makeCommand(const DR16Receiver::NormalizedRC& rc, uint32_t rx_ms);
}
