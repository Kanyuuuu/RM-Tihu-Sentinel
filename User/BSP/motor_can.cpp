#include "User/BSP/motor_can.hpp"
#include "can.h"
#include "gpio.h"
#include <cstdint>
#include <stdio.h>
#include "usart.h"

CANMotorGroup motor_group(&hcan1);
