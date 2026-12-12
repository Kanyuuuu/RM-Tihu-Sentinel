#pragma once

#include "User/Module/heading_sample.hpp"
#include "User/Module/safety_monitor.hpp"

HeadingSample readImuHeading();
ImuHealth readImuHealth();
TaskHeartbeat readImuHeartbeat();
