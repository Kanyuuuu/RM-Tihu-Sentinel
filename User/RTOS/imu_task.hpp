#pragma once

#include "User/Device/bmi088.hpp"

// 返回应用使用的同一个 BMI088 对象。
BMI088& bmi088();

// setup() 中完成初始化后保存的结果。
extern BMI088::InitResult imu_init_result;


