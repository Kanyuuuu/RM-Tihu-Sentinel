# RM 哨兵四舵轮底盘（shaobing-chassis）项目规则

## 1. 协作与 Git 规范
- **严格授权**：未经用户明确授权，禁止创建、修改、删除任何项目文件，禁止执行 `git commit` 或 `git push`。
- **先讨论后动手**：任何代码/配置修改前，先在对话中直接给出完整方案或修改点（不要求用户翻阅临时文件），获得明确授权后再实施。
- **中文提交规范**：Git commit 信息统一使用 `type(scope): 简洁中文描述`（如 `feat(chassis): ...`、`fix(control): ...`、`refactor(build): ...`、`chore(chassis): ...`）。
- **分支工作流**：遵循 GitHub Flow——按单一职责切独立特性分支，验证通过后推送并在 GitHub 通过 `Squash and merge` 合入 `main`、删除旧分支。

## 2. 硬件平台与外设映射（STM32F407IGHx，168 MHz）
- **CAN1**（PD0/PD1，1 Mbps）：4 舵向电机 GM6020（ID 1~4，控制帧 `0x1FE`，`STEERING_BUS = Can1`）
- **CAN2**（PB5/PB6，1 Mbps）：4 驱动电机 M3508（ID 1~4，控制帧 `0x200`，`DRIVE_BUS = Can2`）
- **USART3**：DR16 遥控接收机；**USART6**：VOFA+ 12 通道调试串口；**SPI1**：BMI088 IMU
- **定时器**：`TIM2` 100 kHz 32 位高精计时、`TIM6` HAL 1 ms 时基、`TIM10 CH1` IMU 加热 PWM
- **底盘实测尺寸与关键配置**：`WHEELBASE_M = 0.32f`、`TRACK_WIDTH_M = 0.32f`、`WHEEL_RADIUS_M = 0.045f`（完整标定与 PID 见 `User/Config/chassis_config.hpp`）

## 3. 架构与 CubeMX 约束
- **CubeMX 托管 FreeRTOS**：所有 FreeRTOS 任务均由 CubeMX 在 `Core/Src/freertos.c` 中生成 `__weak` 函数（主控制槽位 `Chassis_Control_Task` 栈 256 words = 1024 B，`osPriorityHigh`）；各 App 通过强符号覆盖所需任务。**不要把任务创建移出 CubeMX，不要污染 `Core/` 或修改 `cmake/stm32cubemx/CMakeLists.txt`**，确保 CubeMX 重新生成零破坏。
- **分层解耦**：`User/App/board.{hpp,cpp}` 为板级外设唯一装配根；`robot_core` OBJECT 库禁止引入调试条件编译宏；控制工具（如 `User/Control/ramp.hpp`）独立于运动学模块。
- **保留空占位文件（勿删）**：`User/BSP/bsp_i2c.{hpp,cpp}`、`User/RTOS/gimbal_control_task.{hpp,cpp}`、`User/RTOS/shooter_control_task.{hpp,cpp}`。

## 4. 多目标 CMake 构建与工具链
- **环境**：Windows PowerShell 5.1（勿用 `&&`/`||` 及 POSIX 命令）；编译器 `arm-none-eabi-g++ 14.3.1`（`C:\ST\STM32CubeCLT_1.22.0\GNU-tools-for-STM32\bin`），C++20，`-fno-rtti -fno-exceptions -fno-threadsafe-statics -fstack-usage`。
- **Preset**：`CMakePresets.json` 仅保留 `Debug` 和 `Release`（对应 `build/Debug` 与 `build/Release`）。
- **多目标架构**（共享 `STM32_Drivers`、`USB_Device_Library`、`FreeRTOS`、`mx_app_objects`、`robot_core`、`app_common` 对象库）：
  - 默认主目标：`shaobing-chassis`（正式四舵轮底盘）
  - 7 个 `EXCLUDE_FROM_ALL` 按需目标（保留 `EXCLUDE_FROM_ALL`，勿擅自移除）：`chassis-motion-check`、`chassis-drive-step`、`swerve-drive-speed`、`swerve-drive-angle`、`swerve-steer-speed`、`swerve-steer-angle`、`dm4310-debug`
  - 全量回归目标：`all-firmware`（`cmake --build --preset Debug --target all-firmware`）
