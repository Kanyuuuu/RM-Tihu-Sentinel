# RM 哨兵四舵轮底盘（shaobing-chassis）项目规则

## 1. 协作与 Git 规范
- **严格授权**：未经用户明确授权，禁止创建、修改、删除任何项目文件，禁止执行 `git commit` 或 `git push`。
- **先讨论后动手**：任何代码/配置修改前，先在对话中直接给出完整方案或修改点（不要求用户翻阅临时文件），获得明确授权后再实施。
- **中文提交规范**：Git commit 信息统一使用 `type(scope): 简洁中文描述`（如 `feat(chassis): ...`、`fix(control): ...`、`refactor(build): ...`、`chore(chassis): ...`）。
- **分支工作流**：仓库已设为 Public 且 `main` 已启用 `protect-main` 分支保护（禁删、禁强推、必须走 PR）。遵循 GitHub Flow——按单一职责切独立特性分支，验证通过后推送并在 GitHub 通过 `Squash and merge` 合入 `main`、删除旧分支。
- **本地测试不入库**：PC 端 C++20 单元测试 `tests/` 与 `build/host-tests/` 仅在本地保留（通过 `.git/info/exclude` 私有忽略），**禁止提交到仓库，也禁止修改 `.gitignore` 加入 `tests/`**。

## 2. 硬件平台与外设映射（STM32F407IGHx，168 MHz）
- **CAN1**（PD0/PD1，1 Mbps）：4 舵向电机 GM6020（ID 1~4，控制帧 `0x1FE`，`STEERING_BUS = Can1`）
- **CAN2**（PB5/PB6，1 Mbps）：4 驱动电机 M3508（ID 1~4，控制帧 `0x200`，`DRIVE_BUS = Can2`）
- **USART3**：DR16 遥控接收机；**USART1**（PA9/PB7，DMA2 Stream7 TX / Stream2 RX）：VOFA+ 12 通道调试串口（固定 `115200 bps` / 5 ms，52 B ≈ 4.51 ms 已达 ~90% 带宽，受 DAPLink 速率限制**不要盲目扩充 `Vofa::CHANNEL_COUNT`**，新增遥测视图请通过独立按需目标复用 12 通道）；**USART6**（PG14/PG9）：预留云台 C 板通信接口；**SPI1**：BMI088 IMU
- **定时器与指示外设**：`TIM2` 100 kHz 32 位高精计时、`TIM6` HAL 1 ms 时基、`TIM10 CH1` IMU 加热 PWM、`TIM4 CH3`（PD14）蜂鸣器、`GPIOH` RGB LED（`LED_R/G/B`）
- **底盘实测尺寸与关键配置**：`WHEELBASE_M = 0.318f`、`TRACK_WIDTH_M = 0.318f`、`WHEEL_RADIUS_M = 0.048f`（实时标定、四轮 ID/零位与 PID 均以 `User/Config/chassis_config.hpp` 为唯一真源）

## 3. 领域约定与架构约束
- **2026 RM 规则与功率限制（情况 A）**：4 台 GM6020 转向轮独立供电，**不计入底盘功率检测**；功率限制仅作用于 4 台 M3508 驱动电机，舵向电流 100% 直通。开机默认关闭限功（`chassis_config::power::ENABLED_BY_DEFAULT = false`），调试期通过 VOFA 命令 `power.en` / `power.lim` 随开随关。
- **命令抽象层与遥控器边界**：高级能力开关与参数（`variable_spin`、`heading_hold`、`FollowGimbal` 偏置与云台角）归 `ChassisCommand` 抽象层并默认保守关闭，供上位机导航或 VOFA 按需控制；`chassis_remote.cpp` 仅负责纯手操映射（`s2` 上/下档双端安全急停**不可挪用**，`s2` 中档时 `s1` 上=`Spin` / 中=`Independent` / 下=`XLock`）。
- **CubeMX 托管 FreeRTOS**：所有 FreeRTOS 任务均由 CubeMX 在 `Core/Src/freertos.c` 中生成 `__weak` 函数（主控制槽位 `Chassis_Control_Task` 栈 512 words = 2048 B，`osPriorityHigh`）；各 App 通过强符号覆盖所需任务。**不要把任务创建移出 CubeMX，不要污染 `Core/` 或修改 `cmake/stm32cubemx/CMakeLists.txt`**，确保 CubeMX 重新生成零破坏。
- **分层解耦与组合边界**：`User/App/board.{hpp,cpp}` 为板级外设唯一装配根；`robot_core` OBJECT 库禁止引入调试条件编译宏；外设抽象（`ICanBus`/`CanMailbox`/`ImuSensor`/`TickDeltaTimer`）保持最简、避免为单测做侵入式模板拆分；感知/定位类模块（如 `ChassisOdometry`）独立成纯算法并在任务层与 `Chassis` 平级组合（配独立计时器，确保 `NoForce` 断力推车时不停表）。
- **底层安全红线**：改动 `Chassis_Control_Task` 或核心控制路径后须核查 `.su` 静态栈深（已开 `configCHECK_FOR_STACK_OVERFLOW = 2` 与 `configUSE_MALLOC_FAILED_HOOK = 1`）；严禁在 `CriticalGuard` 内调用依赖 `HAL_GetTick()` 的 HAL 函数（如 `HAL_CAN_Stop/Start`）；`IWDG`（约 1.0 s 超时）由正式底盘 `Safety_Monitor_Task` 核验三任务心跳喂狗、`Core/Src/freertos.c` 弱符号保底调参固件，且 `board::initBasePeripherals()` 已冻结调试期看门狗（`__HAL_DBGMCU_FREEZE_IWDG()`）。
- **保留空占位文件（勿删）**：`User/BSP/bsp_i2c.{hpp,cpp}`、`User/RTOS/gimbal_control_task.{hpp,cpp}`、`User/RTOS/shooter_control_task.{hpp,cpp}`。

## 4. 多目标 CMake 构建与工具链
- **环境**：Windows PowerShell 5.1（勿用 `&&`/`||` 及 POSIX 命令）；编译器 `arm-none-eabi-g++ 14.3.1`（`C:\ST\STM32CubeCLT_1.22.0\GNU-tools-for-STM32\bin`），C++20，`-fno-rtti -fno-exceptions -fno-threadsafe-statics -fstack-usage`。
- **Preset**：`CMakePresets.json` 仅保留 `Debug` 和 `Release`（对应 `build/Debug` 与 `build/Release`）。
- **多目标架构**（共享 `STM32_Drivers`、`USB_Device_Library`、`FreeRTOS`、`mx_app_objects`、`robot_core`、`app_common` 对象库）：
  - 默认主目标：`shaobing-chassis`（正式四舵轮底盘）
  - 8 个 `EXCLUDE_FROM_ALL` 按需目标（保留 `EXCLUDE_FROM_ALL`，勿擅自移除）：`chassis-motion-check`、`chassis-odometry-check`、`chassis-drive-step`、`swerve-drive-speed`、`swerve-drive-angle`、`swerve-steer-speed`、`swerve-steer-angle`、`dm4310-debug`
  - 全量回归目标：`all-firmware`（`cmake --build --preset Debug --target all-firmware`）
