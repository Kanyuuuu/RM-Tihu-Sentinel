cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 17)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS ON)

# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME shaobing-chassis)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C CXX ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# 在向主目标添加任何业务文件前，提取 CubeMX 附加的应用源码与链接依赖，供其他固件目标复用。
get_target_property(MX_APP_SOURCES ${CMAKE_PROJECT_NAME} SOURCES)
get_target_property(MX_APP_LINK_DIRS ${CMAKE_PROJECT_NAME} LINK_DIRECTORIES)
get_target_property(MX_APP_LINK_LIBS ${CMAKE_PROJECT_NAME} LINK_LIBRARIES)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    ${CMAKE_CURRENT_SOURCE_DIR}
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# 启用浮点 printf/scanf 支持
set(CMAKE_C_LINK_FLAGS "${CMAKE_C_LINK_FLAGS} -u _printf_float")
set(CMAKE_CXX_LINK_FLAGS "${CMAKE_CXX_LINK_FLAGS} -u _printf_float")
set(CMAKE_C_LINK_FLAGS "${CMAKE_C_LINK_FLAGS} -u _scanf_float")
set(CMAKE_CXX_LINK_FLAGS "${CMAKE_CXX_LINK_FLAGS} -u _scanf_float")

# 供所有按需调试目标复用的 CubeMX 应用对象库（只编译一次，不修改 CubeMX 生成文件）
add_library(mx_app_objects OBJECT ${MX_APP_SOURCES})
target_include_directories(mx_app_objects PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(mx_app_objects PUBLIC stm32cubemx)

# 仅对 User/ 业务 C++ 代码开启严格编译告警（不影响 CubeMX / ST HAL / FreeRTOS / USB 的 C 源码）
option(ENABLE_USER_WERROR "Treat warnings in User C++ sources as errors" ON)
add_library(user_strict_warnings INTERFACE)
target_compile_options(user_strict_warnings INTERFACE
    $<$<COMPILE_LANGUAGE:CXX>:-Wextra>
    $<$<COMPILE_LANGUAGE:CXX>:-Wshadow>
    $<$<COMPILE_LANGUAGE:CXX>:-Wdouble-promotion>
    $<$<AND:$<COMPILE_LANGUAGE:CXX>,$<BOOL:${ENABLE_USER_WERROR}>>:-Werror>
)

# 构建期生成只读版本溯源头（无时间戳，仅 commit/dirty/build_type 变化时更新文件）
set(BUILD_INFO_GENERATED_HEADER "${CMAKE_BINARY_DIR}/generated/build_info_generated.hpp")
execute_process(
    COMMAND "${CMAKE_COMMAND}"
        "-DREPO_ROOT=${CMAKE_SOURCE_DIR}"
        "-DOUTPUT_FILE=${BUILD_INFO_GENERATED_HEADER}"
        "-DBUILD_TYPE=${CMAKE_BUILD_TYPE}"
        -P "${CMAKE_SOURCE_DIR}/cmake/gen_build_info.cmake"
    RESULT_VARIABLE _gen_build_info_rc
)
if(NOT _gen_build_info_rc EQUAL 0)
    message(FATAL_ERROR "Failed to generate build_info_generated.hpp")
endif()
add_custom_target(generate_build_info
    COMMAND "${CMAKE_COMMAND}"
        "-DREPO_ROOT=${CMAKE_SOURCE_DIR}"
        "-DOUTPUT_FILE=${BUILD_INFO_GENERATED_HEADER}"
        "-DBUILD_TYPE=${CMAKE_BUILD_TYPE}"
        -P "${CMAKE_SOURCE_DIR}/cmake/gen_build_info.cmake"
    BYPRODUCTS "${BUILD_INFO_GENERATED_HEADER}"
    COMMENT "Checking git build info"
    VERBATIM
)

# 公共底层与业务库（不含任何调试条件编译宏）
add_library(robot_core OBJECT
    User/BSP/bsp_can.cpp
    User/BSP/bsp_uart.cpp
    User/BSP/bsp_usb_vcp.cpp
    User/BSP/bsp_spi.cpp
    User/BSP/bsp_i2c.cpp

    User/Device/DM4310.cpp
    User/Device/DrEmpower.cpp
    User/Device/GM6020.cpp
    User/Device/M2006.cpp
    User/Device/M3508.cpp
    User/Device/DR16.cpp
    User/Device/bmi088.cpp

    User/Algorithm/chassis_odometry.cpp
    User/Algorithm/mahony.cpp
    User/Algorithm/swerve_kinematics.cpp

    User/Control/pid.cpp
    User/Control/power_limiter.cpp

    User/Module/Vofa.cpp
    User/Module/IMU.cpp
    User/Module/SwerveModule.cpp
    User/Module/button_detector.cpp
    User/Module/chassis.cpp
    User/Module/chassis_remote.cpp
    User/Module/command_arbiter.cpp
    User/Module/fault_record.cpp
    User/Module/safety_monitor.cpp

    User/Protocol/crc.cpp
    User/Protocol/board_link_v1.cpp
    User/Protocol/nav26_protocol.cpp
)
target_include_directories(robot_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(robot_core PUBLIC stm32cubemx user_strict_warnings)

# 各固件目标共用的板级装配与 VOFA 任务
add_library(app_common OBJECT
    User/App/board.cpp
    User/Platform/build_info.cpp
    User/Platform/crash_handler.cpp
    User/Platform/flash_fault_log.cpp
    User/RTOS/vofa_task.cpp
)
add_dependencies(app_common generate_build_info)
target_include_directories(app_common PRIVATE "${CMAKE_BINARY_DIR}/generated")
target_link_libraries(app_common PUBLIC robot_core)

function(configure_firmware_outputs target_name)
    target_link_options(${target_name} PRIVATE
        "-Wl,-Map=$<TARGET_FILE_DIR:${target_name}>/${target_name}.map"
    )
    set_target_properties(${target_name} PROPERTIES
        ADDITIONAL_CLEAN_FILES "${target_name}.map"
    )
    add_custom_command(TARGET ${target_name} POST_BUILD
        COMMAND ${CMAKE_OBJCOPY} -O ihex
            $<TARGET_FILE:${target_name}>
            $<TARGET_FILE_DIR:${target_name}>/$<TARGET_FILE_BASE_NAME:${target_name}>.hex
        COMMAND ${CMAKE_OBJCOPY} -O binary
            $<TARGET_FILE:${target_name}>
            $<TARGET_FILE_DIR:${target_name}>/$<TARGET_FILE_BASE_NAME:${target_name}>.bin
        COMMENT "Generating ${target_name}.hex and ${target_name}.bin"
        VERBATIM
    )
endfunction()

function(add_firmware_target target_name)
    cmake_parse_arguments(FW "" "" "SOURCES;DEFINES" ${ARGN})
    add_executable(${target_name} EXCLUDE_FROM_ALL ${FW_SOURCES})
    target_include_directories(${target_name} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
    if(MX_APP_LINK_DIRS)
        target_link_directories(${target_name} PRIVATE ${MX_APP_LINK_DIRS})
    endif()
    target_link_libraries(${target_name} PRIVATE
        mx_app_objects
        ${MX_APP_LINK_LIBS}
        stm32cubemx
        robot_core
        app_common
    )
    if(FW_DEFINES)
        target_compile_definitions(${target_name} PRIVATE ${FW_DEFINES})
    endif()
    configure_firmware_outputs(${target_name})
endfunction()

set(CHASSIS_NORMAL_SOURCES
    User/App/chassis_app.cpp
    User/RTOS/chassis_control_task.cpp
    User/RTOS/comm_service_task.cpp
    User/RTOS/imu_task.cpp
    User/RTOS/safety_monitor_task.cpp
)

# 默认主目标：正式四舵轮底盘
target_sources(${CMAKE_PROJECT_NAME} PRIVATE ${CHASSIS_NORMAL_SOURCES})
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx
    robot_core
    app_common
)
configure_firmware_outputs(${CMAKE_PROJECT_NAME})

# 按需构建目标：带 VOFA 运动学/IMU 遥测的正式底盘
add_firmware_target(chassis-motion-check
    SOURCES ${CHASSIS_NORMAL_SOURCES}
    DEFINES CHASSIS_MOTION_TRACE=1
)

# 按需构建目标：带 VOFA 2D 里程计与双残差打滑遥测的正式底盘（12 通道，沿用 115200 bps）
add_firmware_target(chassis-odometry-check
    SOURCES ${CHASSIS_NORMAL_SOURCES}
    DEFINES CHASSIS_ODOMETRY_TRACE=1
)

# 按需构建目标：带 VOFA YAW 航向角闭环专用遥测的正式底盘（12 通道，沿用 115200 bps）
add_firmware_target(chassis-yaw-check
    SOURCES ${CHASSIS_NORMAL_SOURCES}
    DEFINES CHASSIS_YAW_TRACE=1
)

# 按需构建目标：带 VOFA 四轮理论/实测舵角与误差遥测的正式底盘（12 通道，沿用 115200 bps）
add_firmware_target(chassis-steer-check
    SOURCES ${CHASSIS_NORMAL_SOURCES}
    DEFINES CHASSIS_STEER_TRACE=1
)

# 按需构建目标：带 VOFA 小陀螺平移标定专用遥测的正式底盘（12 通道，沿用 115200 bps）
add_firmware_target(chassis-spin-check
    SOURCES ${CHASSIS_NORMAL_SOURCES}
    DEFINES CHASSIS_SPIN_TRACE=1
)

# 按需构建目标：带 VOFA 26Navigation USB VCP 解析与异常计数遥测的正式底盘（12 通道，沿用 115200 bps）
add_firmware_target(chassis-nav26-check
    SOURCES ${CHASSIS_NORMAL_SOURCES}
    DEFINES CHASSIS_NAV26_TRACE=1
)

# 按需构建目标：整车四轮直线阶跃调参固件
add_firmware_target(chassis-drive-step
    SOURCES User/App/chassis_step_app.cpp
)

# 按需构建目标：单舵轮调参固件（4 个调试模式）
add_firmware_target(swerve-drive-speed
    SOURCES
        User/App/swerve_tuning_app.cpp
        User/Debug/tuning_input.cpp
        User/Debug/motor_speed_debug.cpp
    DEFINES SWERVE_TUNING_MODE=SWERVE_TUNING_DRIVE_SPEED
)

add_firmware_target(swerve-drive-angle
    SOURCES
        User/App/swerve_tuning_app.cpp
        User/Debug/tuning_input.cpp
        User/Debug/drive_angle_debug.cpp
    DEFINES SWERVE_TUNING_MODE=SWERVE_TUNING_DRIVE_ANGLE
)

add_firmware_target(swerve-steer-speed
    SOURCES
        User/App/swerve_tuning_app.cpp
        User/Debug/tuning_input.cpp
        User/Debug/motor_speed_debug.cpp
    DEFINES SWERVE_TUNING_MODE=SWERVE_TUNING_STEERING_SPEED
)

add_firmware_target(swerve-steer-angle
    SOURCES
        User/App/swerve_tuning_app.cpp
        User/Debug/tuning_input.cpp
        User/Debug/steering_angle_debug.cpp
    DEFINES SWERVE_TUNING_MODE=SWERVE_TUNING_STEERING_ANGLE
)

# 按需构建目标：达妙 DM4310 单独测试台
add_firmware_target(dm4310-debug
    SOURCES
        User/Debug/dm4310_debug.cpp
        User/Debug/tuning_input.cpp
)

# 按需构建目标：发射机构机械单独测试（CAN1 ID1/2 无减速箱 M3508 摩擦轮 + ID3 M2006 拨弹盘）
add_firmware_target(shooter-test
    SOURCES
        User/App/shooter_test_app.cpp
)

# 按需构建目标：云台三轴独立测试（Pitch 大然 PD-01-45D + Yaw GM6020 + Roll 达妙 DM4310 折叠）
add_firmware_target(gimbal-test
    SOURCES
        User/App/gimbal_test_app.cpp
)

# 一键回归验证全部固件目标
add_custom_target(all-firmware
    DEPENDS
        ${CMAKE_PROJECT_NAME}
        chassis-motion-check
        chassis-odometry-check
        chassis-yaw-check
        chassis-steer-check
        chassis-spin-check
        chassis-nav26-check
        chassis-drive-step
        swerve-drive-speed
        swerve-drive-angle
        swerve-steer-speed
        swerve-steer-angle
        dm4310-debug
        shooter-test
        gimbal-test
)
