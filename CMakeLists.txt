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

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    ${CMAKE_CURRENT_SOURCE_DIR}
)

target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    User/BSP/bsp_uart.cpp
    User/Device/DR16.cpp
    User/Module/Vofa.cpp
    User/RTOS/vofa_task.cpp
)

option(DM4310_DEBUG_APP "Build the standalone DM4310 motor debugger" OFF)
if(DM4310_DEBUG_APP)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        User/Debug/dm4310_debug.cpp
        User/Debug/tuning_input.cpp
        User/BSP/bsp_can.cpp
        User/Device/DM4310.cpp
        User/Control/pid.cpp
    )
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE DM4310_DEBUG_APP=1)
    set_target_properties(${CMAKE_PROJECT_NAME} PROPERTIES OUTPUT_NAME dm4310-debug)
else()
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        Core/Src/App.cpp

        User/BSP/bsp_can.cpp
        User/BSP/bsp_spi.cpp
        User/BSP/bsp_i2c.cpp
        User/BSP/bsp_imu_heater.cpp

        User/Device/DM4310.cpp
        User/Device/GM6020.cpp
        User/Device/M3508.cpp
        User/Device/bmi088.cpp

        User/Algorithm/mahony.cpp
        User/Algorithm/swerve_kinematics.cpp

        User/Control/pid.cpp

        User/Module/IMU.cpp
        User/Module/SwerveModule.cpp
        User/Module/chassis.cpp
        User/Module/chassis_remote.cpp

        User/RTOS/chassis_control_task.cpp
        User/RTOS/gimbal_control_task.cpp
        User/RTOS/shooter_control_task.cpp
        User/RTOS/comm_service_task.cpp
        User/RTOS/imu_task.cpp
    )

    set(CHASSIS_MODE NORMAL CACHE STRING "Chassis control mode")
    set(chassis_modes NORMAL DRIVE_SPEED STEERING_SPEED STEERING_ANGLE DRIVE_ANGLE)
    set_property(CACHE CHASSIS_MODE PROPERTY STRINGS ${chassis_modes})
    if(NOT CHASSIS_MODE IN_LIST chassis_modes)
        message(FATAL_ERROR "Unsupported CHASSIS_MODE: ${CHASSIS_MODE}")
    endif()

    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
        CHASSIS_CONTROL_MODE=CHASSIS_MODE_${CHASSIS_MODE}
    )

    option(CHASSIS_MOTION_TRACE "Publish chassis motion feedback to VOFA" OFF)
    if(CHASSIS_MOTION_TRACE)
        if(NOT CHASSIS_MODE STREQUAL "NORMAL")
            message(FATAL_ERROR "Motion trace uses the normal chassis controller")
        endif()
        target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE CHASSIS_MOTION_TRACE=1)
    endif()

    if(NOT CHASSIS_MODE STREQUAL "NORMAL")
        target_sources(${CMAKE_PROJECT_NAME} PRIVATE User/Debug/tuning_input.cpp)
    endif()
    if(CHASSIS_MODE STREQUAL "DRIVE_ANGLE")
        target_sources(${CMAKE_PROJECT_NAME} PRIVATE User/Debug/drive_angle_debug.cpp)
    elseif(CHASSIS_MODE STREQUAL "STEERING_ANGLE")
        target_sources(${CMAKE_PROJECT_NAME} PRIVATE User/Debug/steering_angle_debug.cpp)
    elseif(CHASSIS_MODE STREQUAL "DRIVE_SPEED" OR CHASSIS_MODE STREQUAL "STEERING_SPEED")
        target_sources(${CMAKE_PROJECT_NAME} PRIVATE User/Debug/motor_speed_debug.cpp)
    endif()
endif()

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)


# 启用浮点printf支持  
set(CMAKE_C_LINK_FLAGS "${CMAKE_C_LINK_FLAGS} -u _printf_float")  
set(CMAKE_CXX_LINK_FLAGS "${CMAKE_CXX_LINK_FLAGS} -u _printf_float")  
set(CMAKE_C_LINK_FLAGS "${CMAKE_C_LINK_FLAGS} -u _scanf_float")  
set(CMAKE_CXX_LINK_FLAGS "${CMAKE_CXX_LINK_FLAGS} -u _scanf_float")

# Generate Intel HEX and raw binary images next to the ELF after linking.
add_custom_command(TARGET ${CMAKE_PROJECT_NAME} POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O ihex
        $<TARGET_FILE:${CMAKE_PROJECT_NAME}>
        $<TARGET_FILE_DIR:${CMAKE_PROJECT_NAME}>/$<TARGET_FILE_BASE_NAME:${CMAKE_PROJECT_NAME}>.hex
    COMMAND ${CMAKE_OBJCOPY} -O binary
        $<TARGET_FILE:${CMAKE_PROJECT_NAME}>
        $<TARGET_FILE_DIR:${CMAKE_PROJECT_NAME}>/$<TARGET_FILE_BASE_NAME:${CMAKE_PROJECT_NAME}>.bin
    COMMENT "Generating HEX and BIN images"
    VERBATIM
)
