cmake_minimum_required(VERSION 3.22)
# Ninja 同样可能只安装在 STM32Cube 的工具目录中；保留有效的显式配置。
if(CMAKE_GENERATOR STREQUAL "Ninja" AND NOT CMAKE_MAKE_PROGRAM)
    file(GLOB _stm32_ninja_dirs "$ENV{LOCALAPPDATA}/stm32cube/bundles/ninja/*")
    list(SORT _stm32_ninja_dirs COMPARE NATURAL ORDER DESCENDING)
    find_program(CMAKE_MAKE_PROGRAM NAMES ninja
        HINTS ${_stm32_ninja_dirs} PATH_SUFFIXES bin REQUIRED)
endif()
# Select the cross compiler BEFORE project(), including plain cmake -S/-B use.
if(NOT DEFINED CMAKE_TOOLCHAIN_FILE)
    set(CMAKE_TOOLCHAIN_FILE "${CMAKE_CURRENT_LIST_DIR}/cmake/gcc-arm-none-eabi.cmake" CACHE FILEPATH "ARM toolchain")
endif()
project(zhukong LANGUAGES C ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Debug CACHE STRING "Build type" FORCE)
endif()
add_executable(${PROJECT_NAME})
add_subdirectory(cmake/stm32cubemx)
# 调试版复用v2硬件驱动；取消处理和调试入口留在v1，v2不改动。
set(V2_APP "${CMAKE_CURRENT_SOURCE_DIR}/../../../yundong_partv2/stm32/yundongv2/App")
target_sources(${PROJECT_NAME} PRIVATE
    App/Src/motion_control.c App/Src/camera_link.c
    App/Src/debug_control.c App/Src/debug_alignment.c
    ${V2_APP}/Src/zdt_motor.c ${V2_APP}/Src/zdt_motor_uart.c
    ${V2_APP}/Src/lift_motor.c ${V2_APP}/Src/imu_link.c
    ${V2_APP}/Src/servo_control.c ${V2_APP}/Src/servo_trajectory.c)
target_include_directories(${PROJECT_NAME} BEFORE PRIVATE
    App/Inc ${V2_APP}/Inc ../../../yundong_partv2/shared ../../shared)
target_link_libraries(${PROJECT_NAME} stm32cubemx m)
target_link_options(${PROJECT_NAME} PRIVATE "LINKER:-u,_printf_float")
add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${PROJECT_NAME}> ${PROJECT_NAME}.hex
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${PROJECT_NAME}> ${PROJECT_NAME}.bin
    COMMAND ${CMAKE_SIZE} $<TARGET_FILE:${PROJECT_NAME}> VERBATIM)
