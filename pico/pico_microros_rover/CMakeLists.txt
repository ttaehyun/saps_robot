cmake_minimum_required(VERSION 3.13)

# Default to Raspberry Pi Pico 2 W (RP2350)
set(PICO_BOARD pico2_w CACHE STRING "Board type")

# Pull in Raspberry Pi Pico SDK (requires PICO_SDK_PATH environment variable)
include($ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake)

project(pico_microros_rover C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

pico_sdk_init()

# Locate micro_ros_raspberrypi_pico_sdk path
if(NOT DEFINED MICRO_ROS_PICO_SDK_PATH)
    if(DEFINED ENV{MICRO_ROS_PICO_SDK_PATH})
        set(MICRO_ROS_PICO_SDK_PATH $ENV{MICRO_ROS_PICO_SDK_PATH})
    else()
        set(MICRO_ROS_PICO_SDK_PATH "${CMAKE_CURRENT_SOURCE_DIR}/../micro_ros_raspberrypi_pico_sdk")
    endif()
endif()

link_directories(${MICRO_ROS_PICO_SDK_PATH}/libmicroros)
include_directories(
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${MICRO_ROS_PICO_SDK_PATH}/libmicroros/include
)

SET(CMAKE_C_FLAGS  "${CMAKE_C_FLAGS} -ffunction-sections -fdata-sections")
SET(CMAKE_CXX_FLAGS  "${CMAKE_CXX_FLAGS} -ffunction-sections -fdata-sections")

# ============================================================================
# Target 1: [1단계 검증] pico_stage1_ping.uf2
# ============================================================================
add_executable(pico_stage1_ping
    src/stage1_ping_main.cpp
    src/pico_uart_transports.cpp
)
target_link_libraries(pico_stage1_ping
    pico_stdlib
    pico_cyw43_arch_none
    microros
)
pico_enable_stdio_usb(pico_stage1_ping 1)
pico_enable_stdio_uart(pico_stage1_ping 0)
target_compile_definitions(pico_stage1_ping PUBLIC
    PICO_UART_ENABLE_CRLF_SUPPORT=0
    PICO_STDIO_ENABLE_CRLF_SUPPORT=0
    PICO_STDIO_DEFAULT_CRLF=0
)
pico_add_extra_outputs(pico_stage1_ping)

# ============================================================================
# Target 2: [2단계 통합] pico_microros_rover.uf2
# ============================================================================
add_executable(pico_microros_rover
    src/main_rover.cpp
    src/pico_uart_transports.cpp
)
target_link_libraries(pico_microros_rover
    pico_stdlib
    pico_multicore
    pico_cyw43_arch_none
    hardware_i2c
    hardware_gpio
    hardware_watchdog
    microros
)
pico_enable_stdio_usb(pico_microros_rover 1)
pico_enable_stdio_uart(pico_microros_rover 0)
target_compile_definitions(pico_microros_rover PUBLIC
    PICO_UART_ENABLE_CRLF_SUPPORT=0
    PICO_STDIO_ENABLE_CRLF_SUPPORT=0
    PICO_STDIO_DEFAULT_CRLF=0
)
pico_add_extra_outputs(pico_microros_rover)
