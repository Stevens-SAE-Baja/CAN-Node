# CAN I/O Node v1 - STM32H503RBT6 (128 KB flash / 32 KB RAM), 25 MHz HSE.
# Hardware: electrical/can_node
cmake_minimum_required(VERSION 3.22)

if(NOT CMAKE_TOOLCHAIN_FILE)
    set(CMAKE_TOOLCHAIN_FILE ${CMAKE_CURRENT_SOURCE_DIR}/../cmake/arm-none-eabi.cmake)
endif()

project(can_node C ASM)

# CAN node id 0..15 (node data ID low nibble, see common/Inc/can_proto.h).
set(NODE_ID "0" CACHE STRING "CAN node id (0..15)")
if(NOT NODE_ID MATCHES "^[0-9]+$" OR NODE_ID LESS 0 OR NODE_ID GREATER 15)
    message(FATAL_ERROR "NODE_ID must be 0..15 (got '${NODE_ID}')")
endif()
message(STATUS "CAN node id ${NODE_ID}")

# BNO086 IMU on I2C2 (Core/Src/imu.c) and its CAN report rate 1..100 Hz.
option(NODE_IMU "Build the BNO086 IMU driver and publish it over CAN" ON)
set(IMU_RATE_HZ "50" CACHE STRING "IMU report rate in Hz (1..100)")
if(NOT IMU_RATE_HZ MATCHES "^[0-9]+$" OR IMU_RATE_HZ LESS 1 OR IMU_RATE_HZ GREATER 100)
    message(FATAL_ERROR "IMU_RATE_HZ must be 1..100 (got '${IMU_RATE_HZ}')")
endif()
if(NODE_IMU)
    set(NODE_IMU_SOURCES Core/Src/imu.c)
    set(NODE_IMU_VALUE 1)
    message(STATUS "IMU enabled, ${IMU_RATE_HZ} Hz")
else()
    set(NODE_IMU_SOURCES)
    set(NODE_IMU_VALUE 0)
    message(STATUS "IMU disabled")
endif()

include(${CMAKE_CURRENT_SOURCE_DIR}/../cmake/stm32h5_threadx.cmake)

stm32h5_threadx_firmware(can_node
    DEVICE  STM32H503xx
    LINKER  ${CMAKE_CURRENT_SOURCE_DIR}/STM32H503xx_FLASH.ld
    SOURCES
        Core/Startup/startup_stm32h503xx.s
        Core/Startup/tx_initialize_low_level.S
        Core/Src/system_stm32h5xx.c
        Core/Src/main.c
        Core/Src/app_threadx.c
        Core/Src/stm32h5xx_it.c
        Core/Src/syscalls.c
        Core/Src/can_if.c
        Core/Src/ota.c
        Core/Src/ota_port.c
        Core/Src/wdg.c
        Core/Src/gps.c
        ${NODE_IMU_SOURCES}
)
target_include_directories(can_node PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../common/Inc)
target_compile_definitions(can_node PRIVATE CAN_NODE_ID=${NODE_ID}
    CAN_NODE_IMU=${NODE_IMU_VALUE} IMU_RATE_HZ=${IMU_RATE_HZ})
