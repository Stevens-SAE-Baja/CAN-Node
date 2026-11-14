# CAN I/O Node v1 - STM32H503RBT6 (128 KB flash / 32 KB RAM), 25 MHz HSE.
# Hardware: electrical/can_node
cmake_minimum_required(VERSION 3.22)

if(NOT CMAKE_TOOLCHAIN_FILE)
    set(CMAKE_TOOLCHAIN_FILE ${CMAKE_CURRENT_SOURCE_DIR}/../cmake/arm-none-eabi.cmake)
endif()

project(can_node C ASM)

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
)
