# Vehicle ECU - HaLow STA (192.168.1.51): CAN node table (FDCAN1, node data 0x200..0x2FF) + UDP service on port 4210.
# STM32H563RIT6 (2 MB flash / 640 KB RAM), 25 MHz HSE. Board support: ../ecu_platform.
# Hardware: electrical/central_telemetry_computer (folder name predates the ECU rename)
cmake_minimum_required(VERSION 3.22)

if(NOT CMAKE_TOOLCHAIN_FILE)
    set(CMAKE_TOOLCHAIN_FILE ${CMAKE_CURRENT_SOURCE_DIR}/../cmake/arm-none-eabi.cmake)
endif()

project(vehicle_ecu C ASM)

include(${CMAKE_CURRENT_SOURCE_DIR}/../cmake/stm32h5_threadx.cmake)
include(${CMAKE_CURRENT_SOURCE_DIR}/../ecu_platform/ecu_platform.cmake)

ecu_firmware(vehicle_ecu
    ROLE STA
    IP_DEFAULT 192.168.1.51
    SOURCES
        Core/Src/app.c
        Core/Src/can_if.c
        Core/Src/nodes.c
        Core/Src/ota_relay_port.c
        Core/Src/service.c
)
