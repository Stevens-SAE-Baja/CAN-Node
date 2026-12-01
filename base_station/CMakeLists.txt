# Base station - HaLow AP (192.168.1.50): polls the vehicle ECU's `telem` over the bridge, caches the reply, UDP
# service on port 4210. No CAN. STM32H563RIT6 (2 MB flash / 640 KB RAM), 25 MHz HSE. Board support: ../ecu_platform.
# Hardware: electrical/central_telemetry_computer (folder name predates the ECU rename)
cmake_minimum_required(VERSION 3.22)

if(NOT CMAKE_TOOLCHAIN_FILE)
    set(CMAKE_TOOLCHAIN_FILE ${CMAKE_CURRENT_SOURCE_DIR}/../cmake/arm-none-eabi.cmake)
endif()

project(base_station C ASM)

include(${CMAKE_CURRENT_SOURCE_DIR}/../cmake/stm32h5_threadx.cmake)
include(${CMAKE_CURRENT_SOURCE_DIR}/../ecu_platform/ecu_platform.cmake)

set(VEHICLE_IP "192.168.1.51" CACHE STRING "Vehicle ECU IPv4 address (polled for `telem`)")
set(BASE_POLL_MS "100" CACHE STRING "Poll period in ms (100..5000)")
if(NOT VEHICLE_IP MATCHES "^(0|[1-9][0-9]*)\\.(0|[1-9][0-9]*)\\.(0|[1-9][0-9]*)\\.(0|[1-9][0-9]*)$")
    message(FATAL_ERROR "VEHICLE_IP must be a dotted IPv4 address without leading zeros, got '${VEHICLE_IP}'")
endif()
string(REPLACE "." ";" VEHICLE_IP_OCTETS "${VEHICLE_IP}")
foreach(octet IN LISTS VEHICLE_IP_OCTETS)
    if(octet GREATER 255)
        message(FATAL_ERROR "VEHICLE_IP octet ${octet} is out of range 0-255")
    endif()
endforeach()
string(REPLACE "." "," VEHICLE_IP_BYTES "${VEHICLE_IP}")
if(NOT BASE_POLL_MS MATCHES "^[0-9]+$" OR BASE_POLL_MS LESS 100 OR BASE_POLL_MS GREATER 5000)
    message(FATAL_ERROR "BASE_POLL_MS must be 100..5000, got '${BASE_POLL_MS}'")
endif()
message(STATUS "Base poll of ${VEHICLE_IP} every ${BASE_POLL_MS} ms")

ecu_firmware(base_station
    ROLE AP
    IP_DEFAULT 192.168.1.50
    SOURCES
        Core/Src/app.c
        Core/Src/base_poll.c
        Core/Src/service.c
)
target_compile_definitions(base_station PRIVATE VEHICLE_IP_BYTES=${VEHICLE_IP_BYTES} BASE_POLL_MS=${BASE_POLL_MS})
