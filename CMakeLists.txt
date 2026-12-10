# CAN I/O Node v1 - STM32H503RBT6 (128 KB flash / 32 KB RAM), 25 MHz HSE.
# Hardware: electrical/can_node
cmake_minimum_required(VERSION 3.22)

if(NOT CMAKE_TOOLCHAIN_FILE)
    set(CMAKE_TOOLCHAIN_FILE ${CMAKE_CURRENT_SOURCE_DIR}/cmake/arm-none-eabi.cmake)
endif()

project(can_node C ASM)

# ---- The app: apps/<USER_APP>/app.c (+ more .c files) and app.cmake ----
# USER_APP is a folder under apps (or an absolute path): starter, examples/01_blink, my_app, ...
set(USER_APP "telemetry_node" CACHE STRING "App folder under apps, e.g. telemetry_node or examples/01_blink")
string(REGEX REPLACE "/+$" "" USER_APP "${USER_APP}")
get_filename_component(APP_DIR "${USER_APP}" ABSOLUTE BASE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/apps)
if(NOT EXISTS ${APP_DIR}/app.c)
    file(GLOB_RECURSE APP_LIST RELATIVE ${CMAKE_CURRENT_SOURCE_DIR}/apps ${CMAKE_CURRENT_SOURCE_DIR}/apps/*/app.c)
    list(TRANSFORM APP_LIST REPLACE "/app\\.c$" "")
    list(JOIN APP_LIST "\n    " APP_LIST_TEXT)
    message(FATAL_ERROR "USER_APP='${USER_APP}': no app.c in ${APP_DIR}\n"
                        "Available apps (use -DUSER_APP=<name>):\n    ${APP_LIST_TEXT}")
endif()
if(NOT EXISTS ${APP_DIR}/app.cmake)
    message(FATAL_ERROR "USER_APP='${USER_APP}': ${APP_DIR}/app.cmake is missing")
endif()
get_filename_component(APP_NAME "${APP_DIR}" NAME)

# app.cmake settings are normal variables, set again on every configure, so an old value can never stay behind.
set(APP_NODE_ID 0)
set(APP_LOOP_MS 10)
set(APP_DRIVERS "")
include(${APP_DIR}/app.cmake)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${APP_DIR}/app.cmake)
if(DEFINED APP_USE_GPS OR DEFINED APP_USE_IMU)
    message(FATAL_ERROR "${APP_DIR}/app.cmake: APP_USE_GPS and APP_USE_IMU do not exist any more. "
                        "The GPS and the IMU are drivers now: set(APP_DRIVERS gps bno086)")
endif()

# A -D option on the command line overrides app.cmake (empty = use app.cmake).
set(NODE_ID "" CACHE STRING "CAN node id 0..15 (empty: APP_NODE_ID from app.cmake)")
set(CFG_NODE_ID ${APP_NODE_ID})
if(NOT NODE_ID STREQUAL "")
    set(CFG_NODE_ID ${NODE_ID})
endif()

if(NOT CFG_NODE_ID MATCHES "^[0-9]+$" OR CFG_NODE_ID LESS 0 OR CFG_NODE_ID GREATER 15)
    message(FATAL_ERROR "APP_NODE_ID / NODE_ID must be 0..15 (got '${CFG_NODE_ID}')")
endif()
if(NOT APP_LOOP_MS MATCHES "^[0-9]+$" OR APP_LOOP_MS LESS 1 OR APP_LOOP_MS GREATER 1000)
    message(FATAL_ERROR "APP_LOOP_MS must be 1..1000 (got '${APP_LOOP_MS}')")
endif()

# Sources: every .c file of the app (sim_inputs.c is for the PC simulator only) and of each driver in APP_DRIVERS
# (drivers/<name>/*.c; sim_device.c is the simulated device, for the PC simulator only), plus the harness.
file(GLOB APP_SOURCES CONFIGURE_DEPENDS ${APP_DIR}/*.c)
list(FILTER APP_SOURCES EXCLUDE REGEX "/sim_inputs\\.c$")
list(REMOVE_DUPLICATES APP_DRIVERS)
set(DRIVER_SOURCES)
set(DRIVER_INCLUDE_DIRS)
foreach(drv IN LISTS APP_DRIVERS)
    if(NOT EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/drivers/${drv})
        file(GLOB DRIVER_LIST RELATIVE ${CMAKE_CURRENT_SOURCE_DIR}/drivers ${CMAKE_CURRENT_SOURCE_DIR}/drivers/*)
        list(JOIN DRIVER_LIST " " DRIVER_LIST_TEXT)
        message(FATAL_ERROR "APP_DRIVERS: there is no driver '${drv}' in ${CMAKE_CURRENT_SOURCE_DIR}/drivers\n"
                            "Available drivers: ${DRIVER_LIST_TEXT}")
    endif()
    file(GLOB DRV_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/drivers/${drv}/*.c)
    list(FILTER DRV_SOURCES EXCLUDE REGEX "/sim_device\\.c$")
    list(APPEND DRIVER_SOURCES ${DRV_SOURCES})
    list(APPEND DRIVER_INCLUDE_DIRS ${CMAKE_CURRENT_SOURCE_DIR}/drivers/${drv})
endforeach()
message(STATUS "App ${APP_NAME}: node id ${CFG_NODE_ID}, loop ${APP_LOOP_MS} ms, drivers: ${APP_DRIVERS}")

include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/stm32h5_threadx.cmake)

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
        harness/Src/node_common.c
        harness/Src/node_float.c
        harness/Src/node_sched.c
        common/Src/can_channels.c
        harness/Src/node_board.c
        harness/Src/node_pins.c
        harness/Src/node_pwm.c
        harness/Src/node_bus.c
        harness/Src/node_fault.c
        ${DRIVER_SOURCES}
        ${APP_SOURCES}
)
target_include_directories(can_node PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/common/Inc
    ${CMAKE_CURRENT_SOURCE_DIR}/harness/Inc ${APP_DIR} ${DRIVER_INCLUDE_DIRS})
target_compile_definitions(can_node PRIVATE CAN_NODE_ID=${CFG_NODE_ID} APP_LOOP_MS=${APP_LOOP_MS}
    APP_NAME="${APP_NAME}")
# Only app and driver code gets these: a student's slip should stop the build, not become a warning in a log.
# -fsingle-precision-constant: in app code a constant like 0.5 is a float, not a double (the CPU has no double
# hardware, a double calculation is slow software math in the firmware). Drivers are written with float constants.
set(APP_FLAGS "-Os;-Werror=implicit-function-declaration;-Werror=return-type;-Werror=incompatible-pointer-types;-Werror=int-conversion")
set_source_files_properties(${APP_SOURCES} PROPERTIES COMPILE_OPTIONS "${APP_FLAGS};-fsingle-precision-constant")
# Drivers, the harness and the shared channel code are checked for an accidental double: -Wdouble-promotion.
# (Not for the app: beginners would get warnings about the way C passes a float to node_log().) The harness and the
# shared channel code are built for size in every build type: the image must leave room for the app.
set_source_files_properties(${DRIVER_SOURCES} PROPERTIES COMPILE_OPTIONS "${APP_FLAGS};-Wdouble-promotion")
set_source_files_properties(
    harness/Src/node_common.c harness/Src/node_sched.c harness/Src/node_board.c harness/Src/node_pins.c harness/Src/node_pwm.c
    harness/Src/node_bus.c harness/Src/node_fault.c harness/Src/node_float.c common/Src/can_channels.c PROPERTIES COMPILE_OPTIONS "-Os;-Wdouble-promotion")
