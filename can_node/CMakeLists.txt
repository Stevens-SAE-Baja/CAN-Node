# CAN I/O Node v1 - STM32H503RBT6 (128 KB flash / 32 KB RAM), 25 MHz HSE.
# Hardware: electrical/can_node
cmake_minimum_required(VERSION 3.22)

if(NOT CMAKE_TOOLCHAIN_FILE)
    set(CMAKE_TOOLCHAIN_FILE ${CMAKE_CURRENT_SOURCE_DIR}/../cmake/arm-none-eabi.cmake)
endif()

project(can_node C ASM)

# ---- The app: apps/<USER_APP>/app.c (+ more .c files) and app.cmake ----
# USER_APP is a folder under can_node/apps (or an absolute path): starter, examples/01_blink, my_app, ...
set(USER_APP "telemetry_node" CACHE STRING "App folder under can_node/apps, e.g. telemetry_node or examples/01_blink")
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
set(APP_USE_GPS ON)
set(APP_USE_IMU ON)
set(APP_LOOP_MS 10)
include(${APP_DIR}/app.cmake)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${APP_DIR}/app.cmake)

# -D options on the command line override app.cmake (empty = use app.cmake).
set(NODE_ID "" CACHE STRING "CAN node id 0..15 (empty: APP_NODE_ID from app.cmake)")
set(NODE_GPS "" CACHE STRING "GPS driver ON/OFF (empty: APP_USE_GPS from app.cmake)")
set(NODE_IMU "" CACHE STRING "IMU driver ON/OFF (empty: APP_USE_IMU from app.cmake)")
set(IMU_RATE_HZ "50" CACHE STRING "IMU report rate in Hz (1..100)")

set(CFG_NODE_ID ${APP_NODE_ID})
set(CFG_GPS ${APP_USE_GPS})
set(CFG_IMU ${APP_USE_IMU})
if(NOT NODE_ID STREQUAL "")
    set(CFG_NODE_ID ${NODE_ID})
endif()
if(NOT NODE_GPS STREQUAL "")
    set(CFG_GPS ${NODE_GPS})
endif()
if(NOT NODE_IMU STREQUAL "")
    set(CFG_IMU ${NODE_IMU})
endif()

if(NOT CFG_NODE_ID MATCHES "^[0-9]+$" OR CFG_NODE_ID LESS 0 OR CFG_NODE_ID GREATER 15)
    message(FATAL_ERROR "APP_NODE_ID / NODE_ID must be 0..15 (got '${CFG_NODE_ID}')")
endif()
if(NOT APP_LOOP_MS MATCHES "^[0-9]+$" OR APP_LOOP_MS LESS 1 OR APP_LOOP_MS GREATER 1000)
    message(FATAL_ERROR "APP_LOOP_MS must be 1..1000 (got '${APP_LOOP_MS}')")
endif()
if(NOT IMU_RATE_HZ MATCHES "^[0-9]+$" OR IMU_RATE_HZ LESS 1 OR IMU_RATE_HZ GREATER 100)
    message(FATAL_ERROR "IMU_RATE_HZ must be 1..100 (got '${IMU_RATE_HZ}')")
endif()
foreach(opt CFG_GPS CFG_IMU)
    string(TOUPPER "${${opt}}" val)
    if(val MATCHES "^(ON|TRUE|YES|1)$")
        set(${opt}_VALUE 1)
    elseif(val MATCHES "^(OFF|FALSE|NO|0)$")
        set(${opt}_VALUE 0)
    else()
        message(FATAL_ERROR "APP_USE_GPS / APP_USE_IMU / NODE_GPS / NODE_IMU must be ON or OFF (got '${${opt}}')")
    endif()
endforeach()

# Sources: every .c file of the app (sim_inputs.c is for the PC simulator only), the harness, the drivers.
file(GLOB APP_SOURCES CONFIGURE_DEPENDS ${APP_DIR}/*.c)
list(FILTER APP_SOURCES EXCLUDE REGEX "/sim_inputs\\.c$")
set(NODE_GPS_SOURCES)
if(CFG_GPS_VALUE)
    set(NODE_GPS_SOURCES Core/Src/gps.c)
endif()
set(NODE_IMU_SOURCES)
if(CFG_IMU_VALUE)
    set(NODE_IMU_SOURCES Core/Src/imu.c)
endif()
message(STATUS "App ${APP_NAME}: node id ${CFG_NODE_ID}, GPS ${CFG_GPS_VALUE}, IMU ${CFG_IMU_VALUE}, "
               "loop ${APP_LOOP_MS} ms")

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
        harness/Src/node_common.c
        harness/Src/node_board.c
        harness/Src/node_fault.c
        ${NODE_GPS_SOURCES}
        ${NODE_IMU_SOURCES}
        ${APP_SOURCES}
)
target_include_directories(can_node PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../common/Inc
    ${CMAKE_CURRENT_SOURCE_DIR}/harness/Inc ${APP_DIR})
target_compile_definitions(can_node PRIVATE CAN_NODE_ID=${CFG_NODE_ID} CAN_NODE_GPS=${CFG_GPS_VALUE}
    CAN_NODE_IMU=${CFG_IMU_VALUE} IMU_RATE_HZ=${IMU_RATE_HZ} APP_LOOP_MS=${APP_LOOP_MS} APP_NAME="${APP_NAME}")
# Only the app's own code gets these: a student's slip should stop the build, not become a warning in a log.
set_source_files_properties(${APP_SOURCES} PROPERTIES COMPILE_OPTIONS
    "-Werror=implicit-function-declaration;-Werror=return-type;-Werror=incompatible-pointer-types;-Werror=int-conversion;-Wno-double-promotion")
