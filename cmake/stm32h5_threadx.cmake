# Shared build rules for the STM32H5 + ThreadX boards (can_node/, vehicle_ecu/, base_station/).
#
# Usage, from a board's CMakeLists.txt after project():
#   include(${CMAKE_CURRENT_SOURCE_DIR}/../cmake/stm32h5_threadx.cmake)
#   stm32h5_threadx_firmware(<target>
#       DEVICE   STM32H563xx                       # CMSIS device define
#       LINKER   <path to .ld>
#       SOURCES  <startup .s, low-level .S, app .c files...>
#       [INCLUDE_DIRS <dirs...>]                   # extra include dirs for every library (e.g. a shared
#                                                  # platform's tx_user.h / stm32h5xx_hal_conf.h / fx_user.h)
#       [FILEX])                                   # also build Azure/Eclipse FileX (third_party/filex);
#                                                  # the board then supplies fx_user.h
#
# Builds ThreadX and the ST HAL as static libraries for that board (tx_user.h and stm32h5xx_hal_conf.h are
# found in the board's Core/Inc or in INCLUDE_DIRS), links the .elf, writes .hex/.bin, and adds
# a `flash` target that programs the board through a Black Magic Probe (tools/bmp_flash.py).

get_filename_component(STM32H5_REPO_ROOT ${CMAKE_CURRENT_LIST_DIR}/.. ABSOLUTE)
set(THIRD_PARTY ${STM32H5_REPO_ROOT}/third_party)
if(NOT EXISTS ${THIRD_PARTY}/threadx/common/src/tx_thread_create.c)
    message(FATAL_ERROR "Submodules missing. Run (in ${STM32H5_REPO_ROOT}): git submodule update --init")
endif()

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Debug)
endif()

set(BMP_PORT "" CACHE STRING "Black Magic Probe GDB serial port (empty = auto-detect)")
option(BMP_TPWR "Power the target from the probe (monitor tpwr enable) before flashing" ON)
find_package(Python3 COMPONENTS Interpreter)

function(stm32h5_threadx_firmware TARGET)
    cmake_parse_arguments(FW "FILEX" "DEVICE;LINKER" "SOURCES;INCLUDE_DIRS" ${ARGN})
    if(NOT FW_DEVICE OR NOT FW_LINKER OR NOT FW_SOURCES)
        message(FATAL_ERROR "stm32h5_threadx_firmware: DEVICE, LINKER and SOURCES are required")
    endif()

    # Cortex-M33 with single-precision FPU (every STM32H5)
    set(MCU_FLAGS -mcpu=cortex-m33 -mthumb -mfpu=fpv5-sp-d16 -mfloat-abi=hard)

    add_library(mcu_settings INTERFACE)
    target_compile_options(mcu_settings INTERFACE
        ${MCU_FLAGS}
        -ffunction-sections -fdata-sections
        $<$<COMPILE_LANGUAGE:C>:-Wall -Wextra>
        $<$<COMPILE_LANGUAGE:ASM>:-x assembler-with-cpp>
        $<$<CONFIG:Debug>:-Og -g3>
        $<$<CONFIG:Release>:-O2 -g>
    )
    target_compile_definitions(mcu_settings INTERFACE
        ${FW_DEVICE}
        USE_HAL_DRIVER
        TX_INCLUDE_USER_DEFINE_FILE
        TX_SINGLE_MODE_NON_SECURE=1   # TrustZone off (TZEN=0 factory default; H503 has none)
        $<$<CONFIG:Debug>:DEBUG>
    )
    target_include_directories(mcu_settings INTERFACE
        ${CMAKE_CURRENT_SOURCE_DIR}/Core/Inc
        ${FW_INCLUDE_DIRS}
        ${THIRD_PARTY}/cmsis_core/Include
        ${THIRD_PARTY}/cmsis_device_h5/Include
        ${THIRD_PARTY}/stm32h5xx_hal_driver/Inc
    )

    # ThreadX, Cortex-M33 GNU port. Each board supplies its own tx_initialize_low_level.S.
    set(TX_PORT_DIR ${THIRD_PARTY}/threadx/ports/cortex_m33/gnu)
    file(GLOB THREADX_SOURCES
        ${THIRD_PARTY}/threadx/common/src/*.c
        ${TX_PORT_DIR}/src/*.c
        ${TX_PORT_DIR}/src/*.S
    )
    list(FILTER THREADX_SOURCES EXCLUDE REGEX "/(tx_initialize_low_level|tx_misra)\\.S$")
    add_library(threadx STATIC ${THREADX_SOURCES})
    target_include_directories(threadx PUBLIC ${THIRD_PARTY}/threadx/common/inc ${TX_PORT_DIR}/inc)
    target_link_libraries(threadx PUBLIC mcu_settings)
    target_compile_options(threadx PRIVATE $<$<COMPILE_LANGUAGE:C>:-Wno-unused-parameter>)

    # ST HAL (+ LL helpers such as ll_sdmmc used by HAL_SDIO): every source is built; modules not enabled in the board's stm32h5xx_hal_conf.h compile to nothing.
    file(GLOB HAL_SOURCES ${THIRD_PARTY}/stm32h5xx_hal_driver/Src/stm32h5xx_hal*.c
                                  ${THIRD_PARTY}/stm32h5xx_hal_driver/Src/stm32h5xx_ll_*.c)
    list(FILTER HAL_SOURCES EXCLUDE REGEX "_template\\.c$")
    add_library(stm32h5_hal STATIC ${HAL_SOURCES})
    target_link_libraries(stm32h5_hal PUBLIC mcu_settings)
    target_compile_options(stm32h5_hal PRIVATE -Wno-unused-parameter)

    # FileX (optional): file system on top of ThreadX. Board supplies fx_user.h (FX_INCLUDE_USER_DEFINE_FILE).
    if(FW_FILEX)
        set(FX_PORT_DIR ${THIRD_PARTY}/filex/ports/cortex_m33/gnu)
        if(NOT EXISTS ${THIRD_PARTY}/filex/common/src/fx_media_open.c)
            message(FATAL_ERROR "FileX submodule missing. Run (in ${STM32H5_REPO_ROOT}): git submodule update --init")
        endif()
        file(GLOB FILEX_SOURCES ${THIRD_PARTY}/filex/common/src/*.c)
        add_library(filex STATIC ${FILEX_SOURCES})
        target_include_directories(filex PUBLIC ${THIRD_PARTY}/filex/common/inc ${FX_PORT_DIR}/inc)
        target_compile_definitions(filex PUBLIC FX_INCLUDE_USER_DEFINE_FILE)
        target_link_libraries(filex PUBLIC threadx mcu_settings)
        target_compile_options(filex PRIVATE $<$<COMPILE_LANGUAGE:C>:-Wno-unused-parameter>)
    endif()

    add_executable(${TARGET} ${FW_SOURCES})
    set_target_properties(${TARGET} PROPERTIES SUFFIX .elf LINK_DEPENDS ${FW_LINKER})
    target_link_libraries(${TARGET} PRIVATE threadx stm32h5_hal mcu_settings)
    if(FW_FILEX)
        target_link_libraries(${TARGET} PRIVATE filex)
    endif()
    target_link_options(${TARGET} PRIVATE
        ${MCU_FLAGS}
        -T${FW_LINKER}
        --specs=nano.specs
        --specs=nosys.specs
        -Wl,--gc-sections
        -Wl,--print-memory-usage
        -Wl,-Map=$<TARGET_FILE_DIR:${TARGET}>/${TARGET}.map
    )
    add_custom_command(TARGET ${TARGET} POST_BUILD
        COMMAND ${CMAKE_OBJCOPY} -O ihex   $<TARGET_FILE:${TARGET}> ${TARGET}.hex
        COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${TARGET}> ${TARGET}.bin
        COMMAND ${CMAKE_SIZE} $<TARGET_FILE:${TARGET}>
        WORKING_DIRECTORY $<TARGET_FILE_DIR:${TARGET}>
    )

    # `cmake --build build --target flash`
    if(Python3_FOUND)
        add_custom_target(flash
            COMMAND ${Python3_EXECUTABLE} ${STM32H5_REPO_ROOT}/tools/bmp_flash.py
                    $<$<BOOL:${BMP_PORT}>:--port=${BMP_PORT}>
                    $<$<BOOL:${BMP_TPWR}>:--tpwr>
                    $<TARGET_FILE_DIR:${TARGET}>/${TARGET}.bin
            DEPENDS ${TARGET}
            USES_TERMINAL
        )
    endif()
endfunction()
