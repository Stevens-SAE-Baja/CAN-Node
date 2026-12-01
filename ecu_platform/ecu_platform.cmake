# Shared ECU board support (STM32H563 + ThreadX + Morse Micro morselib HaLow + Ethernet bridge), used by the firmware
# projects vehicle_ecu/ (HaLow STA) and base_station/ (HaLow AP). Not a standalone project: include it from a
# project's CMakeLists.txt after project() and ../cmake/stm32h5_threadx.cmake, then call
#
#   ecu_firmware(<target>
#       ROLE STA|AP
#       SOURCES <the project's own .c files>
#       [IP_DEFAULT a.b.c.d] [SSID_DEFAULT s] [PASSPHRASE_DEFAULT p] [SECURITY_DEFAULT SAE|OPEN]
#       [SDIO_CLK_HZ_DEFAULT 25000000|50000000] [HEAP_SIZE_DEFAULT bytes] [STA_POWER_SAVE_DEFAULT ON|OFF])
#
# The *_DEFAULT arguments are the per-project defaults of the network cache variables ECU_IP_ADDR, ECU_WIFI_SSID,
# ECU_WIFI_PASSPHRASE, ECU_WIFI_SECURITY, MM_SDIO_CLK_HZ, MMOSAL_HEAP_SIZE and ECU_WIFI_STA_POWER_SAVE (the user
# overrides them with -D). The project provides the hooks of ecu_app.h and its own Core/Inc.

get_filename_component(ECU_PLATFORM_DIR ${CMAKE_CURRENT_LIST_DIR} ABSOLUTE)

function(ecu_firmware TARGET)
    cmake_parse_arguments(ECU "" "ROLE;IP_DEFAULT;SSID_DEFAULT;PASSPHRASE_DEFAULT;SECURITY_DEFAULT;SDIO_CLK_HZ_DEFAULT;HEAP_SIZE_DEFAULT;STA_POWER_SAVE_DEFAULT" "SOURCES" ${ARGN})
    if(NOT ECU_ROLE MATCHES "^(STA|AP)$")
        message(FATAL_ERROR "ecu_firmware: ROLE must be STA or AP, got '${ECU_ROLE}'")
    endif()
    if(NOT ECU_SOURCES)
        message(FATAL_ERROR "ecu_firmware: SOURCES is required")
    endif()
    if(NOT ECU_IP_DEFAULT)
        message(FATAL_ERROR "ecu_firmware: IP_DEFAULT is required")
    endif()
    if(NOT ECU_SSID_DEFAULT)
        set(ECU_SSID_DEFAULT "ecu-halow")
    endif()
    if(NOT ECU_PASSPHRASE_DEFAULT)
        set(ECU_PASSPHRASE_DEFAULT "ecu-halow-pass")
    endif()
    if(NOT ECU_SECURITY_DEFAULT)
        set(ECU_SECURITY_DEFAULT "SAE")
    endif()
    if(NOT ECU_SDIO_CLK_HZ_DEFAULT)
        set(ECU_SDIO_CLK_HZ_DEFAULT "25000000")
    endif()
    if(NOT ECU_HEAP_SIZE_DEFAULT)
        set(ECU_HEAP_SIZE_DEFAULT "262144")
    endif()
    if(NOT ECU_STA_POWER_SAVE_DEFAULT)
        set(ECU_STA_POWER_SAVE_DEFAULT OFF)
    endif()
    set(ECU_TARGET ${TARGET})

    # ---- network / radio configuration ----
    option(ECU_WIFI_STA_POWER_SAVE "STA keeps 802.11 power save enabled (default OFF: disabled for low latency when bridging)" ${ECU_STA_POWER_SAVE_DEFAULT})
    set(ECU_WIFI_SSID "${ECU_SSID_DEFAULT}" CACHE STRING "SSID to join (STA) or advertise (AP)")
    set(ECU_WIFI_PASSPHRASE "${ECU_PASSPHRASE_DEFAULT}" CACHE STRING "SAE passphrase (ignored for OPEN)")
    set(ECU_WIFI_SECURITY "${ECU_SECURITY_DEFAULT}" CACHE STRING "Security: SAE (WPA3) or OPEN")
    set_property(CACHE ECU_WIFI_SECURITY PROPERTY STRINGS SAE OPEN)
    if(NOT ECU_WIFI_SECURITY MATCHES "^(SAE|OPEN)$")
        message(FATAL_ERROR "ECU_WIFI_SECURITY must be SAE or OPEN, got '${ECU_WIFI_SECURITY}'")
    endif()
    string(LENGTH "${ECU_WIFI_SSID}" ECU_WIFI_SSID_LEN)
    if(ECU_WIFI_SSID_LEN LESS 1 OR ECU_WIFI_SSID_LEN GREATER 32)
        message(FATAL_ERROR "ECU_WIFI_SSID must be 1-32 characters, got ${ECU_WIFI_SSID_LEN}")
    endif()
    string(LENGTH "${ECU_WIFI_PASSPHRASE}" ECU_WIFI_PASS_LEN)
    if(ECU_WIFI_SECURITY STREQUAL "SAE" AND (ECU_WIFI_PASS_LEN LESS 8 OR ECU_WIFI_PASS_LEN GREATER 100))
        message(FATAL_ERROR "ECU_WIFI_PASSPHRASE must be 8-100 characters for SAE, got ${ECU_WIFI_PASS_LEN}")
    endif()
    if(ECU_WIFI_SSID MATCHES "[\"\\;]" OR ECU_WIFI_PASSPHRASE MATCHES "[\"\\;]")
        message(FATAL_ERROR "ECU_WIFI_SSID / ECU_WIFI_PASSPHRASE must not contain \", \\ or ;")
    endif()

    set(MM_SDIO_CLK_HZ "${ECU_SDIO_CLK_HZ_DEFAULT}" CACHE STRING "SDIO run clock after firmware boot: 25000000 or 50000000 (50 MHz needs VERY_HIGH pins, CCCR 0x13)")
    set_property(CACHE MM_SDIO_CLK_HZ PROPERTY STRINGS 25000000 50000000)
    if(NOT MM_SDIO_CLK_HZ MATCHES "^(25000000|50000000)$")
        message(FATAL_ERROR "MM_SDIO_CLK_HZ must be 25000000 or 50000000, got '${MM_SDIO_CLK_HZ}'")
    endif()

    set(MMOSAL_HEAP_SIZE "${ECU_HEAP_SIZE_DEFAULT}" CACHE STRING "Bytes in the mmosal (morselib) heap, a ThreadX byte pool in .bss")
    if(NOT MMOSAL_HEAP_SIZE MATCHES "^[0-9]+$" OR MMOSAL_HEAP_SIZE LESS 65536 OR MMOSAL_HEAP_SIZE GREATER 400000)
        message(FATAL_ERROR "MMOSAL_HEAP_SIZE must be a number of bytes between 65536 and 400000, got '${MMOSAL_HEAP_SIZE}'")
    endif()

    set(ECU_IP_ADDR "${ECU_IP_DEFAULT}" CACHE STRING "ECU static IPv4 address (ARP / ping / UDP service)")
    if(NOT ECU_IP_ADDR MATCHES "^(0|[1-9][0-9]*)\\.(0|[1-9][0-9]*)\\.(0|[1-9][0-9]*)\\.(0|[1-9][0-9]*)$")
        message(FATAL_ERROR "ECU_IP_ADDR must be a dotted IPv4 address without leading zeros, got '${ECU_IP_ADDR}'")
    endif()
    string(REPLACE "." ";" ECU_IP_OCTETS "${ECU_IP_ADDR}")
    foreach(octet IN LISTS ECU_IP_OCTETS)
        if(octet GREATER 255)
            message(FATAL_ERROR "ECU_IP_ADDR octet ${octet} is out of range 0-255")
        endif()
    endforeach()
    string(REPLACE "." "," ECU_IP_ADDR_BYTES "${ECU_IP_ADDR}")
    message(STATUS "ECU ${TARGET}: role ${ECU_ROLE}, IP address ${ECU_IP_ADDR}")

    # ---- sources ----
    set(P ${ECU_PLATFORM_DIR}/Core)
    set(ECU_PLATFORM_SOURCES
        ${P}/Startup/startup_stm32h563xx.s
        ${P}/Startup/tx_initialize_low_level.S
        ${P}/Src/system_stm32h5xx.c
        ${P}/Src/main.c
        ${P}/Src/app_threadx.c
        ${P}/Src/stm32h5xx_it.c
        ${P}/Src/syscalls.c
        ${P}/Src/lan8742.c
        ${P}/Src/eth_if.c
        ${P}/Src/netif.c
        ${P}/Src/bridge.c
        ${P}/Src/svc_common.c
        ${P}/Src/ota.c
        ${P}/Src/ota_hw.c
        ${P}/Src/sd_spi.c
        ${P}/Src/fx_sd_driver.c
        ${P}/Src/mmport/mmosal_threadx.c
        ${P}/Src/mmport/mm_log.c
        ${P}/Src/mmport/mmhal_wlan_h5.c
        ${P}/Src/mmport/mmhal_h5.c
        ${P}/Src/mmport/mmhal_wlan_binaries.c
        ${P}/Src/mmport/mm_fw_store.c
        ${P}/Src/mmport/mm_fw_binaries.S
        ${P}/Src/mmport/wifi.c
    )

    if(ECU_ROLE STREQUAL "STA")
        list(APPEND ECU_PLATFORM_SOURCES ${P}/Src/ota_relay.c)      # ECU -> CAN node OTA relay (vehicle only)
    endif()

    stm32h5_threadx_firmware(${TARGET}
        FILEX
        DEVICE  STM32H563xx
        LINKER  ${ECU_PLATFORM_DIR}/STM32H563xx_FLASH.ld
        INCLUDE_DIRS ${P}/Inc
        SOURCES ${ECU_PLATFORM_SOURCES} ${ECU_SOURCES}
    )
    target_include_directories(${TARGET} PRIVATE
        ${P}/Inc
        ${CMAKE_CURRENT_SOURCE_DIR}/Core/Inc
        ${STM32H5_REPO_ROOT}/common/Inc
    )
    target_compile_definitions(${TARGET} PRIVATE
        ECU_ROLE_${ECU_ROLE}
        ECU_IP_ADDR_BYTES=${ECU_IP_ADDR_BYTES}
        ECU_WIFI_STA_POWER_SAVE=$<BOOL:${ECU_WIFI_STA_POWER_SAVE}>
    )

    include(${ECU_PLATFORM_DIR}/mmiot_sdk.cmake)
    include(${ECU_PLATFORM_DIR}/ota.cmake)
    ecu_ota_setup(${TARGET} ${ECU_ROLE})

    # ---- MM6108 firmware store (Core/Inc/mm_fw_store.h): halves built from MM_SDK_FW, flashed by `flash_mmfw` ----
    # One-time per board (and when the SDK firmware changes). Addresses = MM_FW_STORE_ADDR_A/B in mm_fw_store.h.
    set(MMFW_DIR ${CMAKE_CURRENT_BINARY_DIR}/mmfw)
    add_custom_command(
        OUTPUT ${MMFW_DIR}/mmfw_half0.bin ${MMFW_DIR}/mmfw_half1.bin
        COMMAND ${CMAKE_COMMAND} -E make_directory ${MMFW_DIR}
        COMMAND ${Python3_EXECUTABLE} ${STM32H5_REPO_ROOT}/tools/mk_mmfw_store.py ${MM_SDK_FW} ${MMFW_DIR}
        DEPENDS ${MM_SDK_FW} ${STM32H5_REPO_ROOT}/tools/mk_mmfw_store.py
        COMMENT "Building MM6108 firmware store halves"
    )
    add_custom_target(mmfw_store DEPENDS ${MMFW_DIR}/mmfw_half0.bin ${MMFW_DIR}/mmfw_half1.bin)
    if(Python3_FOUND)
        set(MMFW_FLASH ${Python3_EXECUTABLE} ${STM32H5_REPO_ROOT}/tools/bmp_flash.py
            $<$<BOOL:${BMP_PORT}>:--port=${BMP_PORT}> $<$<BOOL:${BMP_TPWR}>:--tpwr>)
        add_custom_target(flash_mmfw
            COMMAND ${MMFW_FLASH} --no-reset --addr 0x080CC000 ${MMFW_DIR}/mmfw_half0.bin
            COMMAND ${MMFW_FLASH} --addr 0x081CC000 ${MMFW_DIR}/mmfw_half1.bin
            DEPENDS mmfw_store
            USES_TERMINAL
        )
    endif()
endfunction()
