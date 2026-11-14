# Electronic Control Unit v1 - STM32H563RIT6 (2 MB flash / 640 KB RAM), 25 MHz HSE.
# Hardware: electrical/central_telemetry_computer (folder name predates the ECU rename)
cmake_minimum_required(VERSION 3.22)

if(NOT CMAKE_TOOLCHAIN_FILE)
    set(CMAKE_TOOLCHAIN_FILE ${CMAKE_CURRENT_SOURCE_DIR}/../cmake/arm-none-eabi.cmake)
endif()

project(ecu C ASM)

include(${CMAKE_CURRENT_SOURCE_DIR}/../cmake/stm32h5_threadx.cmake)

stm32h5_threadx_firmware(ecu
    FILEX
    DEVICE  STM32H563xx
    LINKER  ${CMAKE_CURRENT_SOURCE_DIR}/STM32H563xx_FLASH.ld
    SOURCES
        Core/Startup/startup_stm32h563xx.s
        Core/Startup/tx_initialize_low_level.S
        Core/Src/system_stm32h5xx.c
        Core/Src/main.c
        Core/Src/app_threadx.c
        Core/Src/stm32h5xx_it.c
        Core/Src/syscalls.c
        Core/Src/lan8742.c
        Core/Src/eth_if.c
        Core/Src/net_selftest.c
        Core/Src/radio.c
        Core/Src/mm_selftest.c
        Core/Src/mm_fwboot.c
        Core/Src/sd_spi.c
        Core/Src/fx_sd_driver.c
        Core/Src/sd_test.c
)

# Static IPv4 address for the ARP/ICMP ping self-test (net_selftest.c).
set(ECU_IP_ADDR "192.168.1.50" CACHE STRING "ECU static IPv4 address for the ping self-test")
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
target_compile_definitions(ecu PRIVATE ECU_IP_ADDR_BYTES=${ECU_IP_ADDR_BYTES})

# MM6108 firmware + BCF (Morse Micro binary license: not in the repo, fetch with tools/fetch_morse_firmware.sh).
# When both files exist they are linked into flash by Core/Src/mm_fw_blob.S and MM_FW_EMBEDDED=1 is defined.
set(MORSE_FW_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../third_party/morse-firmware" CACHE PATH "morse-firmware checkout")
set(MORSE_BCF "bcf/quectel/bcf_fgh100mhaamd.bin" CACHE STRING "BCF path relative to MORSE_FW_DIR (FGH100MHAAMD = FGH100M-H US)")
set(MORSE_FW "firmware/mm6108.bin" CACHE STRING "Firmware ELF path relative to MORSE_FW_DIR")
get_filename_component(MM_FW_FILE "${MORSE_FW_DIR}/${MORSE_FW}" ABSOLUTE)
get_filename_component(MM_BCF_FILE "${MORSE_FW_DIR}/${MORSE_BCF}" ABSOLUTE)
if(EXISTS "${MM_FW_FILE}" AND EXISTS "${MM_BCF_FILE}")
    message(STATUS "MM6108 firmware embedded: ${MM_FW_FILE} + ${MM_BCF_FILE}")
    set(MM_BLOB_SRC ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/mm_fw_blob.S)
    target_sources(ecu PRIVATE ${MM_BLOB_SRC})
    set_source_files_properties(${MM_BLOB_SRC} PROPERTIES
        COMPILE_DEFINITIONS "MM_FW_PATH=\"${MM_FW_FILE}\";MM_BCF_PATH=\"${MM_BCF_FILE}\""
        OBJECT_DEPENDS "${MM_FW_FILE};${MM_BCF_FILE}")
    target_compile_definitions(ecu PRIVATE MM_FW_EMBEDDED=1)
else()
    message(STATUS "MM6108 firmware NOT embedded (missing ${MM_FW_FILE} or ${MM_BCF_FILE}); run tools/fetch_morse_firmware.sh")
endif()
