# Morse Micro MM-IoT-SDK pieces for the morselib radio stack (included from ecu_firmware() in ecu_platform.cmake, which
# sets ECU_TARGET, ECU_ROLE and the network cache variables).
# morselib, the WPA supplicant / hostapd (with AP support) and mbedTLS are built from source, mirroring the SDK make
# build of examples/ap_mode (targets/mm-ekh08-u575-sdio/Makefile with BUILD_MORSELIB_FROM_SOURCE=y and
# ENABLE_AP_MODE=y, which implies BUILD_SUPPLICANT_FROM_SOURCE and BUILD_SUPPLICANT_WITH_AP). Source lists are in
# mmiot_sources.cmake (generated from framework/mk/{morselib,wpa_supplicant,mbedtls}.mk, see that file); defines are
# the BUILD_DEFINES of those makefiles. Everything from the SDK is built with all warnings off.
# The BCF (bcf_mf16858.mbin, Quectel FGH100M-H) is embedded by mmport/mm_fw_binaries.S; the MM6108 firmware (mm6108.mbin,
# MM_SDK_FW) is not: tools/mk_mmfw_store.py turns it into the flash store halves (flash_mmfw target, ecu_platform.cmake).
set(MM_IOT_SDK_DIR "${STM32H5_REPO_ROOT}/third_party/mm-iot-sdk" CACHE PATH "MM-IoT-SDK checkout (tools/fetch_mm_iot_sdk.sh)")
set(MM_SDK_FW  "${MM_IOT_SDK_DIR}/framework/morsefirmware/mm6108.mbin")
set(MM_SDK_BCF "${MM_IOT_SDK_DIR}/framework/morsefirmware/mm6108/bcfs/bcf_mf16858.mbin")
foreach(f IN ITEMS "${MM_SDK_FW}" "${MM_SDK_BCF}" "${MM_IOT_SDK_DIR}/framework/morselib/src/umac/umac.c")
    if(NOT EXISTS "${f}")
        message(FATAL_ERROR "MM-IoT-SDK not found (missing ${f}). Run tools/fetch_mm_iot_sdk.sh.")
    endif()
endforeach()
set(MM_FRAMEWORK "${MM_IOT_SDK_DIR}/framework")

option(ECU_WPA_DEBUG "Compile the hostap/wpa_supplicant debug messages in (wpa_printf, goes to g_mm_log; verbose)" OFF)
set(ECU_MM_MAX_STAS 4)

include(${ECU_PLATFORM_DIR}/mmiot_sources.cmake)
list(TRANSFORM MM_MORSELIB_SRCS PREPEND "${MM_FRAMEWORK}/")
list(TRANSFORM MM_HOSTAP_SRCS   PREPEND "${MM_FRAMEWORK}/")
list(TRANSFORM MM_MBEDTLS_SRCS  PREPEND "${MM_FRAMEWORK}/")

# Defines every SDK library and our own sources see (the make build applies BUILD_DEFINES to all files).
add_library(mm_iot_defs INTERFACE)
target_compile_definitions(mm_iot_defs INTERFACE
    # platform / morselib
    MMHAL_CHIP_TYPE=mmhal_mm6108
    MMWLAN_TRANSPORT_SDIO_ENABLED=1
    EXCLUDE_MMCONFIG
    INCLUDE_BCF_FILE_IN_APPLICATION
    LOOKAROUND_FAIL_MAX=50
    # AP mode (ENABLE_AP_MODE=y)
    MAX_STAS=${ECU_MM_MAX_STAS}
    AP_MODE_HEAP=20000
    MMPKTMEM_TX_POOL_N_BLOCKS=40
    MMPKTMEM_RX_POOL_N_BLOCKS=40
    MMPKTMEM_TX_MGMT_POOL_N_BLOCKS=4
    # wpa_supplicant.mk
    IEEE8021X_EAPOL=1 CONFIG_SME=1 CONFIG_SAE=1 CONFIG_OWE=1 CONFIG_ECC=1 CONFIG_SHA256=1 CONFIG_SHA512=1
    CONFIG_SHA384=1 CONFIG_FIPS=1 CONFIG_NO_ACCOUNTING=1 CONFIG_NO_BSS_TRANS_MGMT=1 CONFIG_NO_CONFIG_BLOBS=1
    CONFIG_NO_RADIUS=1 CONFIG_NO_RANDOM_POOL=1 CONFIG_NO_RC4=1 CONFIG_NO_ROBUST_AV=1 CONFIG_NO_RRM=1
    CONFIG_NO_VLAN=1 CONFIG_WNM=1 CONFIG_IEEE80211AH=1 CONFIG_DRIVER_NL80211_MORSE=1 CONFIG_NO_CONFIG_WRITE=1
    OS_NO_C_LIB_DEFINES=1 CONFIG_BGSCAN=1 CONFIG_BGSCAN_SIMPLE=1 CONFIG_AUTOSCAN=1 CONFIG_AUTOSCAN_EXPONENTIAL=1
    CONFIG_S1G_TWT=1 MAX_NUM_MLD_LINKS=1 MAX_NUM_MLO_LINKS=1 WPA_SUPPLICANT_CLEANUP_INTERVAL=120 MM_IOT
    CONFIG_OPENSSL_INTERNAL_AES_WRAP=1 MM_IOT_DPP_HEADER=1
    CONFIG_AP=1 NEED_AP_MLME=1
    # mbedtls.mk
    "MBEDTLS_CONFIG_FILE=<mbedtls_config.h>"
    # log level INFO for morselib (mmlog.h) and a short prefix (as the SDK production build)
    MMLOG_LEVEL_DEFAULT=5
    "MMLOG_PREFIX_FMT=\"%c %8lu \""
    "MMLOG_PREFIX_ARGS=lvl,mmosal_get_time_ms()"
)
if(NOT ECU_WPA_DEBUG)
    target_compile_definitions(mm_iot_defs INTERFACE CONFIG_NO_WPA_MSG=1 CONFIG_NO_STDOUT_DEBUG=1)
endif()
target_link_libraries(mm_iot_defs INTERFACE mcu_settings)

# Include paths (MMIOT_INCLUDES of the make build) for the SDK libraries only.
add_library(mm_iot_inc INTERFACE)
target_include_directories(mm_iot_inc SYSTEM INTERFACE
    ${MM_FRAMEWORK}/morselib/include
    ${MM_FRAMEWORK}/morselib/src
    ${MM_FRAMEWORK}/morselib/src/internal
    ${MM_FRAMEWORK}/morselib/src/umac/rc/mmrc_osal
    ${MM_FRAMEWORK}/morselib/mmrc/src/core
    ${MM_FRAMEWORK}/src/mmutils
    ${MM_FRAMEWORK}/src/mmregdb
    ${MM_FRAMEWORK}/src                 # MMIOT_INCLUDES += src (app Makefile)
    ${MM_FRAMEWORK}/src/mbedtls/include
    ${MM_FRAMEWORK}/src/hostap
    ${MM_FRAMEWORK}/src/hostap/src
    ${MM_FRAMEWORK}/src/hostap/src/common
    ${MM_FRAMEWORK}/src/hostap/src/utils
    ${MM_FRAMEWORK}/src/hostap/wpa_supplicant
    ${MM_FRAMEWORK}/src/hostap/src/crypto
    ${ECU_PLATFORM_DIR}/Core/Src/mmport      # mmport.h, mbedtls_config.h
)

function(mm_iot_add_lib name)
    add_library(${name} STATIC ${ARGN})
    target_link_libraries(${name} PUBLIC mm_iot_defs PRIVATE mm_iot_inc)
    target_compile_options(${name} PRIVATE -w -Os)
endfunction()

mm_iot_add_lib(mm_iot_sdk
    ${MM_FRAMEWORK}/src/mmpktmem/mmpktmem_static.c
    ${MM_FRAMEWORK}/src/mmutils/mmutils_wlan.c
    ${MM_FRAMEWORK}/src/mmutils/mmbuf.c
    ${MM_FRAMEWORK}/src/mmutils/mmcrc.c
    ${MM_FRAMEWORK}/src/mmregdb/mmregdb.c
)
mm_iot_add_lib(mm_morselib ${MM_MORSELIB_SRCS})
mm_iot_add_lib(mm_hostap   ${MM_HOSTAP_SRCS})
mm_iot_add_lib(mm_mbedtls  ${MM_MBEDTLS_SRCS})

# What our own sources need: SDK public headers, as system headers.
target_include_directories(${ECU_TARGET} SYSTEM PRIVATE
    ${MM_FRAMEWORK}/morselib/include
    ${MM_FRAMEWORK}/src/mmutils
    ${MM_FRAMEWORK}/src/mmregdb
    ${MM_FRAMEWORK}/src/mbedtls/include         # ota.c: SHA-256 / ECDSA
)
target_include_directories(${ECU_TARGET} PRIVATE ${ECU_PLATFORM_DIR}/Core/Src/mmport)
target_link_libraries(${ECU_TARGET} PRIVATE mm_iot_defs)
target_compile_definitions(${ECU_TARGET} PRIVATE
    MM_SDIO_CLK_HZ=${MM_SDIO_CLK_HZ}
    MMOSAL_HEAP_SIZE=${MMOSAL_HEAP_SIZE}
    ECU_WIFI_ROLE_AP=$<IF:$<STREQUAL:${ECU_ROLE},AP>,1,0>
    ECU_WIFI_SECURITY_SAE=$<IF:$<STREQUAL:${ECU_WIFI_SECURITY},SAE>,1,0>
    ECU_WIFI_SSID="${ECU_WIFI_SSID}"
    ECU_WIFI_PASSPHRASE="${ECU_WIFI_PASSPHRASE}"
)
set_source_files_properties(${ECU_PLATFORM_DIR}/Core/Src/mmport/mm_fw_binaries.S PROPERTIES
    COMPILE_DEFINITIONS "MM_IOT_BCF_PATH=\"${MM_SDK_BCF}\""
    OBJECT_DEPENDS "${MM_SDK_BCF}")

# morselib, hostap, mbedtls and the utils reference each other: link them as one group.
add_dependencies(${ECU_TARGET} mm_iot_sdk mm_morselib mm_hostap mm_mbedtls)
target_link_libraries(${ECU_TARGET} PRIVATE
    -Wl,--start-group
    $<TARGET_FILE:mm_morselib> $<TARGET_FILE:mm_hostap> $<TARGET_FILE:mm_mbedtls> $<TARGET_FILE:mm_iot_sdk>
    -Wl,--end-group
    m
)
message(STATUS "Radio stack morselib (from source): role ${ECU_ROLE}, ${ECU_WIFI_SECURITY}, SDIO ${MM_SDIO_CLK_HZ} Hz, mmosal heap ${MMOSAL_HEAP_SIZE} B, wpa debug ${ECU_WPA_DEBUG}")
