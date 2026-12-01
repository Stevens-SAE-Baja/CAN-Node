# OTA build pieces (included from ecu_firmware() in ecu_platform.cmake): firmware identity and the embedded public key.
#   ECU_OTA_PUBKEY  public key PEM (ECDSA P-256) the firmware accepts updates for (default keys/ota_signing_pub.pem,
#                   make one with `tools/ota.py keygen`). Missing: warning, the firmware builds but every OTA VERIFY
#                   fails with a "no key" error.
function(ecu_ota_setup TARGET ROLE)
    set(ECU_OTA_PUBKEY "${STM32H5_REPO_ROOT}/keys/ota_signing_pub.pem" CACHE FILEPATH
        "Public key (PEM, ECDSA P-256) that OTA images must be signed for")
    set(GEN ${CMAKE_CURRENT_BINARY_DIR}/ota_gen)
    file(MAKE_DIRECTORY ${GEN})

    if(ROLE STREQUAL "STA")
        set(TARGET_TYPE 1)      # OTA_TARGET_VEHICLE_ECU
    else()
        set(TARGET_TYPE 2)      # OTA_TARGET_BASE_STATION
    endif()
    add_custom_target(${TARGET}_version
        COMMAND ${CMAKE_COMMAND} -DREPO=${STM32H5_REPO_ROOT} -DOUT=${GEN}/ota_version.c -DTARGET_TYPE=${TARGET_TYPE}
                -P ${ECU_PLATFORM_DIR}/ecu_version.cmake
        BYPRODUCTS ${GEN}/ota_version.c
        COMMENT "Firmware version string")
    add_dependencies(${TARGET} ${TARGET}_version)

    if(EXISTS "${ECU_OTA_PUBKEY}")
        set(KEY_ARG "${ECU_OTA_PUBKEY}")
        set(KEY_DEP "${ECU_OTA_PUBKEY}")
        message(STATUS "OTA public key: ${ECU_OTA_PUBKEY}")
    else()
        message(WARNING "OTA public key ${ECU_OTA_PUBKEY} not found: building WITHOUT a key, every OTA VERIFY will fail "
                        "(make one with tools/ota.py keygen, or pass -DECU_OTA_PUBKEY=...)")
        set(KEY_ARG "--none")
        set(KEY_DEP "")
    endif()
    add_custom_command(
        OUTPUT ${GEN}/ota_pubkey.c
        COMMAND ${Python3_EXECUTABLE} ${STM32H5_REPO_ROOT}/tools/ota_pubkey_c.py ${KEY_ARG} ${GEN}/ota_pubkey.c
        DEPENDS ${KEY_DEP} ${STM32H5_REPO_ROOT}/tools/ota_pubkey_c.py
        COMMENT "OTA public key -> C array")
    set_source_files_properties(${GEN}/ota_version.c ${GEN}/ota_pubkey.c PROPERTIES GENERATED TRUE)
    target_sources(${TARGET} PRIVATE ${GEN}/ota_version.c ${GEN}/ota_pubkey.c)
endfunction()
