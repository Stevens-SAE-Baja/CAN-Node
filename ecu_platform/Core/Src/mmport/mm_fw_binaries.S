/*
 * Links the Quectel FGH100M-H board config (bcf_mf16858.mbin) into the app.
 * MM_IOT_BCF_PATH is a quoted path define from ecu_platform/mmiot_sdk.cmake. Symbols are read by mmhal_wlan_binaries.c.
 * The MM6108 firmware (mm6108.mbin) is not linked in: it lives in the flash store (mm_fw_store.h).
 */
    .section .rodata.mm_iot_bcf, "a", %progbits
    .balign 4
    .global bcf_binary_start
    .global bcf_binary_end
bcf_binary_start:
    .incbin MM_IOT_BCF_PATH
bcf_binary_end:
