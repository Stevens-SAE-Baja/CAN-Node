/*
 * Links the Morse Micro MM6108 firmware ELF and the board config (BCF) ELF into flash (.rodata). MM_FW_PATH and
 * MM_BCF_PATH are quoted path defines from CMakeLists.txt (MM_FW_EMBEDDED builds only).
 */
    .section .rodata.mm_fw_blob, "a"
    .balign 4
    .global mm_fw_start
    .global mm_fw_end
mm_fw_start:
    .incbin MM_FW_PATH
mm_fw_end:

    .balign 4
    .global mm_bcf_start
    .global mm_bcf_end
mm_bcf_start:
    .incbin MM_BCF_PATH
mm_bcf_end:
