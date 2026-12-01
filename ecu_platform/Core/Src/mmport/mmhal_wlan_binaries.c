/*
 * Copyright 2021-2025 Morse Micro
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Adapted from the MM-IoT-SDK shim mm_shims/mmhal_wlan_binaries.c for the ECU: no mmconfig. The BCF is linked into the
 * app by mm_fw_binaries.S (symbols bcf_binary_start/end); the MM6108 firmware is read from the permanent flash store
 * (mm_fw_store.h, flashed with the flash_mmfw target).
 */
#include "mm_fw_store.h"
#include "mm_log.h"
#include "mmhal_wlan.h"
#include "mmosal.h"

#ifndef EXCLUDE_MMCONFIG
#error "the ECU port builds without mmconfig (EXCLUDE_MMCONFIG)"
#endif
#ifndef INCLUDE_BCF_FILE_IN_APPLICATION
#error "the BCF is embedded in the application (INCLUDE_BCF_FILE_IN_APPLICATION)"
#endif

/* Start / end of the BCF image (Quectel FGH100M-H, bcf_mf16858.mbin). */
extern const uint8_t bcf_binary_start[];
extern const uint8_t bcf_binary_end[];

static void read_blob(const uint8_t *start, const uint8_t *end, const char *what, uint32_t offset,
                      uint32_t requested_len, struct mmhal_robuf *robuf)
{
    uint32_t len = (uint32_t)(end - start);

    robuf->buf = NULL;
    robuf->len = 0;
    robuf->free_arg = NULL;
    robuf->free_cb = NULL;
    if (offset > len) {
        mm_log_printf("Attempt to read off the end of the %s file\n", what);
        return;
    }
    robuf->buf = start + offset;
    len -= offset;
    robuf->len = (len < requested_len) ? len : requested_len;
}

void mmhal_wlan_read_bcf_file(uint32_t offset, uint32_t requested_len, struct mmhal_robuf *robuf)
{
    read_blob(bcf_binary_start, bcf_binary_end, "bcf", offset, requested_len, robuf);
}

void mmhal_wlan_read_fw_file(uint32_t offset, uint32_t requested_len, struct mmhal_robuf *robuf)
{
    mm_fw_store_read(offset, requested_len, robuf);
}
