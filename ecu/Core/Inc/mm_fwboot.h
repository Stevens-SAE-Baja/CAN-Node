/*
 * MM6108 firmware + BCF boot test (run from radio_thread_entry after probe() and mm_selftest_run()).
 * Digital reset, load the embedded firmware ELF segments and the board config (BCF) over SDIO function 2, verify,
 * trigger the boot, wait for the host table, then a light link check at run_point (default 50 MHz), optionally a heavy 50 MHz write test.
 * Firmware blobs are not in the repo (tools/fetch_morse_firmware.sh); without them the build has no MM_FW_EMBEDDED
 * and the run reports "not embedded". Results go to g_mm_fwboot for SWD.
 */
#ifndef MM_FWBOOT_H
#define MM_FWBOOT_H

#include "main.h"

#define MM_FWBOOT_MAGIC     0xF0B00001UL
#define MM_FWBOOT_NOT_READ  0xFFFFFFFFUL
#define MM_FWBOOT_MAX_SEGS  12U

/* step = last step reached; fail_step = step that failed (0 = none). */
enum mm_fwboot_step {
    MM_FWBOOT_STEP_NONE = 0,
    MM_FWBOOT_STEP_RESET,           /* 1 digital reset + chip ID */
    MM_FWBOOT_STEP_MANIFEST,        /* 2 invalidate host manifest pointer */
    MM_FWBOOT_STEP_LOAD,            /* 3 firmware ELF segments */
    MM_FWBOOT_STEP_VERIFY,          /* 4 read back and compare */
    MM_FWBOOT_STEP_FWINFO,          /* 5 .fw_info TLVs */
    MM_FWBOOT_STEP_BCF,             /* 6 board config */
    MM_FWBOOT_STEP_ENTRY,           /* 7 entry point */
    MM_FWBOOT_STEP_TRIGGER,         /* 8 AON / CLK_CTRL / MSI */
    MM_FWBOOT_STEP_POLL,            /* 9 wait for host table pointer */
    MM_FWBOOT_STEP_HOST_TABLE,      /* 10 read host table */
    MM_FWBOOT_STEP_HS_TEST,         /* 11 50 MHz write test */
    MM_FWBOOT_STEP_DONE,            /* 12 */
    MM_FWBOOT_FAIL_NOT_EMBEDDED = 100,  /* fail_step: firmware / BCF not compiled in */
};

/* All fields uint32_t; MM_FWBOOT_NOT_READ (0xFFFFFFFF) = not read. */
struct mm_fwboot {
    uint32_t magic;
    uint32_t done;                  /* 1 when mm_fwboot_run() has finished */
    uint32_t embedded;              /* 1 if firmware + BCF are compiled in */
    uint32_t step;
    uint32_t fail_step;
    uint32_t fail_err;              /* radio_sdio_error() at the failure */
    uint32_t fail_addr;             /* chip address (or file offset / TLV detail) of the failure */
    uint32_t booted;                /* 1 if the host table magic matched */
    uint32_t post_reset_chip_id;
    /* Load */
    uint32_t seg_count;
    uint32_t seg_bytes;             /* padded bytes written */
    uint32_t load_us;
    uint32_t seg_addr[MM_FWBOOT_MAX_SEGS];
    uint32_t seg_len[MM_FWBOOT_MAX_SEGS];   /* padded */
    /* Verify */
    uint32_t verify_fail_count;     /* 4 KB chunks that failed to read or differ */
    uint32_t verify_first_bad_addr;
    uint32_t verify_us;
    /* .fw_info and BCF */
    uint32_t bcf_addr;              /* expected 0x8011FA80 */
    uint32_t bcf_max;               /* expected 0x400 */
    uint32_t bcf_len;
    uint32_t bcf_build_ver[8];      /* .build_ver text, first 32 bytes (GDB: x/s &g_mm_fwboot.bcf_build_ver) */
    uint32_t bcf_board_desc[2];     /* .board_desc text, first 8 bytes */
    uint32_t entry;                 /* ELF e_entry */
    /* Boot */
    uint32_t boot_ms;               /* ms until the manifest pointer became non-zero (5 ms steps) */
    uint32_t host_table_ptr;
    uint32_t host_magic;            /* host table word 0, expect 0xDEADBEEF */
    uint32_t fw_version;
    uint32_t fw_major;
    uint32_t fw_minor;
    uint32_t fw_patch;
    uint32_t fw_flags;
    /* 50 MHz post-boot write test */
    uint32_t hs_clk_hz;
    uint32_t hs_reg_rd_ok;
    uint32_t hs_reg_rd_fail;
    uint32_t hs_reg_wr_ok;
    uint32_t hs_reg_wr_fail;
    uint32_t hs_rd_verify_fail;
    uint32_t hs_bulk_wr_ok;
    uint32_t hs_bulk_wr_fail;
    uint32_t hs_bulk_wr_verify_fail;
    uint32_t hs_after_magic;
    uint32_t hs_after_chip_id;
    uint32_t hs_final_point;        /* SDIO speed point left active (2 = 50 MHz, 1 = 25 MHz) */
    uint32_t cfg_gpio_speed;        /* g_radio_cfg.gpio_speed at the start of the 50 MHz test */
    uint32_t cfg_negedge;           /* g_radio_cfg.negedge */
    uint32_t clkcr;                 /* SDMMC1->CLKCR at the start of the 50 MHz test */
    uint32_t hs_clkcr;              /* SDMMC1->CLKCR after switching to 50 MHz */
    /* Load / run speed points (appended) */
    uint32_t load_point;            /* g_radio_cfg.load_point used for the load + verify */
    uint32_t load_clk_hz;           /* SDMMC_CK during the load */
    uint32_t run_point;             /* g_radio_cfg.run_point after the boot */
    uint32_t run_clk_hz;            /* SDMMC_CK at run_point */
    uint32_t run_check_fail;        /* failures in the light check (100 chip ID reads, 100 bit-reverse write/read pairs, host magic) */
    uint32_t run_final_point;       /* point left active after the check: run_point, or 1 after any failure */
};

extern volatile struct mm_fwboot g_mm_fwboot;

void mm_fwboot_run(void);

#endif /* MM_FWBOOT_H */
