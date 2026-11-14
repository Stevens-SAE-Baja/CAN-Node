/*
 * Pre-firmware self-tests for the MM6108 (run from radio.c probe() after the speed step; nothing is loaded into
 * the chip, the only writes are to DMEM at 0x80100000 and to the two test registers 0x10054108 / 0x1005410C):
 * A OTP words, B MTIME running?, C Morse bus test (30 size/pattern cases), D throughput and test registers.
 * Failures are data: results go to g_mm_selftest for SWD.
 */
#ifndef MM_SELFTEST_H
#define MM_SELFTEST_H

#include "main.h"

#define MM_SELFTEST_MAGIC   0x3E5E0001UL
#define MM_NOT_READ         0xFFFFFFFFUL    /* field not read */

/* All fields uint32_t. */
struct mm_selftest {
    uint32_t magic;
    uint32_t done;              /* 1 when mm_selftest_run() has finished */
    uint32_t sdio_clk_hz;       /* SDMMC_CK during the tests */
    /* A: OTP */
    uint32_t otp[8];            /* words at 0x10054118 + 4n, MM_NOT_READ if a read failed */
    uint32_t otp_err;           /* failed OTP reads */
    uint32_t otp_board_type;    /* word 4 bits 15:0 */
    uint32_t otp_country_ascii; /* c0 | (c1 << 8) from word 4 bits 25:16, 0 if invalid */
    uint32_t otp_8mhz;          /* (word 1 >> 18) & 1 */
    /* B: MTIME */
    uint32_t mtime_lo0;
    uint32_t mtime_hi0;
    uint32_t mtime_lo1;         /* after 10 ms */
    uint32_t mtime_delta;       /* lo1 - lo0: ~10000 if a running 1 MHz counter, 0 = not running */
    /* C: bus test */
    uint32_t bus_result;        /* 0 all 30 cases pass, else 1 */
    uint32_t bus_pass_count;
    uint32_t bus_fail_count;
    uint32_t bus_fail_size;     /* first failure: size in bytes */
    uint32_t bus_fail_pattern;  /* 0 fill 0xAA, 1 fill 0x00, 2 increment */
    uint32_t bus_fail_phase;    /* 1 write, 2 read, 3 compare, 4 chip ID */
    uint32_t bus_fail_offset;   /* first mismatching byte offset (compare) */
    uint32_t bus_fail_expected; /* 32-bit word at that offset, aligned down */
    uint32_t bus_fail_got;
    uint32_t bus_fail_hal_error;/* HAL_SDIO_GetError() at the failure */
    uint32_t bus_dup_word_retries;  /* mm_bulk_read double-word retries */
    /* D: throughput and test registers */
    uint32_t winv_rd_after_deadbeef;    /* 0x1005410C after writing 0xDEADBEEF to 0x10054108 */
    uint32_t winv_rd_after_12345678;
    uint32_t tput_wr64k_us;
    uint32_t tput_rd64k_us;
    uint32_t tput_wr_kbps;
    uint32_t tput_rd_kbps;
    uint32_t tput_batch_us;     /* 16 x { reg read, 1536-byte bulk write, reg write } */
    uint32_t tput_batch_kbps;   /* 16 * 1460 payload bytes */
    uint32_t tput_err;          /* failed operations in D */
    uint32_t reg32_read_us;     /* average of 100, cached window */
    uint32_t reg32_write_us;
    /* Diagnostics (appended) */
    uint32_t pre_chip_id;       /* chip ID read right after the block-size setup, before OTP; MM_NOT_READ = failed */
    uint32_t first_fail_test;   /* 1 OTP, 2 MTIME, 3 bus, 4 tput; MM_NOT_READ = none */
    uint32_t first_fail_sta;    /* SDMMC1->STA at that failure (before recovery) */
    uint32_t first_fail_err;    /* HAL_SDIO_GetError() at that failure */
    uint32_t first_fail_recover_sta;    /* STA after sdio_recover() */
    uint32_t recover_count;     /* sdio_recover() calls over the whole run */
    uint32_t bulk_wr_ok;        /* bus test: mm_bulk_write return counts */
    uint32_t bulk_wr_fail;
    uint32_t bulk_rd_ok;
    uint32_t bulk_rd_fail;
    /* Run configuration (appended) */
    uint32_t cfg_hwfc;          /* g_radio_cfg.hwfc of this run */
    uint32_t cfg_max_point;     /* g_radio_cfg.max_point of this run */
    uint32_t run_count;         /* g_radio_cfg.run_count of this run */
    /* Write isolation, runs first in the bus test (appended). ok: 1 ok / 0 fail; after_chip_id: chip ID read after the step */
    uint32_t w1_reg_write_ok;       /* mm_reg32_write(0x10054108, 0xDEADBEEF) */
    uint32_t w1_after_chip_id;      /* 0xFFFFFFFF = read failed */
    uint32_t w2_bulk_byte_ok;       /* mm_bulk_write 64 bytes (byte mode) to 0x80100000 */
    uint32_t w2_after_chip_id;
    uint32_t w3_bulk_block_ok;      /* mm_bulk_write 512 bytes (one block) to 0x80100000 */
    uint32_t w3_after_chip_id;
    uint32_t w4_bulk_read_ok;       /* mm_bulk_read 512 bytes */
    uint32_t w4_match;              /* 1 if equal to what w3 wrote */
    uint32_t cfg_gpio_speed;        /* g_radio_cfg.gpio_speed at the start of the run */
    uint32_t cfg_negedge;           /* g_radio_cfg.negedge */
    uint32_t clkcr;                 /* SDMMC1->CLKCR at the start of the run */
};

extern volatile struct mm_selftest g_mm_selftest;

void mm_selftest_run(void);

#endif /* MM_SELFTEST_H */
