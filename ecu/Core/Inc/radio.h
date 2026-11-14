/*
 * Radio bring-up probe: Quectel FGH100M (Morse Micro MM6108) over SDIO on SDMMC1.
 * Not a Wi-Fi driver: resets the module, enumerates the SDIO card, reads CCCR / CIS and the MM6108
 * chip-ID register in 1-bit and 4-bit mode, then steps the SDIO clock (10/25 MHz by default, 50 MHz if max_point = 2) with a stress loop per point,
 * and publishes the results in g_radio_status for SWD. Finally sets function 2's block size and runs the
 * pre-firmware self-tests (mm_selftest.h).
 */
#ifndef RADIO_H
#define RADIO_H

#include "main.h"

#define RADIO_STATUS_MAGIC  0x7AD10001UL
#define RADIO_NOT_READ      0xFFFFFFFFUL    /* optional field that could not be read */

/* Probe steps: g_radio_status.step is the last one reached; on failure result = -step. */
enum radio_step {
    RADIO_STEP_NONE = 0,
    RADIO_STEP_RESET,
    RADIO_STEP_SDIO_INIT,
    RADIO_STEP_CCCR,
    RADIO_STEP_CIS,
    RADIO_STEP_IO_ENABLE,
    RADIO_STEP_CHIP_ID_1BIT,
    RADIO_STEP_BUS_4BIT,
    RADIO_STEP_CHIP_ID_4BIT,
    RADIO_STEP_SPEED,
    RADIO_STEP_BLKSIZE,     /* CMD53 block size 512 on function 2, then mm_selftest_run() */
    RADIO_STEP_DONE,
};

/* All fields uint32_t; negative results appear as two's complement. */
struct radio_status {
    uint32_t magic;
    uint32_t step;
    uint32_t result;        /* 0 ok, else -(step that failed) */
    uint32_t hal_error;     /* HAL_SDIO_GetError() at failure */
    uint32_t busy_pin;      /* PA8 level after the reset sequence */
    uint32_t cccr_rev;      /* (SDIO rev << 16) | (SD spec rev << 8) | CCCR rev, as reported by the HAL */
    uint32_t card_cap;      /* CCCR card capability byte (0x08) & 0xDF */
    uint32_t io_ready;      /* CCCR IORx (0x03) after enabling functions 1 and 2 */
    uint32_t cis_vendor;    /* CISTPL_MANFID of the common CIS (0x325B = Morse Micro) */
    uint32_t cis_device;    /* 0x0206/0x0306/0x0406 = MM6108 A0/A1/A2 (low byte 06 = MM6108, bits 11:8 = rev) */
    uint32_t f1_vendor;     /* function 1 / 2 own CIS MANFID, RADIO_NOT_READ if absent */
    uint32_t f1_device;
    uint32_t f2_vendor;
    uint32_t f2_device;
    uint32_t chip_id_1bit;  /* MM6108 chip ID via function 1, CMD53, 1-bit bus */
    uint32_t chip_id_4bit;  /* same, 4-bit bus */
    uint32_t bus_width;     /* 1 or 4: widest width that read the chip ID */
    uint32_t sdio_clk_hz;   /* SDMMC_CK, final (fastest passing) clock */
    /* Enumeration diagnostics (appended) */
    uint32_t ocr_resp;      /* first CMD5 (arg 0) R4 response */
    uint32_t ocr_ready;     /* last CMD5 (3.3 V only) R4 response */
    uint32_t id_stage;      /* failed command: 1 CMD0, 2 CMD5 probe, 3 CMD5 ready-wait, 4 CMD3, 5 CMD7; 0 = none */
    uint32_t id_errorstate; /* SDMMC LL errorstate of that command */
    uint32_t rca;           /* relative card address from CMD3 */
    /* Speed step (appended) */
    uint32_t cccr_bus_speed_before; /* CCCR 0x13 before switching: bit0 SHS = high speed supported */
    uint32_t cccr_bus_speed_after;  /* CCCR 0x13 read back after writing BSS=SDR25 (0x02); RADIO_NOT_READ if not attempted */
    uint32_t spd_hz[3];             /* SDMMC_CK of each test point: 10 MHz, 25 MHz, 50 MHz; 0 = point skipped */
    uint32_t spd_ok[3];             /* iterations that passed */
    uint32_t spd_fail[3];           /* iterations that failed */
    uint32_t spd_first_fail_iter[3];/* RADIO_NOT_READ if none */
    uint32_t spd_first_fail_err[3]; /* HAL_SDIO_GetError() at first failure */
    uint32_t spd_ms[3];             /* wall time of the loop in ms (HAL_GetTick delta) */
    uint32_t recovered;             /* 1 if chip ID read OK at 10 MHz after a failing point, 0 if not, RADIO_NOT_READ if no point failed */
    /* Function 2 block size (appended) */
    uint32_t f2_blksize;            /* FBR2 0x210 | 0x211 << 8 read back after the CMD52 writes (expect 0x0200) */
    uint32_t clkcr;                 /* SDMMC1->CLKCR after the speed step (and after every radio_set_speed) */
};

extern volatile struct radio_status g_radio_status;

/*
 * Run configuration, written over SWD (plain .data variable). The radio thread re-runs probe() (and the self-test)
 * whenever `rerun` is set to 1, so experiments need no reflash.
 */
struct radio_cfg {
    uint32_t hwfc;        /* 1 = SDMMC hardware flow control */
    uint32_t max_point;   /* highest speed point allowed: 0 = 10 MHz, 1 = 25 MHz, 2 = 50 MHz HS */
    uint32_t run_selftest;/* 1 = run mm_selftest after the probe */
    uint32_t rerun;       /* debugger writes 1 to re-run; firmware clears it when it starts */
    uint32_t run_count;   /* incremented at the start of every run */
    uint32_t fw_boot;     /* 1 = load firmware + BCF and boot it after the probe / self-test (mm_fwboot.h) */
    uint32_t fw_hs_test;  /* 1 = after a successful boot (and the run-point check), run the heavy 50 MHz write test (rewrites .mac_rodmem); default 0 */
    uint32_t gpio_speed;  /* SDMMC1 pin slew: 0 LOW, 1 MEDIUM, 2 HIGH, 3 VERY_HIGH (default); applied in HAL_SDIO_MspInit (every probe).
                           * VERY_HIGH is required for 50 MHz data writes: at HIGH the first one hangs the card (D0 busy forever). */
    uint32_t negedge;     /* 0 = SDMMC_CLOCK_EDGE_RISING (default, reliable at 50 MHz with VERY_HIGH pins), 1 = FALLING (worse) */
    uint32_t ck_speed;    /* CK pin only: 0..3 as gpio_speed, 0xFFFFFFFF = same as gpio_speed (default) */
    uint32_t load_point;  /* speed point for the firmware load + verify: 0 = 10, 1 = 25 (default), 2 = 50 MHz HS */
    uint32_t run_point;   /* speed point after a successful boot: same encoding, default 2 (50 MHz); light link check, falls back to 1 on failure */
};
extern volatile struct radio_cfg g_radio_cfg;

/* Call from tx_application_define(). */
void radio_create(void);

/*
 * MM6108 register access over SDIO function 1 (MorseMicro/morse_driver sdio.c): a 32-bit chip address is
 * split into a 64 KB window base (written to the window registers) and a 16-bit offset into function 1.
 * mm_reg32_read() also selects the window; both return 0 on success, -1 on SDIO error.
 */
int mm_window_set(uint32_t addr);
int mm_reg32_read(uint32_t addr, uint32_t *val);
int mm_reg32_write(uint32_t addr, uint32_t val);

/*
 * Bulk memory access over SDIO function 2 (4-byte access mode): addr, buf and len must be 4-byte aligned / a multiple
 * of 4 (-1 otherwise), transfers are split at 64 KB windows, whole 512-byte blocks go in block mode, the rest in byte
 * mode. mm_bulk_read() re-reads the first 8 bytes once if words 0 and 1 are equal (chip quirk) and counts it.
 */
int mm_bulk_write(uint32_t addr, const void *buf, uint32_t len);
int mm_bulk_read(uint32_t addr, void *buf, uint32_t len);
uint32_t mm_bulk_dup_word_retries(void);

void radio_window_invalidate(void);     /* drop the cached window registers (after a chip digital reset) */
int radio_set_speed(uint32_t point);    /* 0 = 10 MHz, 1 = 25 MHz, 2 = 50 MHz high speed; 0 ok, -1 error */

uint32_t radio_sdio_error(void);        /* HAL_SDIO_GetError() of the radio handle */
uint32_t radio_sdio_clk_hz(void);       /* current SDMMC_CK as published in g_radio_status */

/*
 * CMD53 failure recovery diagnostics (sdio_recover() in radio.c): SDMMC1->STA and HAL error at the last failure,
 * STA after the recovery, and the number of recoveries so far. Any pointer may be NULL.
 */
void radio_sdio_fail_info(uint32_t *sta, uint32_t *err, uint32_t *recov_sta, uint32_t *count);

#endif /* RADIO_H */
