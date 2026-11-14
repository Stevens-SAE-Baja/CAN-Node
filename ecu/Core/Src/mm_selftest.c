/*
 * MM6108 pre-firmware self-tests (see mm_selftest.h). Access protocol and test shapes follow Morse Micro's
 * morse_driver (bus test, bus profiler). Chip RAM at 0x80100000 is unused before firmware loads.
 */
#include "mm_selftest.h"
#include "radio.h"
#include "tx_api.h"
#include <string.h>

#define MS_TO_TICKS(ms)  ((ULONG)(((ms) * TX_TIMER_TICKS_PER_SECOND) / 1000UL))

#define MM6108_REG_CHIP_ID      0x10054D20UL
#define MM_OTP_BASE             0x10054118UL
#define MM_REG_MTIME_LO         0x0200BFF8UL
#define MM_REG_MTIME_HI         0x0200BFFCUL
#define MM_REG_WINV_WR          0x10054108UL    /* test register pair */
#define MM_REG_WINV_RD          0x1005410CUL
#define MM_DMEM_BASE            0x80100000UL

#define BUF_SIZE                65536U
#define N_SIZES                 10U
#define N_PATTERNS              3U
#define BATCH_ITERS             16U
#define BATCH_LEN               1536U
#define BATCH_PAYLOAD           1460U
#define REG_AVG_ITERS           100U

/* Initial values of g_mm_selftest: one definition for the static initialiser and the per-run reset. */
#define MM_SELFTEST_INIT { \
    .magic = MM_SELFTEST_MAGIC, \
    .done = 0, .sdio_clk_hz = MM_NOT_READ, \
    .otp = { MM_NOT_READ, MM_NOT_READ, MM_NOT_READ, MM_NOT_READ, MM_NOT_READ, MM_NOT_READ, MM_NOT_READ, MM_NOT_READ }, \
    .otp_board_type = MM_NOT_READ, .otp_country_ascii = MM_NOT_READ, .otp_8mhz = MM_NOT_READ, \
    .mtime_lo0 = MM_NOT_READ, .mtime_hi0 = MM_NOT_READ, .mtime_lo1 = MM_NOT_READ, .mtime_delta = MM_NOT_READ, \
    .bus_result = MM_NOT_READ, \
    .bus_fail_size = MM_NOT_READ, .bus_fail_pattern = MM_NOT_READ, .bus_fail_phase = MM_NOT_READ, \
    .bus_fail_offset = MM_NOT_READ, .bus_fail_expected = MM_NOT_READ, .bus_fail_got = MM_NOT_READ, \
    .bus_fail_hal_error = MM_NOT_READ, .bus_dup_word_retries = MM_NOT_READ, \
    .winv_rd_after_deadbeef = MM_NOT_READ, .winv_rd_after_12345678 = MM_NOT_READ, \
    .tput_wr64k_us = MM_NOT_READ, .tput_rd64k_us = MM_NOT_READ, \
    .tput_wr_kbps = MM_NOT_READ, .tput_rd_kbps = MM_NOT_READ, \
    .tput_batch_us = MM_NOT_READ, .tput_batch_kbps = MM_NOT_READ, .tput_err = MM_NOT_READ, \
    .reg32_read_us = MM_NOT_READ, .reg32_write_us = MM_NOT_READ, \
    .pre_chip_id = MM_NOT_READ, .first_fail_test = MM_NOT_READ, .first_fail_sta = MM_NOT_READ, \
    .first_fail_err = MM_NOT_READ, .first_fail_recover_sta = MM_NOT_READ, \
    .cfg_hwfc = MM_NOT_READ, .cfg_max_point = MM_NOT_READ, .run_count = MM_NOT_READ, \
    .w1_reg_write_ok = MM_NOT_READ, .w1_after_chip_id = MM_NOT_READ, .w2_bulk_byte_ok = MM_NOT_READ, \
    .w2_after_chip_id = MM_NOT_READ, .w3_bulk_block_ok = MM_NOT_READ, .w3_after_chip_id = MM_NOT_READ, \
    .w4_bulk_read_ok = MM_NOT_READ, .w4_match = MM_NOT_READ, \
    .cfg_gpio_speed = MM_NOT_READ, .cfg_negedge = MM_NOT_READ, .clkcr = MM_NOT_READ, \
}

static const struct mm_selftest mm_selftest_init = MM_SELFTEST_INIT;

volatile struct mm_selftest g_mm_selftest = MM_SELFTEST_INIT;

#define S g_mm_selftest

static uint32_t wr_buf[BUF_SIZE / 4U];
static uint32_t rd_buf[BUF_SIZE / 4U];

/* Record SDIO diagnostics of the first failure in the run (1 OTP, 2 MTIME, 3 bus, 4 tput). */
static void note_fail(uint32_t test)
{
    if (S.first_fail_test == MM_NOT_READ) {
        uint32_t sta, err, rsta;

        radio_sdio_fail_info(&sta, &err, &rsta, NULL);
        S.first_fail_test = test;
        S.first_fail_sta = sta;
        S.first_fail_err = err;
        S.first_fail_recover_sta = rsta;
    }
}

/* ---- A: OTP ---- */

static void test_otp(void)
{
    uint32_t w4;

    for (uint32_t n = 0; n < 8U; n++) {
        uint32_t v;
        if (mm_reg32_read(MM_OTP_BASE + 4U * n, &v) == 0) {
            S.otp[n] = v;
        } else {
            note_fail(1);
            S.otp_err++;
        }
    }
    w4 = S.otp[4];
    if (w4 != MM_NOT_READ) {
        uint32_t v = (w4 >> 16) & 0x3FFU;

        S.otp_board_type = w4 & 0xFFFFU;
        S.otp_country_ascii = 0;
        if (v >= 0x21U && v <= 0x3FFU) {
            S.otp_country_ascii = ((v & 0x1FU) + 'A' - 1U) | ((((v >> 5) + 'A' - 1U)) << 8);
        }
    }
    if (S.otp[1] != MM_NOT_READ) {
        S.otp_8mhz = (S.otp[1] >> 18) & 1U;
    }
}

/* ---- B: MTIME ---- */

static void test_mtime(void)
{
    uint32_t lo0, hi0, lo1;

    if (mm_reg32_read(MM_REG_MTIME_LO, &lo0) != 0 || mm_reg32_read(MM_REG_MTIME_HI, &hi0) != 0) {
        note_fail(2);
        return;
    }
    S.mtime_lo0 = lo0;
    S.mtime_hi0 = hi0;
    tx_thread_sleep(MS_TO_TICKS(10));
    if (mm_reg32_read(MM_REG_MTIME_LO, &lo1) != 0) {
        note_fail(2);
        return;
    }
    S.mtime_lo1 = lo1;
    S.mtime_delta = lo1 - lo0;
}

/* ---- C: bus test ---- */

static void fill_pattern(uint32_t pat, uint32_t size, uint32_t size_idx)
{
    uint8_t *b = (uint8_t *)wr_buf;

    if (pat == 0U) {
        memset(b, 0xAA, size);
    } else if (pat == 1U) {
        memset(b, 0x00, size);
    } else {
        for (uint32_t i = 0; i < size; i++) {
            b[i] = (uint8_t)(i * 0x11U + size_idx);
        }
    }
}

static void bus_fail(uint32_t size, uint32_t pat, uint32_t phase, uint32_t off, uint32_t exp, uint32_t got)
{
    if (phase != 3U) {
        note_fail(3);
    }
    if (S.bus_fail_count++ == 0U) {
        S.bus_fail_size = size;
        S.bus_fail_pattern = pat;
        S.bus_fail_phase = phase;
        S.bus_fail_offset = off;
        S.bus_fail_expected = exp;
        S.bus_fail_got = got;
        S.bus_fail_hal_error = radio_sdio_error();
    }
}

static int chip_id_ok(void)
{
    uint32_t id;

    return mm_reg32_read(MM6108_REG_CHIP_ID, &id) == 0 && id == g_radio_status.chip_id_4bit;
}

/* Write isolation: which write breaks the link? Each step runs regardless of earlier failures. */
static void test_write_isolation(void)
{
    uint32_t id;

    S.w1_reg_write_ok = (mm_reg32_write(MM_REG_WINV_WR, 0xDEADBEEFU) == 0) ? 1U : 0U;
    S.w1_after_chip_id = (mm_reg32_read(MM6108_REG_CHIP_ID, &id) == 0) ? id : MM_NOT_READ;

    fill_pattern(2, 512U, 0);
    S.w2_bulk_byte_ok = (mm_bulk_write(MM_DMEM_BASE, wr_buf, 64U) == 0) ? 1U : 0U;
    S.w2_after_chip_id = (mm_reg32_read(MM6108_REG_CHIP_ID, &id) == 0) ? id : MM_NOT_READ;

    S.w3_bulk_block_ok = (mm_bulk_write(MM_DMEM_BASE, wr_buf, 512U) == 0) ? 1U : 0U;
    S.w3_after_chip_id = (mm_reg32_read(MM6108_REG_CHIP_ID, &id) == 0) ? id : MM_NOT_READ;

    memset(rd_buf, 0, 512U);
    S.w4_bulk_read_ok = (mm_bulk_read(MM_DMEM_BASE, rd_buf, 512U) == 0) ? 1U : 0U;
    S.w4_match = (S.w4_bulk_read_ok != 0U && memcmp(wr_buf, rd_buf, 512U) == 0) ? 1U : 0U;
}

static void test_bus(void)
{
    static const uint32_t sizes[N_SIZES] = { 512, 560, 2048, 2176, 4096, 4480, 6652, 16384, 32768, 65536 };

    S.bus_pass_count = 0;
    S.bulk_wr_ok = S.bulk_wr_fail = S.bulk_rd_ok = S.bulk_rd_fail = 0;
    S.bus_fail_count = 0;
    test_write_isolation();
    if (!chip_id_ok()) {
        bus_fail(0, 0, 4, 0, g_radio_status.chip_id_4bit, 0);
    }
    for (uint32_t si = 0; si < N_SIZES; si++) {
        uint32_t size = sizes[si];

        for (uint32_t pat = 0; pat < N_PATTERNS; pat++) {
            uint32_t off;

            fill_pattern(pat, size, si);
            for (uint32_t i = 0; i < size / 4U; i++) {
                rd_buf[i] = ~wr_buf[i];
            }
            if (mm_bulk_write(MM_DMEM_BASE, wr_buf, size) != 0) {
                S.bulk_wr_fail++;
                bus_fail(size, pat, 1, 0, 0, 0);
                continue;
            }
            S.bulk_wr_ok++;
            if (mm_bulk_read(MM_DMEM_BASE, rd_buf, size) != 0) {
                S.bulk_rd_fail++;
                bus_fail(size, pat, 2, 0, 0, 0);
                continue;
            }
            S.bulk_rd_ok++;
            if (memcmp(wr_buf, rd_buf, size) != 0) {
                for (off = 0; off < size / 4U && wr_buf[off] == rd_buf[off]; off++) {
                }
                bus_fail(size, pat, 3, off * 4U, wr_buf[off], rd_buf[off]);
                continue;
            }
            S.bus_pass_count++;
        }
    }
    if (!chip_id_ok()) {
        bus_fail(0, 0, 4, 0, g_radio_status.chip_id_4bit, 0);
    }
    S.bus_dup_word_retries = mm_bulk_dup_word_retries();
    S.bus_result = (S.bus_fail_count == 0U) ? 0U : 1U;
}

/* ---- D: throughput ---- */

static uint32_t cyc_to_us(uint32_t cyc)
{
    return cyc / (SystemCoreClock / 1000000U);
}

static uint32_t kbps(uint64_t bytes, uint32_t us)
{
    return (us == 0U) ? 0U : (uint32_t)(bytes * 8U * 1000U / us);
}

static void test_tput(void)
{
    uint32_t v, t0, us;

    S.tput_err = 0;

    /* Test registers: raw values, semantics unknown (possibly the bitwise inverse). */
    if (mm_reg32_write(MM_REG_WINV_WR, 0xDEADBEEFU) == 0 && mm_reg32_read(MM_REG_WINV_RD, &v) == 0) {
        S.winv_rd_after_deadbeef = v;
    } else {
        { S.tput_err++; note_fail(4); }
    }
    if (mm_reg32_write(MM_REG_WINV_WR, 0x12345678U) == 0 && mm_reg32_read(MM_REG_WINV_RD, &v) == 0) {
        S.winv_rd_after_12345678 = v;
    } else {
        { S.tput_err++; note_fail(4); }
    }

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    fill_pattern(2, BUF_SIZE, 0);
    t0 = DWT->CYCCNT;
    if (mm_bulk_write(MM_DMEM_BASE, wr_buf, BUF_SIZE) != 0) {
        { S.tput_err++; note_fail(4); }
    }
    us = cyc_to_us(DWT->CYCCNT - t0);
    S.tput_wr64k_us = us;
    S.tput_wr_kbps = kbps(BUF_SIZE, us);

    t0 = DWT->CYCCNT;
    if (mm_bulk_read(MM_DMEM_BASE, rd_buf, BUF_SIZE) != 0) {
        { S.tput_err++; note_fail(4); }
    }
    us = cyc_to_us(DWT->CYCCNT - t0);
    S.tput_rd64k_us = us;
    S.tput_rd_kbps = kbps(BUF_SIZE, us);

    t0 = DWT->CYCCNT;
    for (uint32_t i = 0; i < BATCH_ITERS; i++) {
        if (mm_reg32_read(MM_REG_WINV_RD, &v) != 0 ||
            mm_bulk_write(MM_DMEM_BASE, wr_buf, BATCH_LEN) != 0 ||
            mm_reg32_write(MM_REG_WINV_WR, 0xDEADBEEFU) != 0) {
            { S.tput_err++; note_fail(4); }
        }
    }
    us = cyc_to_us(DWT->CYCCNT - t0);
    S.tput_batch_us = us;
    S.tput_batch_kbps = kbps((uint64_t)BATCH_ITERS * BATCH_PAYLOAD, us);

    t0 = DWT->CYCCNT;
    for (uint32_t i = 0; i < REG_AVG_ITERS; i++) {
        if (mm_reg32_read(MM_REG_WINV_RD, &v) != 0) {
            { S.tput_err++; note_fail(4); }
        }
    }
    S.reg32_read_us = cyc_to_us(DWT->CYCCNT - t0) / REG_AVG_ITERS;

    t0 = DWT->CYCCNT;
    for (uint32_t i = 0; i < REG_AVG_ITERS; i++) {
        if (mm_reg32_write(MM_REG_WINV_WR, 0xDEADBEEFU) != 0) {
            { S.tput_err++; note_fail(4); }
        }
    }
    S.reg32_write_us = cyc_to_us(DWT->CYCCNT - t0) / REG_AVG_ITERS;
}

void mm_selftest_run(void)
{
    memcpy((void *)&g_mm_selftest, &mm_selftest_init, sizeof(g_mm_selftest));
    S.cfg_hwfc = g_radio_cfg.hwfc;
    S.cfg_max_point = g_radio_cfg.max_point;
    S.run_count = g_radio_cfg.run_count;
    S.cfg_gpio_speed = g_radio_cfg.gpio_speed;
    S.cfg_negedge = g_radio_cfg.negedge;
    S.clkcr = SDMMC1->CLKCR;
    S.sdio_clk_hz = radio_sdio_clk_hz();
    {
        uint32_t id;

        if (mm_reg32_read(MM6108_REG_CHIP_ID, &id) == 0) {
            S.pre_chip_id = id;
        } else {
            S.pre_chip_id = MM_NOT_READ;
            note_fail(1);
        }
    }
    test_otp();
    test_mtime();
    test_bus();
    test_tput();
    radio_sdio_fail_info(NULL, NULL, NULL, (uint32_t *)&S.recover_count);
    S.done = 1;
}
