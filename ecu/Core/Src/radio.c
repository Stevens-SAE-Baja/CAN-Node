/*
 * Radio bring-up probe for the Quectel FGH100M (see radio.h). Polling SDIO only, no IRQ or DMA.
 * After the chip-ID reads, a speed step runs 10/25 MHz (and 50 MHz after the CCCR 0x13 high-speed switch if max_point = 2) and keeps
 * the fastest clean point; speed-test failures are recorded as data, not probe failures. Then function 2 gets a
 * 512-byte block size and mm_selftest_run() (mm_selftest.c) runs the pre-firmware self-tests, also as data.
 *
 * Register map and access sequence follow MorseMicro/morse_driver (sdio.c: morse_sdio_set_func_address_base,
 * morse_sdio_regl_read; hw.h / mm6108.h: MORSE_REG_ADDRESS_BASE 0x10000, MM6108_REG_CHIP_ID 0x10054d20).
 */
#include "radio.h"
#include "mm_selftest.h"
#include "mm_fwboot.h"
#include "tx_api.h"
#include <string.h>

#define RADIO_THREAD_STACK_SIZE 2048U
#define RADIO_THREAD_PRIORITY   12U

#define RESET_LOW_MS            20U     /* discharge C17 2.2 uF through R16 1k */
#define RESET_SETTLE_MS         100U    /* RC rise ~2.2 ms, MM6108 ready < 7 ms: wide margin */
#define IO_READY_TIMEOUT_MS     100U
#define SDIO_CMD53_TIMEOUT_MS   100U
#define SDIO_BULK_TIMEOUT_MS    1000U
#define SDIO_BLOCK_SIZE         512U
#define MM_WINDOW_SIZE          0x10000UL
#define WIN_INVALID             0xFFFFFFFFUL
#define SDIO_KERNEL_DIV         5U      /* SDMMC_CK = kernel / (2 * 5) = 10 MHz from 100 MHz */
#define SPEED_TEST_ITERS            1000U
#define SPEED_TEST_MAX_CONSEC_FAIL  10U
#define SPEED_REF_LEN               64U
#define SPEED_POINTS                3U

#define MS_TO_TICKS(ms)  ((ULONG)(((ms) * TX_TIMER_TICKS_PER_SECOND) / 1000UL))

/* CCCR (function 0) */
#define CCCR_IO_ENABLE          0x02U
#define CCCR_IO_READY           0x03U
#define CCCR_CIS_PTR            0x09U   /* 3 bytes */
#define CCCR_BUS_SPEED          0x13U   /* bit0 SHS, bits3:1 BSS */
#define CCCR_BSS_SDR25          0x02U
#define FBR_BASE(n)             (0x100U * (n))
#define FBR_CIS_PTR             0x09U
#define FBR_BLOCK_SIZE          0x10U   /* 2 bytes, little-endian: FBR2 0x210 / 0x211 */

/* CIS */
#define CISTPL_NULL             0x00U
#define CISTPL_MANFID           0x20U
#define CISTPL_END              0xFFU
#define CIS_WALK_MAX            256U

/* MM6108 (function 1 registers) */
#define MORSE_REG_ADDRESS_WINDOW_0  0x10000UL
#define MORSE_REG_ADDRESS_WINDOW_1  0x10001UL
#define MORSE_REG_ADDRESS_CONFIG    0x10002UL
#define MORSE_CONFIG_ACCESS_4BYTE   0x02U
#define MM6108_REG_CHIP_ID          0x10054D20UL

/* Initial values of g_radio_status: one definition, used by the static initialiser and by radio_status_reset(). */
#define RADIO_STATUS_INIT { \
    .magic = RADIO_STATUS_MAGIC, \
    .f1_vendor = RADIO_NOT_READ, .f1_device = RADIO_NOT_READ, \
    .f2_vendor = RADIO_NOT_READ, .f2_device = RADIO_NOT_READ, \
    .cccr_bus_speed_after = RADIO_NOT_READ, .recovered = RADIO_NOT_READ, .f2_blksize = RADIO_NOT_READ, \
    .spd_first_fail_iter = { RADIO_NOT_READ, RADIO_NOT_READ, RADIO_NOT_READ }, \
}

static const struct radio_status radio_status_init = RADIO_STATUS_INIT;

volatile struct radio_status g_radio_status = RADIO_STATUS_INIT;

volatile struct radio_cfg g_radio_cfg = {
    .hwfc = 1, .max_point = 1, .run_selftest = 1, .rerun = 0, .run_count = 0,
    .fw_boot = 1, .fw_hs_test = 0,
    .gpio_speed = 3, .negedge = 0, .ck_speed = 0xFFFFFFFFUL,   /* VERY_HIGH pins + rising edge: reliable 50 MHz writes */
    .load_point = 1, .run_point = 2,
};

/* Re-apply the initial values of g_radio_status (copy of the template; one source of truth for the field defaults). */
static void radio_status_reset(void)
{
    memcpy((void *)&g_radio_status, &radio_status_init, sizeof(g_radio_status));
}

static TX_THREAD radio_thread;
static ULONG radio_thread_stack[RADIO_THREAD_STACK_SIZE / sizeof(ULONG)];

static SDIO_HandleTypeDef hsdio;

static uint32_t win_cache[3] = { WIN_INVALID, WIN_INVALID, WIN_INVALID };  /* last window base per function (1, 2) */
static uint32_t bulk_dup_retries;

static uint32_t last_fail_sta, last_fail_err, last_recover_sta, recover_count;

/*
 * Card identification, replacing the HAL's SDIO_InitCard. Same CMD0/CMD5/CMD3/CMD7 flow, but the voltage
 * window is 3.3 V only: the HAL asks for 1.8 V signalling (S18R), the module accepts it, and the HAL then
 * sends CMD11, which cannot work because our I/O is fixed at 3.3 V.
 */
#define ID_OCR_VDD_32_33        (1UL << 20)
#define ID_READY_TIMEOUT_MS     1000U
#define ID_CMD3_RETRIES         1000U

static HAL_StatusTypeDef radio_identify_card(SDIO_HandleTypeDef *h)
{
    uint32_t err, resp = 0;
    uint16_t rca = 1;

    err = SDMMC_CmdGoIdleState(h->Instance);
    if (err != SDMMC_ERROR_NONE) {
        g_radio_status.id_stage = 1;
        g_radio_status.id_errorstate = err;
        return HAL_ERROR;
    }
    if (SDMMC_GetPowerState(h->Instance) == 0U) {
        g_radio_status.id_stage = 1;
        return HAL_ERROR;
    }

    /* CMD5 with no voltage window: query only. Bits 30:28 = number of I/O functions. */
    err = SDMMC_CmdSendOperationcondition(h->Instance, 0U, &resp);
    g_radio_status.ocr_resp = resp;
    if (err != SDMMC_ERROR_NONE || ((resp >> 28) & 7U) == 0U) {
        g_radio_status.id_stage = 2;
        g_radio_status.id_errorstate = err;
        return HAL_ERROR;
    }

    /* CMD5 with 3.3 V only (never S18R) until the card reports ready (bit 31). */
    for (uint32_t t = 0;; t++) {
        err = SDMMC_CmdSendOperationcondition(h->Instance, ID_OCR_VDD_32_33, &resp);
        g_radio_status.ocr_ready = resp;
        if (err == SDMMC_ERROR_NONE && (resp & 0x80000000UL) != 0U) {
            break;
        }
        if (err != SDMMC_ERROR_NONE || t >= ID_READY_TIMEOUT_MS) {
            g_radio_status.id_stage = 3;
            g_radio_status.id_errorstate = err;
            return HAL_ERROR;
        }
        HAL_Delay(1);
    }

    /* CMD3 is illegal until CMD0/CMD5 have settled: retry like the HAL does. */
    for (uint32_t t = 0;; t++) {
        err = SDMMC_CmdSetRelAdd(h->Instance, &rca);
        if (err != SDMMC_ERROR_ILLEGAL_CMD) {
            break;
        }
        if (t >= ID_CMD3_RETRIES) {
            break;
        }
        HAL_Delay(1);
    }
    g_radio_status.rca = rca;
    if (err != SDMMC_ERROR_NONE) {
        g_radio_status.id_stage = 4;
        g_radio_status.id_errorstate = err;
        return HAL_ERROR;
    }

    err = SDMMC_CmdSelDesel(h->Instance, (uint32_t)rca << 16);
    if (err != SDMMC_ERROR_NONE) {
        g_radio_status.id_stage = 5;
        g_radio_status.id_errorstate = err;
        return HAL_ERROR;
    }
    return HAL_OK;
}

/* ---- SDIO byte access ---- */

static int sdio_read8(uint32_t func, uint32_t addr, uint8_t *v)
{
    HAL_SDIO_DirectCmd_TypeDef c = { .Reg_Addr = addr, .ReadAfterWrite = HAL_SDIO_WRITE_ONLY,
                                     .IOFunctionNbr = (uint8_t)func };
    return (HAL_SDIO_ReadDirect(&hsdio, &c, v) == HAL_OK) ? 0 : -1;
}

static int sdio_write8(uint32_t func, uint32_t addr, uint8_t v)
{
    HAL_SDIO_DirectCmd_TypeDef c = { .Reg_Addr = addr, .ReadAfterWrite = HAL_SDIO_WRITE_ONLY,
                                     .IOFunctionNbr = (uint8_t)func };
    return (HAL_SDIO_WriteDirect(&hsdio, &c, v) == HAL_OK) ? 0 : -1;
}

/* ---- MM6108 register access ---- */

static void win_invalidate(void)
{
    win_cache[1] = WIN_INVALID;
    win_cache[2] = WIN_INVALID;
}

void radio_window_invalidate(void)
{
    win_invalidate();
}

static int mm_window_set_fn(uint32_t fn, uint32_t addr)
{
    uint32_t base = addr & 0xFFFF0000UL;

    if (win_cache[fn] == base) {
        return 0;
    }
    if (sdio_write8(fn, MORSE_REG_ADDRESS_WINDOW_0, (uint8_t)(addr >> 16)) != 0 ||
        sdio_write8(fn, MORSE_REG_ADDRESS_WINDOW_1, (uint8_t)(addr >> 24)) != 0 ||
        sdio_write8(fn, MORSE_REG_ADDRESS_CONFIG, MORSE_CONFIG_ACCESS_4BYTE) != 0) {
        win_invalidate();
        return -1;
    }
    win_cache[fn] = base;
    return 0;
}

#define RECOVER_WAIT_MS     10U

/*
 * After a failed CMD53 the HAL has returned but the SDMMC data path may still be active, which blocks every later
 * command. Abort the transfer card-side (CMD52 write of fn to CCCR I/O Abort, sent as a stop command), reset the host
 * data path and FIFO, clear all flags and restore the HAL handle.
 */
static void sdio_recover(uint32_t fn)
{
    SDMMC_TypeDef *sd = hsdio.Instance;
    uint32_t t0;

    last_fail_sta = sd->STA;
    last_fail_err = HAL_SDIO_GetError(&hsdio);
    recover_count++;

    if ((last_fail_sta & (SDMMC_STA_DPSMACT | SDMMC_STA_CPSMACT)) != 0U) {
        __SDMMC_CLEAR_FLAG(sd, SDMMC_STATIC_FLAGS);
        sd->ARG = (1UL << 31) | (0UL << 28) | (0x06UL << 9) | (fn & 7U);
        sd->CMD = 52U | SDMMC_RESPONSE_SHORT | SDMMC_CMD_CPSMEN | SDMMC_CMD_CMDSTOP;
        t0 = HAL_GetTick();
        while ((sd->STA & (SDMMC_FLAG_CMDREND | SDMMC_FLAG_CTIMEOUT | SDMMC_FLAG_CCRCFAIL)) == 0U &&
               (HAL_GetTick() - t0) < RECOVER_WAIT_MS) {
        }
        __SDMMC_CLEAR_FLAG(sd, SDMMC_STATIC_FLAGS);
    }

    __SDMMC_CMDTRANS_DISABLE(sd);
    sd->DCTRL |= SDMMC_DCTRL_FIFORST;
    __SDMMC_CLEAR_FLAG(sd, SDMMC_STATIC_FLAGS | SDMMC_STATIC_DATA_FLAGS);
    t0 = HAL_GetTick();
    while ((sd->STA & SDMMC_STA_DPSMACT) != 0U && (HAL_GetTick() - t0) < RECOVER_WAIT_MS) {
    }
    last_recover_sta = sd->STA;

    hsdio.State = HAL_SDIO_STATE_READY;
    hsdio.Context = SDIO_CONTEXT_NONE;
    win_invalidate();
}

void radio_sdio_fail_info(uint32_t *sta, uint32_t *err, uint32_t *recov_sta, uint32_t *count)
{
    if (sta != NULL) {
        *sta = last_fail_sta;
    }
    if (err != NULL) {
        *err = last_fail_err;
    }
    if (recov_sta != NULL) {
        *recov_sta = last_recover_sta;
    }
    if (count != NULL) {
        *count = recover_count;
    }
}

int mm_window_set(uint32_t addr)
{
    return mm_window_set_fn(1, addr);
}

int mm_reg32_read(uint32_t addr, uint32_t *val)
{
    uint8_t b[4];
    HAL_SDIO_ExtendedCmd_TypeDef c = {
        .Reg_Addr      = addr & 0xFFFFU,
        .OpCode        = HAL_SDIO_OP_CODE_AUTO_INC,
        .Block_Mode    = HAL_SDIO_MODE_BYTE,
        .IOFunctionNbr = 1,
    };

    if (mm_window_set(addr) != 0) {
        return -1;
    }
    if (HAL_SDIO_ReadExtended(&hsdio, &c, b, sizeof(b), SDIO_CMD53_TIMEOUT_MS) != HAL_OK) {
        sdio_recover(1U);
        return -1;
    }
    /* Little-endian on the wire. */
    *val = (uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
    return 0;
}

int mm_reg32_write(uint32_t addr, uint32_t val)
{
    uint8_t b[4] = { (uint8_t)val, (uint8_t)(val >> 8), (uint8_t)(val >> 16), (uint8_t)(val >> 24) };
    HAL_SDIO_ExtendedCmd_TypeDef c = {
        .Reg_Addr      = addr & 0xFFFFU,
        .OpCode        = HAL_SDIO_OP_CODE_AUTO_INC,
        .Block_Mode    = HAL_SDIO_MODE_BYTE,
        .IOFunctionNbr = 1,
    };

    if (mm_window_set(addr) != 0) {
        return -1;
    }
    if (HAL_SDIO_WriteExtended(&hsdio, &c, b, sizeof(b), SDIO_CMD53_TIMEOUT_MS) != HAL_OK) {
        sdio_recover(1U);
        return -1;
    }
    return 0;
}

/* One CMD53 on function 2 at the current window; 0 ok, -1 error (HAL state reset, window cache dropped). */
static int bulk_cmd53(uint32_t off, uint8_t *buf, uint32_t len, uint32_t block_mode, int write)
{
    HAL_SDIO_ExtendedCmd_TypeDef c = {
        .Reg_Addr      = off,
        .OpCode        = HAL_SDIO_OP_CODE_AUTO_INC,
        .Block_Mode    = block_mode,
        .IOFunctionNbr = 2,
    };
    HAL_StatusTypeDef st = write ? HAL_SDIO_WriteExtended(&hsdio, &c, buf, len, SDIO_BULK_TIMEOUT_MS)
                                 : HAL_SDIO_ReadExtended(&hsdio, &c, buf, len, SDIO_BULK_TIMEOUT_MS);

    if (st != HAL_OK) {
        sdio_recover(2U);
        return -1;
    }
    return 0;
}

/* Function 2, 4-byte access, split at 64 KB windows; whole 512-byte blocks in block mode, the rest in byte mode. */
static int bulk_xfer(uint32_t addr, uint8_t *buf, uint32_t len, int write)
{
    if (len == 0U || (len & 3U) != 0U || (((uintptr_t)buf) & 3U) != 0U) {
        return -1;
    }
    while (len > 0U) {
        uint32_t chunk = MM_WINDOW_SIZE - (addr & 0xFFFFU);
        uint32_t blk, off = addr & 0xFFFFU;

        if (chunk > len) {
            chunk = len;
        }
        if (mm_window_set_fn(2, addr) != 0) {
            return -1;
        }
        blk = chunk & ~(SDIO_BLOCK_SIZE - 1U);
        if (blk != 0U && bulk_cmd53(off, buf, blk, HAL_SDIO_MODE_BLOCK, write) != 0) {
            return -1;
        }
        if (chunk > blk && bulk_cmd53(off + blk, buf + blk, chunk - blk, HAL_SDIO_MODE_BYTE, write) != 0) {
            return -1;
        }
        addr += chunk;
        buf += chunk;
        len -= chunk;
    }
    return 0;
}

int mm_bulk_write(uint32_t addr, const void *buf, uint32_t len)
{
    return bulk_xfer(addr, (uint8_t *)(uintptr_t)buf, len, 1);
}

int mm_bulk_read(uint32_t addr, void *buf, uint32_t len)
{
    if (bulk_xfer(addr, (uint8_t *)buf, len, 0) != 0) {
        return -1;
    }
    /* Chip quirk: word 1 sometimes comes back as a copy of word 0. Re-read the first 8 bytes once. */
    if (len >= 8U && ((const uint32_t *)buf)[0] == ((const uint32_t *)buf)[1]) {
        bulk_dup_retries++;
        if (bulk_xfer(addr, (uint8_t *)buf, 8U, 0) != 0) {
            return -1;
        }
    }
    return 0;
}

uint32_t mm_bulk_dup_word_retries(void)
{
    return bulk_dup_retries;
}

uint32_t radio_sdio_error(void)
{
    return HAL_SDIO_GetError(&hsdio);
}

uint32_t radio_sdio_clk_hz(void)
{
    return g_radio_status.sdio_clk_hz;
}

/* ---- CIS ---- */

/* Walk the CIS at cis_ptr (read through function 0) for CISTPL_MANFID. 0 found, -1 not found / error. */
static int cis_find_manfid(uint32_t cis_ptr, uint32_t *vendor, uint32_t *device)
{
    uint32_t off = 0;

    while (off < CIS_WALK_MAX) {
        uint8_t code, link;

        if (sdio_read8(0, cis_ptr + off, &code) != 0 || code == CISTPL_END) {
            return -1;
        }
        if (code == CISTPL_NULL) {
            off++;
            continue;
        }
        if (sdio_read8(0, cis_ptr + off + 1U, &link) != 0 || link == CISTPL_END) {
            return -1;
        }
        if (code == CISTPL_MANFID && link >= 4U) {
            uint8_t m[4];
            for (uint32_t i = 0; i < 4U; i++) {
                if (sdio_read8(0, cis_ptr + off + 2U + i, &m[i]) != 0) {
                    return -1;
                }
            }
            *vendor = (uint32_t)m[0] | ((uint32_t)m[1] << 8);
            *device = (uint32_t)m[2] | ((uint32_t)m[3] << 8);
            return 0;
        }
        off += 2U + link;
    }
    return -1;
}

static int read_cis_ptr(uint32_t reg, uint32_t *ptr)
{
    uint8_t b[3];

    for (uint32_t i = 0; i < 3U; i++) {
        if (sdio_read8(0, reg + i, &b[i]) != 0) {
            return -1;
        }
    }
    *ptr = (uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16);
    return 0;
}

/* ---- probe ---- */

static int fail(enum radio_step step)
{
    g_radio_status.step = (uint32_t)step;
    g_radio_status.result = (uint32_t)(-(int)step);
    g_radio_status.hal_error = HAL_SDIO_GetError(&hsdio);
    return -1;
}

static uint32_t sdio_kernel_hz(void)
{
    return HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_SDMMC1);
}

/* ---- speed step ---- */

static uint8_t speed_ref[SPEED_REF_LEN];
static uint8_t speed_buf[SPEED_REF_LEN];

static void sdio_set_div(uint32_t div)
{
    MODIFY_REG(hsdio.Instance->CLKCR, SDMMC_CLKCR_CLKDIV, div);
}

/*
 * Set the SDMMC clock point: 0 = 10 MHz, 1 = 25 MHz, 2 = 50 MHz high speed. Going up to 2 writes CCCR 0x13 = 0x02 at
 * the current (lower) clock, checks it reads back, then drops the divider to 1; going down from 2 lowers the divider
 * first, then writes CCCR 0x13 = 0x00. Returns 0 ok, -1 on error (clock unchanged for a failed switch to 2).
 */
int radio_set_speed(uint32_t point)
{
    static const uint32_t divs[SPEED_POINTS] = { SDIO_KERNEL_DIV, 2U, 1U };
    uint32_t cur_div = hsdio.Instance->CLKCR & SDMMC_CLKCR_CLKDIV;
    uint32_t was_hs = (cur_div == 1U || cur_div == 0U) ? 1U : 0U;
    uint8_t bs = 0;

    if (point >= SPEED_POINTS) {
        return -1;
    }
    if (point == 2U) {
        if (!was_hs) {
            if (sdio_write8(0, CCCR_BUS_SPEED, CCCR_BSS_SDR25) != 0 ||
                sdio_read8(0, CCCR_BUS_SPEED, &bs) != 0 || (bs & 0x0EU) != CCCR_BSS_SDR25) {
                return -1;
            }
        }
        sdio_set_div(divs[2]);
    } else {
        sdio_set_div(divs[point]);
        if (was_hs && sdio_write8(0, CCCR_BUS_SPEED, 0x00U) != 0) {
            return -1;
        }
    }
    g_radio_status.sdio_clk_hz = sdio_kernel_hz() / (2U * divs[point]);
    g_radio_status.clkcr = hsdio.Instance->CLKCR;
    return 0;
}

/* One iteration: chip ID matches and a 64-byte CMD53 read of the CIS matches the reference. 0 ok, -1 fail. */
static int speed_iter(uint32_t cis_ptr)
{
    uint32_t id;
    HAL_SDIO_ExtendedCmd_TypeDef c = {
        .Reg_Addr      = cis_ptr,
        .OpCode        = HAL_SDIO_OP_CODE_AUTO_INC,
        .Block_Mode    = HAL_SDIO_MODE_BYTE,
        .IOFunctionNbr = 0,
    };

    if (mm_reg32_read(MM6108_REG_CHIP_ID, &id) != 0 || id != g_radio_status.chip_id_4bit) {
        return -1;
    }
    if (HAL_SDIO_ReadExtended(&hsdio, &c, speed_buf, SPEED_REF_LEN, SDIO_CMD53_TIMEOUT_MS) != HAL_OK ||
        memcmp(speed_buf, speed_ref, SPEED_REF_LEN) != 0) {
        return -1;
    }
    return 0;
}

/* Run the loop for point p at the current clock; returns the failure count. */
static uint32_t speed_test(uint32_t p, uint32_t cis_ptr)
{
    uint32_t t0 = HAL_GetTick(), consec = 0, ok = 0, fail_n = 0;

    g_radio_status.spd_hz[p] = sdio_kernel_hz() / (2U * ((hsdio.Instance->CLKCR & SDMMC_CLKCR_CLKDIV) ?
                                                         (hsdio.Instance->CLKCR & SDMMC_CLKCR_CLKDIV) : 1U));
    for (uint32_t i = 0; i < SPEED_TEST_ITERS; i++) {
        if (speed_iter(cis_ptr) == 0) {
            ok++;
            consec = 0;
            continue;
        }
        if (fail_n == 0U) {
            g_radio_status.spd_first_fail_iter[p] = i;
            g_radio_status.spd_first_fail_err[p] = HAL_SDIO_GetError(&hsdio);
        }
        hsdio.State = HAL_SDIO_STATE_READY;     /* belt and braces: HAL error paths already restore it */
        fail_n++;
        if (++consec >= SPEED_TEST_MAX_CONSEC_FAIL) {
            break;
        }
    }
    g_radio_status.spd_ok[p] = ok;
    g_radio_status.spd_fail[p] = fail_n;
    g_radio_status.spd_ms[p] = HAL_GetTick() - t0;
    return fail_n;
}

static int probe(void)
{
    HAL_SDIO_CCCR_TypeDef cccr;
    uint32_t cis_ptr, v;
    uint8_t io_ready = 0;

    /* 0. Re-run support: power off a previous SDMMC session, clear the handle and all per-run state. */
    if (hsdio.State != HAL_SDIO_STATE_RESET) {
        (void)HAL_SDIO_DeInit(&hsdio);      /* SDMMC power off + weak HAL_SDIO_MspDeInit (pins stay AF) */
    }
    memset(&hsdio, 0, sizeof(hsdio));
    hsdio.State = HAL_SDIO_STATE_RESET;     /* HAL_SDIO_Init then runs MspInit again */
    radio_status_reset();
    win_invalidate();
    bulk_dup_retries = 0;
    last_fail_sta = last_fail_err = last_recover_sta = recover_count = 0;
    memset(speed_ref, 0, sizeof(speed_ref));
    memset(speed_buf, 0, sizeof(speed_buf));

    /* 1. Deterministic module reset. */
    g_radio_status.step = RADIO_STEP_RESET;
    HAL_GPIO_WritePin(RADIO_RESET_PORT, RADIO_RESET_PIN, GPIO_PIN_RESET);
    tx_thread_sleep(MS_TO_TICKS(RESET_LOW_MS));
    HAL_GPIO_WritePin(RADIO_RESET_PORT, RADIO_RESET_PIN, GPIO_PIN_SET);
    tx_thread_sleep(MS_TO_TICKS(RESET_SETTLE_MS));
    g_radio_status.busy_pin = (HAL_GPIO_ReadPin(RADIO_BUSY_PORT, RADIO_BUSY_PIN) == GPIO_PIN_SET) ? 1U : 0U;

    /* 2. Enumerate (CMD0/5/3/7 at 400 kHz, 1-bit), then run at ~10 MHz, 1-bit. */
    g_radio_status.step = RADIO_STEP_SDIO_INIT;
    hsdio.Instance                 = SDMMC1;
    hsdio.Init.ClockEdge           = g_radio_cfg.negedge ? SDMMC_CLOCK_EDGE_FALLING : SDMMC_CLOCK_EDGE_RISING;
    hsdio.Init.ClockPowerSave      = SDMMC_CLOCK_POWER_SAVE_DISABLE;
    hsdio.Init.BusWide             = SDMMC_BUS_WIDE_1B;
    hsdio.Init.HardwareFlowControl = g_radio_cfg.hwfc ? SDMMC_HARDWARE_FLOW_CONTROL_ENABLE
                                                      : SDMMC_HARDWARE_FLOW_CONTROL_DISABLE;   /* HWFC stops CK instead of overrun/underrun in polled 64 KB transfers; cfg knob for experiments */
    hsdio.Init.ClockDiv            = SDIO_KERNEL_DIV;
    if (HAL_SDIO_RegisterIdentifyCardCallback(&hsdio, radio_identify_card) != HAL_OK ||
        HAL_SDIO_Init(&hsdio) != HAL_OK) {
        return fail(RADIO_STEP_SDIO_INIT);
    }
    g_radio_status.sdio_clk_hz = sdio_kernel_hz() / (2U * SDIO_KERNEL_DIV);

    /* 3. CCCR. */
    g_radio_status.step = RADIO_STEP_CCCR;
    if (HAL_SDIO_GetCardCommonControlRegister(&hsdio, &cccr) != HAL_OK) {
        return fail(RADIO_STEP_CCCR);
    }
    g_radio_status.cccr_rev = ((uint32_t)cccr.sdio_revision << 16) | ((uint32_t)cccr.sd_spec_revision << 8)
                            | cccr.cccr_revision;
    g_radio_status.card_cap = cccr.card_capability;
    cis_ptr = cccr.commonCISPointer;

    /* 4. CIS: common, then each function's own (optional). */
    g_radio_status.step = RADIO_STEP_CIS;
    if (cis_find_manfid(cis_ptr, (uint32_t *)&g_radio_status.cis_vendor,
                        (uint32_t *)&g_radio_status.cis_device) != 0) {
        return fail(RADIO_STEP_CIS);
    }
    for (uint32_t f = 1; f <= 2U; f++) {
        uint32_t ptr, vendor, device;
        if (read_cis_ptr(FBR_BASE(f) + FBR_CIS_PTR, &ptr) == 0 && ptr != 0U &&
            cis_find_manfid(ptr, &vendor, &device) == 0) {
            if (f == 1U) {
                g_radio_status.f1_vendor = vendor;
                g_radio_status.f1_device = device;
            } else {
                g_radio_status.f2_vendor = vendor;
                g_radio_status.f2_device = device;
            }
        }
    }

    /* 5. Enable functions 1 and 2 and wait for IORx (HAL_SDIO_EnableIOFunction reads IORx once, with no wait). */
    g_radio_status.step = RADIO_STEP_IO_ENABLE;
    if (sdio_write8(0, CCCR_IO_ENABLE, 0x06U) != 0) {
        return fail(RADIO_STEP_IO_ENABLE);
    }
    for (uint32_t waited = 0;; waited++) {
        if (sdio_read8(0, CCCR_IO_READY, &io_ready) != 0) {
            return fail(RADIO_STEP_IO_ENABLE);
        }
        g_radio_status.io_ready = io_ready;
        if ((io_ready & 0x02U) != 0U) {
            break;
        }
        if (waited >= IO_READY_TIMEOUT_MS) {
            return fail(RADIO_STEP_IO_ENABLE);
        }
        tx_thread_sleep(1);
    }

    /* 6. Chip ID, 1-bit. */
    g_radio_status.step = RADIO_STEP_CHIP_ID_1BIT;
    if (mm_reg32_read(MM6108_REG_CHIP_ID, &v) != 0) {
        return fail(RADIO_STEP_CHIP_ID_1BIT);
    }
    g_radio_status.chip_id_1bit = v;
    g_radio_status.bus_width = 1;

    /* 7. 4-bit (HAL_SDIO_SetDataBusWidth sets the host WIDBUS bits and writes CCCR bus-interface control). */
    g_radio_status.step = RADIO_STEP_BUS_4BIT;
    if (HAL_SDIO_SetDataBusWidth(&hsdio, HAL_SDIO_4_WIRES_MODE) != HAL_OK) {
        return fail(RADIO_STEP_BUS_4BIT);
    }
    g_radio_status.step = RADIO_STEP_CHIP_ID_4BIT;
    if (mm_reg32_read(MM6108_REG_CHIP_ID, &v) != 0) {
        return fail(RADIO_STEP_CHIP_ID_4BIT);
    }
    g_radio_status.chip_id_4bit = v;
    g_radio_status.bus_width = 4;

    /* 8. Speed step. Failures here are data; only an unrecoverable link fails the probe. */
    g_radio_status.step = RADIO_STEP_SPEED;
    for (uint32_t i = 0; i < SPEED_REF_LEN; i++) {
        if (sdio_read8(0, cis_ptr + i, &speed_ref[i]) != 0) {
            return fail(RADIO_STEP_SPEED);
        }
    }
    {
        static const uint32_t divs[SPEED_POINTS] = { SDIO_KERNEL_DIV, 2U, 1U };
        uint32_t best = 0;      /* fastest point with zero failures */
        int any_fail = 0;
        uint8_t bs = 0;

        uint32_t max_point = g_radio_cfg.max_point;

        if (speed_test(0, cis_ptr) != 0U) {
            any_fail = 1;
        } else if (max_point >= 1U) {
            sdio_set_div(divs[1]);
            if (speed_test(1, cis_ptr) != 0U) {
                any_fail = 1;
            } else {
                best = 1;
                if (max_point >= 2U && sdio_read8(0, CCCR_BUS_SPEED, &bs) == 0) {
                    g_radio_status.cccr_bus_speed_before = bs;
                    if ((bs & 0x01U) != 0U &&
                        sdio_write8(0, CCCR_BUS_SPEED, CCCR_BSS_SDR25) == 0) {
                        if (sdio_read8(0, CCCR_BUS_SPEED, &bs) == 0) {
                            g_radio_status.cccr_bus_speed_after = bs;
                        }
                        sdio_set_div(divs[2]);
                        if (speed_test(2, cis_ptr) != 0U) {
                            any_fail = 1;
                        } else {
                            best = 2;
                        }
                    }
                }
            }
        }

        if (!any_fail && best == 0U) {
            sdio_set_div(divs[0]);      /* max_point 0: stay at 10 MHz */
        } else if (!any_fail && best == 1U) {
            sdio_set_div(divs[1]);      /* max_point 1, or 50 MHz point not attempted */
        }

        if (any_fail) {
            int ok;

            sdio_set_div(SDIO_KERNEL_DIV);
            if (g_radio_status.spd_hz[2] != 0U && g_radio_status.spd_fail[2] != 0U) {
                (void)sdio_write8(0, CCCR_BUS_SPEED, 0x00U);    /* back to default speed */
            }
            ok = (mm_reg32_read(MM6108_REG_CHIP_ID, &v) == 0 && v == g_radio_status.chip_id_4bit);
            g_radio_status.recovered = ok ? 1U : 0U;
            if (!ok) {
                return fail(RADIO_STEP_SPEED);
            }
            if (best == 1U) {
                sdio_set_div(divs[1]);
            }
        }
        g_radio_status.sdio_clk_hz = g_radio_status.spd_hz[best];
        g_radio_status.clkcr = hsdio.Instance->CLKCR;
    }

    /* 9. Function 2 block size for the bulk path (the self-tests run from radio_thread_entry). */
    g_radio_status.step = RADIO_STEP_BLKSIZE;
    {
        /* CMD52 writes to FBR2 block size (the HAL's SetBlockSize does a CMD53 data write, which hung the data path). */
        uint8_t lo = 0, hi = 0;

        if (sdio_write8(0, FBR_BASE(2) + FBR_BLOCK_SIZE, (uint8_t)(SDIO_BLOCK_SIZE & 0xFFU)) != 0 ||
            sdio_write8(0, FBR_BASE(2) + FBR_BLOCK_SIZE + 1U, (uint8_t)(SDIO_BLOCK_SIZE >> 8)) != 0 ||
            sdio_read8(0, FBR_BASE(2) + FBR_BLOCK_SIZE, &lo) != 0 ||
            sdio_read8(0, FBR_BASE(2) + FBR_BLOCK_SIZE + 1U, &hi) != 0) {
            return fail(RADIO_STEP_BLKSIZE);
        }
        g_radio_status.f2_blksize = (uint32_t)lo | ((uint32_t)hi << 8);
        if (g_radio_status.f2_blksize != SDIO_BLOCK_SIZE) {
            return fail(RADIO_STEP_BLKSIZE);
        }
        hsdio.block_size = SDIO_BLOCK_SIZE;
    }

    g_radio_status.step = RADIO_STEP_DONE;
    return 0;
}

static void radio_thread_entry(ULONG arg)
{
    (void)arg;

    for (;;) {
        g_radio_cfg.rerun = 0;
        g_radio_cfg.run_count++;
        if (probe() == 0) {
            if (g_radio_cfg.run_selftest != 0U) {
                mm_selftest_run();      /* writes DMEM: must run before the firmware load */
            }
            if (g_radio_cfg.fw_boot != 0U) {
                mm_fwboot_run();        /* switches to load_point itself */
            }
        }
        while (g_radio_cfg.rerun == 0U) {       /* results stay in g_radio_status / g_mm_selftest until a re-run */
            tx_thread_sleep(MS_TO_TICKS(100));
        }
    }
}

void radio_create(void)
{
    if (tx_thread_create(&radio_thread, "radio", radio_thread_entry, 0,
                         radio_thread_stack, sizeof(radio_thread_stack),
                         RADIO_THREAD_PRIORITY, RADIO_THREAD_PRIORITY,
                         TX_NO_TIME_SLICE, TX_AUTO_START) != TX_SUCCESS) {
        Error_Handler();
    }
}

static uint32_t gpio_speed_const(uint32_t s)
{
    static const uint32_t map[4] = { GPIO_SPEED_FREQ_LOW, GPIO_SPEED_FREQ_MEDIUM,
                                     GPIO_SPEED_FREQ_HIGH, GPIO_SPEED_FREQ_VERY_HIGH };
    return map[(s > 3U) ? 3U : s];
}

/* HAL hook (weak in the HAL): SDMMC1 clock and pins. */
void HAL_SDIO_MspInit(SDIO_HandleTypeDef *h)
{
    static const struct { GPIO_TypeDef *port; uint32_t pin; } pins[] = {
        { RADIO_SDMMC_CK_PORT,  RADIO_SDMMC_CK_PIN },
        { RADIO_SDMMC_CMD_PORT, RADIO_SDMMC_CMD_PIN },
        { RADIO_SDMMC_D0_PORT,  RADIO_SDMMC_D0_PIN },
        { RADIO_SDMMC_D1_PORT,  RADIO_SDMMC_D1_PIN },
        { RADIO_SDMMC_D2_PORT,  RADIO_SDMMC_D2_PIN },
        { RADIO_SDMMC_D3_PORT,  RADIO_SDMMC_D3_PIN },
    };
    GPIO_InitTypeDef gpio = {0};

    (void)h;

    __HAL_RCC_SDMMC1_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();

    /* External 47k pull-ups to VDD_IO on all six lines. */
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_NOPULL;
    gpio.Speed     = gpio_speed_const(g_radio_cfg.gpio_speed);
    gpio.Alternate = RADIO_SDMMC_AF;
    for (uint32_t i = 0; i < sizeof(pins) / sizeof(pins[0]); i++) {
        gpio.Pin = pins[i].pin;
        gpio.Speed = gpio_speed_const((i == 0U && g_radio_cfg.ck_speed != 0xFFFFFFFFUL) ? g_radio_cfg.ck_speed
                                                                                         : g_radio_cfg.gpio_speed);
        HAL_GPIO_Init(pins[i].port, &gpio);
    }
}
