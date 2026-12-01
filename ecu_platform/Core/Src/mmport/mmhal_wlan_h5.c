/*
 * Copyright 2021-2025 Morse Micro
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Adapted for the STM32H563 ECU (SDMMC1, ThreadX) from the MM-IoT-SDK platform shim
 * framework/src/platforms/mm-ekh08-u575-sdio/mm_shims/mmhal_wlan.c. Changes: H5 clocks/pins/EXTI from board.h,
 * 25 or 50 MHz run clock (MM_SDIO_CLK_HZ) with hardware flow control, FBR block sizes written with CMD52 (no CMD53),
 * recovery of the SDMMC data path after every failed CMD53, UID-derived MAC with an ECU-specific hash.
 * SDMMC1 kernel clock is PLL1Q = 100 MHz (main.c); output clock = 100 MHz / (2 * CLKDIV), CLKDIV is never 0.
 */
#include "main.h"
#include "mm_log.h"
#include "mmhal_wlan.h"
#include "mmlog.h"
#include "mmosal.h"
#include "mmutils.h"
#include <string.h>

#ifndef MM_SDIO_CLK_HZ
#define MM_SDIO_CLK_HZ 25000000U
#endif
#if (MM_SDIO_CLK_HZ != 25000000U) && (MM_SDIO_CLK_HZ != 50000000U)
#error "MM_SDIO_CLK_HZ must be 25000000 or 50000000"
#endif

#define WLAN_SDMMC              SDMMC1
#define SD_INIT_FREQ_HZ         400000U
#define SDMMC_KERNEL_HZ_DEFAULT 100000000U
#define CMD_TIMEOUT_MS          100U
#define RECOVER_WAIT_MS         10U
#define RESET_LOW_MS            25U     /* R16 1k into C17 2.2 uF: hold low >= 20 ms for a deterministic reset */
#define RESET_SETTLE_MS         100U
#define CMD5_POLL_COUNT         100U
#define IRQ_PRIORITY            7U

#define CCCR_IO_ENABLE          0x02U
#define CCCR_INT_ENABLE         0x04U
#define CCCR_BUS_IF_CONTROL     0x07U
#define CCCR_BUS_SPEED          0x13U
#define FBR1_BLOCK_SIZE_LO      0x110U
#define FBR2_BLOCK_SIZE_LO      0x210U

#define R5_ERROR_MASK           0x0000CB00UL    /* COM_CRC, ILLEGAL_CMD, ERROR, FUNCTION_NUMBER, OUT_OF_RANGE */

static struct mmosal_semb *dma_semb_handle;
static mmhal_irq_handler_t spi_irq_handler;
static mmhal_irq_handler_t busy_irq_handler;
static volatile uint32_t sdio_result;
static volatile uint32_t sdio_recover_count;
static volatile uint32_t sdio_last_fail_sta;
static int gpio_ready;

static uint32_t sdmmc_kernel_hz(void)
{
    uint32_t f = HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_SDMMC1);

    return (f != 0U) ? f : SDMMC_KERNEL_HZ_DEFAULT;
}

/* ---- GPIO ---- */

static void wlan_gpio_init(void)
{
    static const struct { GPIO_TypeDef *port; uint32_t pin; } sdmmc_pins[] = {
        { RADIO_SDMMC_CK_PORT,  RADIO_SDMMC_CK_PIN },
        { RADIO_SDMMC_CMD_PORT, RADIO_SDMMC_CMD_PIN },
        { RADIO_SDMMC_D0_PORT,  RADIO_SDMMC_D0_PIN },
        { RADIO_SDMMC_D1_PORT,  RADIO_SDMMC_D1_PIN },
        { RADIO_SDMMC_D2_PORT,  RADIO_SDMMC_D2_PIN },
        { RADIO_SDMMC_D3_PORT,  RADIO_SDMMC_D3_PIN },
    };
    GPIO_InitTypeDef gpio = {0};

    if (gpio_ready) {
        return;
    }
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();

    /* SDMMC1 lines: AF12, external 47k pull-ups on all six, VERY_HIGH speed (50 MHz writes need it). */
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_NOPULL;
    gpio.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = RADIO_SDMMC_AF;
    for (uint32_t i = 0; i < sizeof(sdmmc_pins) / sizeof(sdmmc_pins[0]); i++) {
        gpio.Pin = sdmmc_pins[i].pin;
        HAL_GPIO_Init(sdmmc_pins[i].port, &gpio);
    }

    /* RESET_N and WAKE: outputs, driven inactive (reset released, module awake) before switching to output mode. */
    HAL_GPIO_WritePin(RADIO_RESET_PORT, RADIO_RESET_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(RADIO_WAKEUP_PORT, RADIO_WAKEUP_PIN, GPIO_PIN_SET);
    gpio.Mode      = GPIO_MODE_OUTPUT_PP;
    gpio.Pull      = GPIO_NOPULL;
    gpio.Speed     = GPIO_SPEED_FREQ_LOW;
    gpio.Alternate = 0;
    gpio.Pin       = RADIO_RESET_PIN;
    HAL_GPIO_Init(RADIO_RESET_PORT, &gpio);
    gpio.Pin       = RADIO_WAKEUP_PIN;
    HAL_GPIO_Init(RADIO_WAKEUP_PORT, &gpio);

    /* BUSY: input from the module (10k pull-down on the board), EXTI line 8 on the rising edge. */
    gpio.Mode = GPIO_MODE_IT_RISING;
    gpio.Pull = GPIO_NOPULL;
    gpio.Pin  = RADIO_BUSY_PIN;
    HAL_GPIO_Init(RADIO_BUSY_PORT, &gpio);
    __HAL_GPIO_EXTI_CLEAR_RISING_IT(RADIO_BUSY_PIN);
    HAL_NVIC_SetPriority(EXTI8_IRQn, IRQ_PRIORITY, 0);

    gpio_ready = 1;
}

static void sdmmc_clock_enable(void)
{
    __HAL_RCC_SDMMC1_CLK_ENABLE();
    __HAL_RCC_SDMMC1_FORCE_RESET();
    __HAL_RCC_SDMMC1_RELEASE_RESET();
}

/* ---- reset / wake / busy ---- */

void mmhal_wlan_assert_reset(bool assert_reset)
{
    HAL_GPIO_WritePin(RADIO_RESET_PORT, RADIO_RESET_PIN, assert_reset ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

void mmhal_wlan_hard_reset(void)
{
    mmhal_wlan_assert_reset(true);
    mmosal_task_sleep(RESET_LOW_MS);
    mmhal_wlan_assert_reset(false);
    mmosal_task_sleep(RESET_SETTLE_MS);
}

bool mmhal_wlan_ext_xtal_init_is_required(void)
{
    return false;
}

void mmhal_wlan_wake_assert(void)
{
    HAL_GPIO_WritePin(RADIO_WAKEUP_PORT, RADIO_WAKEUP_PIN, GPIO_PIN_SET);
}

void mmhal_wlan_wake_deassert(void)
{
    HAL_GPIO_WritePin(RADIO_WAKEUP_PORT, RADIO_WAKEUP_PIN, GPIO_PIN_RESET);
}

bool mmhal_wlan_busy_is_asserted(void)
{
    return HAL_GPIO_ReadPin(RADIO_BUSY_PORT, RADIO_BUSY_PIN) == GPIO_PIN_SET;
}

void mmhal_wlan_register_busy_irq_handler(mmhal_irq_handler_t handler)
{
    busy_irq_handler = handler;
}

void mmhal_wlan_set_busy_irq_enabled(bool enabled)
{
    if (enabled) {
        __HAL_GPIO_EXTI_CLEAR_RISING_IT(RADIO_BUSY_PIN);
        NVIC_ClearPendingIRQ(EXTI8_IRQn);
        NVIC_EnableIRQ(EXTI8_IRQn);
    } else {
        NVIC_DisableIRQ(EXTI8_IRQn);
    }
}

void EXTI8_IRQHandler(void)
{
    if (__HAL_GPIO_EXTI_GET_RISING_IT(RADIO_BUSY_PIN) != 0U) {
        __HAL_GPIO_EXTI_CLEAR_RISING_IT(RADIO_BUSY_PIN);
        if (busy_irq_handler != NULL) {
            busy_irq_handler();
            /* Kick the SDIO controller in case the interrupt line is low but the interrupt flag is not set. */
            __SDMMC_OPERATION_DISABLE(WLAN_SDMMC);
            __SDMMC_OPERATION_ENABLE(WLAN_SDMMC);
        }
    }
}

/* ---- init / deinit ---- */

void mmhal_wlan_init(void)
{
    wlan_gpio_init();
    sdmmc_clock_enable();
    HAL_NVIC_SetPriority(SDMMC1_IRQn, IRQ_PRIORITY, 0);
    HAL_NVIC_EnableIRQ(SDMMC1_IRQn);
    if (dma_semb_handle == NULL) {
        dma_semb_handle = mmosal_semb_create("dma_semb");
        MMOSAL_ASSERT(dma_semb_handle != NULL);
    }
    mmhal_wlan_assert_reset(false);
}

void mmhal_wlan_deinit(void)
{
    HAL_NVIC_DisableIRQ(SDMMC1_IRQn);
    if (dma_semb_handle != NULL) {
        mmosal_semb_delete(dma_semb_handle);
        dma_semb_handle = NULL;
    }
    mmhal_wlan_assert_reset(true);
    (void)SDMMC_PowerState_OFF(WLAN_SDMMC);
    __HAL_RCC_SDMMC1_CLK_DISABLE();
}

/* ---- SDIO command path ---- */

int mmhal_wlan_sdio_cmd(uint8_t cmd_idx, uint32_t arg, uint32_t *rsp)
{
    uint32_t sta;
    uint32_t t0 = HAL_GetTick();
    SDMMC_CmdInitTypeDef cmd = { .CmdIndex = cmd_idx,
                                 .Argument = arg,
                                 .Response = SDMMC_RESPONSE_SHORT,
                                 .WaitForInterrupt = SDMMC_WAIT_NO,
                                 .CPSM = SDMMC_CPSM_ENABLE };

    __SDMMC_CLEAR_FLAG(WLAN_SDMMC, SDMMC_STATIC_CMD_FLAGS);
    (void)SDMMC_SendCommand(WLAN_SDMMC, &cmd);

    do {
        if ((HAL_GetTick() - t0) > CMD_TIMEOUT_MS) {
            return MMHAL_SDIO_CMD_TIMEOUT;
        }
        sta = WLAN_SDMMC->STA;
    } while (((sta & SDMMC_STATIC_CMD_FLAGS) == 0U) || ((sta & SDMMC_FLAG_CMDACT) != 0U));

    if ((sta & SDMMC_FLAG_CTIMEOUT) != 0U) {
        __SDMMC_CLEAR_FLAG(WLAN_SDMMC, SDMMC_FLAG_CTIMEOUT);
        return MMHAL_SDIO_CMD_TIMEOUT;
    }
    /* CMD5 returns R4, which carries no CRC (the host flags a CRC failure for it); every other command is checked. */
    if ((sta & SDMMC_FLAG_CCRCFAIL) != 0U && cmd_idx != 5U) {
        __SDMMC_CLEAR_FLAG(WLAN_SDMMC, SDMMC_FLAG_CCRCFAIL);
        return MMHAL_SDIO_CMD_CRC_ERROR;
    }
    __SDMMC_CLEAR_FLAG(WLAN_SDMMC, SDMMC_STATIC_CMD_FLAGS);

    if (rsp != NULL) {
        *rsp = SDMMC_GetResponse(WLAN_SDMMC, SDMMC_RESP1);
    }
    return 0;
}

/* CMD52 write (function 0 unless fn given) with R5 error check. */
static int cmd52_write(enum mmhal_sdio_function fn, uint32_t addr, uint8_t value)
{
    uint32_t rsp = 0;
    int ret = mmhal_wlan_sdio_cmd(52, mmhal_make_cmd52_arg(MMHAL_SDIO_WRITE, fn, addr, value), &rsp);

    if (ret != 0) {
        return ret;
    }
    return ((rsp & R5_ERROR_MASK) != 0U) ? MMHAL_SDIO_OTHER_ERROR : 0;
}

static int cmd52_read(enum mmhal_sdio_function fn, uint32_t addr, uint8_t *value)
{
    uint32_t rsp = 0;
    int ret = mmhal_wlan_sdio_cmd(52, mmhal_make_cmd52_arg(MMHAL_SDIO_READ, fn, addr, 0), &rsp);

    if (ret != 0) {
        return ret;
    }
    *value = (uint8_t)(rsp & 0xFFU);
    return ((rsp & R5_ERROR_MASK) != 0U) ? MMHAL_SDIO_OTHER_ERROR : 0;
}

#define STARTUP_FAIL(what, code)                                      \
    do {                                                              \
        mm_log_printf("sdio startup: %s failed (%d)\n", (what), (code)); \
        return (code);                                                \
    } while (0)

int mmhal_wlan_sdio_startup(void)
{
    uint32_t rsp = 0;
    int ret;
    uint32_t kernel_hz = sdmmc_kernel_hz();
    SDMMC_InitTypeDef init = {
        .ClockEdge           = SDMMC_CLOCK_EDGE_RISING,
        .ClockPowerSave      = SDMMC_CLOCK_POWER_SAVE_DISABLE,
        .BusWide             = SDMMC_BUS_WIDE_1B,
        .HardwareFlowControl = SDMMC_HARDWARE_FLOW_CONTROL_DISABLE,
        .ClockDiv            = kernel_hz / (2U * SD_INIT_FREQ_HZ),
    };

    wlan_gpio_init();
    sdmmc_clock_enable();

    ret = (int)SDMMC_Init(WLAN_SDMMC, init);
    if (ret != 0) {
        STARTUP_FAIL("SDMMC_Init", ret);
    }
    ret = (int)SDMMC_PowerState_ON(WLAN_SDMMC);
    if (ret != 0) {
        STARTUP_FAIL("PowerState", ret);
    }
    HAL_Delay(2);      /* >= 74 clocks at 400 kHz */

    if (SDMMC_CmdGoIdleState(WLAN_SDMMC) != 0U) {
        STARTUP_FAIL("CMD0", MMHAL_SDIO_HW_ERROR);
    }
    /* CMD8 is for SD memory cards; an SDIO-only module does not answer it. Result ignored. */
    (void)mmhal_wlan_sdio_cmd(8, 0x1AAU, &rsp);

    /* CMD5: first with arg 0 to read the OCR, then with the voltage window until the card reports ready (bit 31). */
    ret = mmhal_wlan_sdio_cmd(5, 0, &rsp);
    if (ret != 0) {
        STARTUP_FAIL("CMD5", ret);
    }
    for (uint32_t i = 0; i < CMD5_POLL_COUNT; i++) {
        ret = mmhal_wlan_sdio_cmd(5, 0xFC0000U, &rsp);
        if (ret != 0) {
            STARTUP_FAIL("CMD5 (ocr)", ret);
        }
        if ((rsp & 0x80000000UL) != 0U) {
            break;
        }
        HAL_Delay(10);
    }
    if ((rsp & 0x80000000UL) == 0U) {
        STARTUP_FAIL("CMD5 (not ready)", MMHAL_SDIO_CMD_TIMEOUT);
    }

    ret = mmhal_wlan_sdio_cmd(3, 0, &rsp);
    if (ret != 0) {
        STARTUP_FAIL("CMD3", ret);
    }
    ret = mmhal_wlan_sdio_cmd(7, rsp & 0xFFFF0000UL, &rsp);
    if (ret != 0) {
        STARTUP_FAIL("CMD7", ret);
    }

    /* Card side: 4-bit bus, enable functions 1 and 2, interrupts (master + F1 + F2). */
    if ((ret = cmd52_write(MMHAL_SDIO_FUNCTION_0, CCCR_BUS_IF_CONTROL, 0x02)) != 0) {
        STARTUP_FAIL("CMD52 bus width", ret);
    }
    if ((ret = cmd52_write(MMHAL_SDIO_FUNCTION_0, CCCR_IO_ENABLE, 0x06)) != 0) {
        STARTUP_FAIL("CMD52 io enable", ret);
    }
    if ((ret = cmd52_write(MMHAL_SDIO_FUNCTION_0, CCCR_INT_ENABLE, 0x07)) != 0) {
        STARTUP_FAIL("CMD52 int enable", ret);
    }

    /* Function block sizes by CMD52 (a 2-byte CMD53 write wedges this card): F1 = 8, F2 = 512, the only sizes
     * morselib uses. */
    if ((ret = cmd52_write(MMHAL_SDIO_FUNCTION_0, FBR1_BLOCK_SIZE_LO, 0x08)) != 0 ||
        (ret = cmd52_write(MMHAL_SDIO_FUNCTION_0, FBR1_BLOCK_SIZE_LO + 1U, 0x00)) != 0 ||
        (ret = cmd52_write(MMHAL_SDIO_FUNCTION_0, FBR2_BLOCK_SIZE_LO, 0x00)) != 0 ||
        (ret = cmd52_write(MMHAL_SDIO_FUNCTION_0, FBR2_BLOCK_SIZE_LO + 1U, 0x02)) != 0) {
        STARTUP_FAIL("CMD52 block size", ret);
    }

    /* Morse address window registers on function 1 (address window config, as in the U575 shim). */
    if ((ret = cmd52_write(MMHAL_SDIO_FUNCTION_1, 0x10000U, 0x05)) != 0 ||
        (ret = cmd52_write(MMHAL_SDIO_FUNCTION_1, 0x10001U, 0x10)) != 0 ||
        (ret = cmd52_write(MMHAL_SDIO_FUNCTION_1, 0x10002U, 0x02)) != 0) {
        STARTUP_FAIL("CMD52 window", ret);
    }

#if MM_SDIO_CLK_HZ == 50000000U
    {
        uint8_t bus_speed = 0;

        /* High-speed mode (SHS) must be enabled on the card before the clock goes above 25 MHz. */
        if ((ret = cmd52_write(MMHAL_SDIO_FUNCTION_0, CCCR_BUS_SPEED, 0x02)) != 0 ||
            (ret = cmd52_read(MMHAL_SDIO_FUNCTION_0, CCCR_BUS_SPEED, &bus_speed)) != 0) {
            STARTUP_FAIL("CMD52 high speed", ret);
        }
        if ((bus_speed & 0x0EU) != 0x02U) {
            STARTUP_FAIL("high speed readback", MMHAL_SDIO_OTHER_ERROR);
        }
    }
#else
    (void)cmd52_read;
#endif

    /* Host side: 4-bit bus, hardware flow control, rising edge, run clock. */
    init.BusWide             = SDMMC_BUS_WIDE_4B;
    init.HardwareFlowControl = SDMMC_HARDWARE_FLOW_CONTROL_ENABLE;
    init.ClockDiv            = kernel_hz / (2U * MM_SDIO_CLK_HZ);
    if (init.ClockDiv == 0U) {
        STARTUP_FAIL("clock divider", MMHAL_SDIO_HW_ERROR);
    }
    ret = (int)SDMMC_Init(WLAN_SDMMC, init);
    if (ret != 0) {
        STARTUP_FAIL("SDMMC_Init run", ret);
    }
    __SDMMC_OPERATION_ENABLE(WLAN_SDMMC);
    return 0;
}

/* ---- SDIO interrupt (card interrupt on DAT1) ---- */

void mmhal_wlan_register_spi_irq_handler(mmhal_irq_handler_t handler)
{
    spi_irq_handler = handler;
}

bool mmhal_wlan_spi_irq_is_asserted(void)
{
    return __SDMMC_GET_IT(WLAN_SDMMC, SDMMC_IT_SDIOIT);
}

void mmhal_wlan_set_spi_irq_enabled(bool enabled)
{
    if (enabled) {
        __SDMMC_ENABLE_IT(WLAN_SDMMC, SDMMC_IT_SDIOIT);
        /* Kick the SDIO controller in case the interrupt line is low but the interrupt flag is not set. */
        __SDMMC_OPERATION_DISABLE(WLAN_SDMMC);
        __SDMMC_OPERATION_ENABLE(WLAN_SDMMC);
    } else {
        __SDMMC_DISABLE_IT(WLAN_SDMMC, SDMMC_IT_SDIOIT);
    }
}

void mmhal_wlan_clear_spi_irq(void)
{
    __SDMMC_CLEAR_IT(WLAN_SDMMC, SDMMC_IT_SDIOIT);
}

/* ---- CMD53 ---- */

/*
 * After a failed CMD53 the data path can stay active (DPSMACT | BUSYD0) and every later command times out. Abort the
 * transfer card-side (CMD52 write of the function number to CCCR I/O abort, sent as a stop command), then reset the
 * host data path and FIFO, clear all flags and wait for DPSMACT to drop.
 */
static void sdio_recover(uint32_t fn)
{
    SDMMC_TypeDef *sd = WLAN_SDMMC;
    uint32_t t0;
    uint32_t sta = sd->STA;

    sdio_last_fail_sta = sta;
    sdio_recover_count++;

    __SDMMC_DISABLE_IT(sd, SDMMC_STATIC_DATA_FLAGS);
    if ((sta & (SDMMC_STA_DPSMACT | SDMMC_STA_CPSMACT)) != 0U) {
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
    sd->DLEN = 0;
    sd->IDMACTRL = SDMMC_DISABLE_IDMA;
    __SDMMC_CLEAR_FLAG(sd, SDMMC_STATIC_FLAGS | SDMMC_STATIC_DATA_FLAGS);
    t0 = HAL_GetTick();
    while ((sd->STA & SDMMC_STA_DPSMACT) != 0U && (HAL_GetTick() - t0) < RECOVER_WAIT_MS) {
    }
    sd->DCTRL = SDMMC_DCTRL_SDIOEN;
    sdio_result = 0;
    while (mmosal_semb_wait(dma_semb_handle, 0)) {      /* drop a stale completion */
    }
}

static int cmd53_result_to_error(uint32_t result, int write)
{
    if (result == 0U || (result & SDMMC_FLAG_DTIMEOUT) != 0U) {
        return MMHAL_SDIO_DATA_TIMEOUT;
    }
    if ((result & SDMMC_FLAG_DCRCFAIL) != 0U) {
        return MMHAL_SDIO_DATA_CRC_ERROR;
    }
    if (write && (result & SDMMC_FLAG_TXUNDERR) != 0U) {
        return MMHAL_SDIO_DATA_UNDERFLOW;
    }
    if (!write && (result & SDMMC_FLAG_RXOVERR) != 0U) {
        return MMHAL_SDIO_DATA_OVERRUN;
    }
    return MMHAL_SDIO_OTHER_ERROR;
}

/* One CMD53 with IDMA single-buffer. dir_to_card: 1 = write, 0 = read. Returns 0 or an mmhal_sdio_error_codes value. */
static int cmd53_transfer(uint32_t sdio_arg, uint8_t *data, uint32_t transfer_length_bytes, uint32_t block_size_arg,
                          int byte_mode, int dir_to_card, uint32_t wait_ms)
{
    uint32_t fn = (sdio_arg >> 28) & 7U;
    uint32_t rsp;
    uint32_t it_mask;
    int ret;

    WLAN_SDMMC->DTIMER = SDMMC_DATATIMEOUT;
    WLAN_SDMMC->DLEN = transfer_length_bytes;

    __SDMMC_OPERATION_DISABLE(WLAN_SDMMC);
    WLAN_SDMMC->DCTRL = SDMMC_DCTRL_SDIOEN | block_size_arg |
                        (dir_to_card ? SDMMC_TRANSFER_DIR_TO_CARD : SDMMC_TRANSFER_DIR_TO_SDMMC) |
                        (byte_mode ? SDMMC_DCTRL_DTMODE_0 : SDMMC_TRANSFER_MODE_BLOCK) | SDMMC_DPSM_DISABLE;

    __SDMMC_CLEAR_FLAG(WLAN_SDMMC, SDMMC_STATIC_DATA_FLAGS);
    __SDMMC_CMDTRANS_ENABLE(WLAN_SDMMC);
    WLAN_SDMMC->IDMABASER = (uint32_t)(uintptr_t)data;
    WLAN_SDMMC->IDMACTRL = SDMMC_ENABLE_IDMA_SINGLE_BUFF;

    sdio_result = 0;
    ret = mmhal_wlan_sdio_cmd(53, sdio_arg, &rsp);
    if (ret != 0) {
        sdio_recover(fn);
        return ret;
    }

    it_mask = dir_to_card ? (SDMMC_IT_DATAEND | SDMMC_IT_DTIMEOUT | SDMMC_IT_TXUNDERR | SDMMC_IT_DCRCFAIL)
                          : (SDMMC_IT_DATAEND | SDMMC_IT_DTIMEOUT | SDMMC_IT_RXOVERR | SDMMC_IT_DCRCFAIL);
    __SDMMC_ENABLE_IT(WLAN_SDMMC, it_mask);
    (void)mmosal_semb_wait(dma_semb_handle, wait_ms);

    __SDMMC_DISABLE_IT(WLAN_SDMMC, SDMMC_STATIC_DATA_FLAGS);
    __SDMMC_CLEAR_FLAG(WLAN_SDMMC, SDMMC_STATIC_DATA_FLAGS);

    if ((sdio_result & SDMMC_FLAG_DATAEND) != 0U) {
        /* Re-enable SDIO operation (enables the card interrupt detection). */
        __SDMMC_OPERATION_ENABLE(WLAN_SDMMC);
        return 0;
    }
    ret = cmd53_result_to_error(sdio_result, dir_to_card);
    sdio_recover(fn);
    __SDMMC_OPERATION_ENABLE(WLAN_SDMMC);
    return ret;
}

static int block_size_to_arg(uint16_t block_size, uint32_t *arg, int *byte_mode)
{
    *byte_mode = 0;
    if (block_size == 8U) {
        *arg = SDMMC_DATABLOCK_SIZE_8B;
    } else if (block_size == 512U) {
        *arg = SDMMC_DATABLOCK_SIZE_512B;
    } else if (block_size == 0U) {
        *arg = SDMMC_DATABLOCK_SIZE_512B;       /* ignored in byte (multibyte) mode */
        *byte_mode = 1;
    } else {
        return MMHAL_SDIO_INVALID_ARGUMENT;
    }
    return 0;
}

int mmhal_wlan_sdio_cmd53_write(const struct mmhal_wlan_sdio_cmd53_write_args *args)
{
    uint32_t bytes = args->transfer_length;
    uint32_t bs_arg;
    int byte_mode;

    if (block_size_to_arg(args->block_size, &bs_arg, &byte_mode) != 0) {
        mm_log_printf("cmd53 write: unsupported block size %u\n", (unsigned)args->block_size);
        return MMHAL_SDIO_INVALID_ARGUMENT;
    }
    if (!byte_mode) {
        bytes *= args->block_size;
    }
    if ((bytes & 3U) != 0U || (((uintptr_t)args->data) & 3U) != 0U) {
        mm_log_printf("cmd53 write: length %lu / buffer %p not word aligned\n", (unsigned long)bytes, args->data);
        return MMHAL_SDIO_INVALID_ARGUMENT;
    }
    return cmd53_transfer(args->sdio_arg, (uint8_t *)(uintptr_t)args->data, bytes, bs_arg, byte_mode, 1, 750U);
}

int mmhal_wlan_sdio_cmd53_read(const struct mmhal_wlan_sdio_cmd53_read_args *args)
{
    uint32_t bytes = args->transfer_length;
    uint32_t bs_arg;
    int byte_mode;

    if (block_size_to_arg(args->block_size, &bs_arg, &byte_mode) != 0) {
        mm_log_printf("cmd53 read: unsupported block size %u\n", (unsigned)args->block_size);
        return MMHAL_SDIO_INVALID_ARGUMENT;
    }
    if (!byte_mode) {
        bytes *= args->block_size;
    }
    MMOSAL_ASSERT((bytes & 3U) == 0U);
    MMOSAL_ASSERT((((uintptr_t)args->data) & 3U) == 0U);
    return cmd53_transfer(args->sdio_arg, args->data, bytes, bs_arg, byte_mode, 0, 1000U);
}

void SDMMC1_IRQHandler(void)
{
    if (__SDMMC_GET_FLAG(WLAN_SDMMC, SDMMC_STATIC_DATA_FLAGS)) {
        sdio_result = WLAN_SDMMC->STA & SDMMC_STATIC_DATA_FLAGS;
        __SDMMC_CLEAR_FLAG(WLAN_SDMMC, SDMMC_STATIC_DATA_FLAGS);
        __SDMMC_DISABLE_IT(WLAN_SDMMC, SDMMC_STATIC_DATA_FLAGS);
        __SDMMC_CMDTRANS_DISABLE(WLAN_SDMMC);
        WLAN_SDMMC->DLEN = 0;
        WLAN_SDMMC->DCTRL = 0;
        WLAN_SDMMC->IDMACTRL = SDMMC_DISABLE_IDMA;
        if (dma_semb_handle != NULL) {
            (void)mmosal_semb_give_from_isr(dma_semb_handle);
        }
    }

    /* Card interrupt enabled and asserted. */
    if ((WLAN_SDMMC->STA & WLAN_SDMMC->MASK & SDMMC_IT_SDIOIT) != 0U) {
        if (spi_irq_handler != NULL) {
            spi_irq_handler();
        }
    }
}

/* ---- SPI transport: not used on this board (SDIO only); morselib's SPI driver still references these. ---- */

void mmhal_wlan_spi_cs_assert(void)
{
}

void mmhal_wlan_spi_cs_deassert(void)
{
}

uint8_t mmhal_wlan_spi_rw(uint8_t data)
{
    (void)data;
    return 0;
}

void mmhal_wlan_spi_read_buf(uint8_t *buf, unsigned len)
{
    (void)buf;
    (void)len;
}

void mmhal_wlan_spi_write_buf(const uint8_t *buf, unsigned len)
{
    (void)buf;
    (void)len;
}

void mmhal_wlan_send_training_seq(void)
{
}

/* ---- chip / MAC ---- */

/*
 * Locally administered MAC from the 96-bit UID. The Ethernet MAC (eth_if.c) is FNV-1a of the UID bytes; this one
 * hashes the UID with a different seed and a "halow" salt so the two interfaces never collide.
 */
static void generate_mac_from_uid(uint8_t *mac)
{
    const uint32_t uid_w[3] = { HAL_GetUIDw0(), HAL_GetUIDw1(), HAL_GetUIDw2() };
    static const uint8_t salt[] = { 'h', 'a', 'l', 'o', 'w' };
    uint64_t h = 0x84222325CBF29CE4ULL;

    for (uint32_t i = 0; i < sizeof(salt); i++) {
        h ^= salt[i];
        h *= 0x100000001B3ULL;
    }
    for (uint32_t i = 0; i < 12U; i++) {
        h ^= (uint8_t)(uid_w[i / 4U] >> (8U * (i % 4U)));
        h *= 0x100000001B3ULL;
    }
    mac[0] = 0x02U;
    for (uint32_t i = 0; i < 5U; i++) {
        mac[1U + i] = (uint8_t)(h >> (8U * i));
    }
}

void mmhal_read_mac_addr(uint8_t *mac_addr)
{
    /* The OTP MAC of the transceiver (already in mac_addr if non-zero) wins if it is a valid station address. */
    if (mm_mac_addr_is_valid_sta(mac_addr)) {
        return;
    }
    generate_mac_from_uid(mac_addr);
}

const struct mmhal_chip *mmhal_get_chip(void)
{
    return &MMHAL_CHIP_TYPE;
}
