/*
 * SD card over SPI1, SPI mode (see sd_spi.h). Mode 0, 8-bit, MSB first, software chip select on PB6.
 * Every command leaves CS low; sd_end() releases it and clocks one extra 0xFF so the card frees MISO.
 */
#include "sd_spi.h"
#include "main.h"
#include "tx_api.h"

#define SD_INIT_PRESCALER       SPI_BAUDRATEPRESCALER_256   /* 100 MHz / 256 = 390 kHz */
#define SD_RUN_PRESCALER        SPI_BAUDRATEPRESCALER_8     /* 100 MHz / 8 = 12.5 MHz */
#define SD_RUN_DIV              8U

#define SD_SPI_TIMEOUT_MS       1000U
#define SD_READY_TIMEOUT_MS     500U
#define SD_WRITE_BUSY_TIMEOUT_MS 500U   /* card busy programming a block (spec max 250 ms) */
#define SD_TOKEN_TIMEOUT_MS     200U
#define SD_ACMD41_TIMEOUT_MS    1000U
#define SD_TOKEN_START_BLOCK    0xFEU
#define SD_DATA_RESP_ACCEPTED   0x05U

#define CMD0    0U
#define CMD8    8U
#define CMD9    9U
#define CMD13   13U
#define CMD16   16U
#define CMD17   17U
#define CMD24   24U
#define CMD41   41U
#define CMD55   55U
#define CMD58   58U

static SPI_HandleTypeDef sd_hspi;
static uint8_t ff_buf[SD_SECTOR_SIZE];
static int card_type;
static uint32_t sector_count;
static uint32_t ocr;
static uint32_t spi_div;
static uint32_t last_detail;
static int last_error;

static HAL_StatusTypeDef sd_spi_setup(uint32_t prescaler)
{
    sd_hspi.Instance               = SPI1;
    sd_hspi.Init.Mode              = SPI_MODE_MASTER;
    sd_hspi.Init.Direction         = SPI_DIRECTION_2LINES;
    sd_hspi.Init.DataSize          = SPI_DATASIZE_8BIT;
    sd_hspi.Init.CLKPolarity       = SPI_POLARITY_LOW;
    sd_hspi.Init.CLKPhase          = SPI_PHASE_1EDGE;
    sd_hspi.Init.NSS               = SPI_NSS_SOFT;
    sd_hspi.Init.BaudRatePrescaler = prescaler;
    sd_hspi.Init.FirstBit          = SPI_FIRSTBIT_MSB;
    sd_hspi.Init.TIMode            = SPI_TIMODE_DISABLE;
    sd_hspi.Init.CRCCalculation    = SPI_CRCCALCULATION_DISABLE;
    sd_hspi.Init.CRCPolynomial     = 7;
    sd_hspi.Init.CRCLength         = SPI_CRC_LENGTH_DATASIZE;
    sd_hspi.Init.NSSPMode          = SPI_NSS_PULSE_DISABLE;
    sd_hspi.Init.NSSPolarity       = SPI_NSS_POLARITY_LOW;
    sd_hspi.Init.FifoThreshold     = SPI_FIFO_THRESHOLD_01DATA;
    sd_hspi.Init.MasterSSIdleness        = SPI_MASTER_SS_IDLENESS_00CYCLE;
    sd_hspi.Init.MasterInterDataIdleness = SPI_MASTER_INTERDATA_IDLENESS_00CYCLE;
    sd_hspi.Init.MasterReceiverAutoSusp  = SPI_MASTER_RX_AUTOSUSP_DISABLE;
    sd_hspi.Init.MasterKeepIOState = SPI_MASTER_KEEP_IO_STATE_ENABLE;   /* H5: keep pins driven while idle */
    sd_hspi.Init.IOSwap            = SPI_IO_SWAP_DISABLE;
    sd_hspi.Init.ReadyMasterManagement = SPI_RDY_MASTER_MANAGEMENT_INTERNALLY;
    sd_hspi.Init.ReadyPolarity     = SPI_RDY_POLARITY_HIGH;
    return HAL_SPI_Init(&sd_hspi);
}

/* ---- byte / block transfer ---- */

static int xfer(const uint8_t *tx, uint8_t *rx, uint16_t len)
{
    /* HAL_SPI_TransmitReceive rejects a NULL rx buffer; transmit-only callers get scratch space (len <= 512). */
    static uint8_t scratch[SD_SECTOR_SIZE];

    if (rx == NULL) {
        rx = scratch;
    }
    return (HAL_SPI_TransmitReceive(&sd_hspi, (uint8_t *)tx, rx, len, SD_SPI_TIMEOUT_MS) == HAL_OK) ? 0 : -1;
}

static uint8_t sd_byte(uint8_t tx)
{
    uint8_t rx = 0xFF;

    if (xfer(&tx, &rx, 1) != 0) {
        return 0xFF;
    }
    return rx;
}

static void sd_begin(void)
{
    HAL_GPIO_WritePin(SD_CS_PORT, SD_CS_PIN, GPIO_PIN_RESET);
}

static void sd_end(void)
{
    HAL_GPIO_WritePin(SD_CS_PORT, SD_CS_PIN, GPIO_PIN_SET);
    (void)sd_byte(0xFF);
}

/* Wait until the card releases DO (reads 0xFF). */
static int sd_wait_ready(void)
{
    const uint32_t start = HAL_GetTick();

    while (sd_byte(0xFF) != 0xFFU) {
        if ((HAL_GetTick() - start) > SD_READY_TIMEOUT_MS) {
            return -1;
        }
    }
    return 0;
}

/* Send a command with CS low and return R1 (0xFF if no response). Caller reads any extra bytes, then sd_end(). */
static uint8_t sd_cmd(uint8_t idx, uint32_t arg, uint8_t crc)
{
    uint8_t frame[6] = {
        (uint8_t)(0x40U | idx), (uint8_t)(arg >> 24), (uint8_t)(arg >> 16), (uint8_t)(arg >> 8), (uint8_t)arg, crc
    };

    sd_begin();
    if (sd_wait_ready() != 0) {
        return 0xFF;
    }
    if (xfer(frame, NULL, sizeof(frame)) != 0) {
        return 0xFF;
    }
    for (uint32_t i = 0; i < 8U; i++) {     /* R1 arrives within 8 bytes; bit 7 clear */
        uint8_t r = sd_byte(0xFF);
        if ((r & 0x80U) == 0U) {
            return r;
        }
    }
    return 0xFF;
}

static uint32_t sd_read32(void)
{
    uint32_t v = 0;

    for (uint32_t i = 0; i < 4U; i++) {
        v = (v << 8) | sd_byte(0xFF);
    }
    return v;
}

/* Wait for the start-of-block token. Returns the token (0xFE) or whatever was seen last. */
static uint8_t sd_wait_token(void)
{
    const uint32_t start = HAL_GetTick();
    uint8_t t;

    do {
        t = sd_byte(0xFF);
    } while (t == 0xFFU && (HAL_GetTick() - start) <= SD_TOKEN_TIMEOUT_MS);
    return t;
}

static int fail(int code, uint32_t detail)
{
    last_detail = detail;
    last_error = code;
    return code;
}

/* ---- init ---- */

static void parse_csd(const uint8_t *csd)
{
    if ((csd[0] >> 6) == 1U) {          /* CSD v2: (C_SIZE + 1) * 512 KB */
        uint32_t c_size = ((uint32_t)(csd[7] & 0x3FU) << 16) | ((uint32_t)csd[8] << 8) | csd[9];
        sector_count = (c_size + 1U) * 1024U;
    } else {                            /* CSD v1: (C_SIZE + 1) * 2^(C_SIZE_MULT + 2) * 2^READ_BL_LEN bytes */
        uint32_t bl_len = csd[5] & 0x0FU;
        uint32_t c_size = ((uint32_t)(csd[6] & 0x03U) << 10) | ((uint32_t)csd[7] << 2) | (csd[8] >> 6);
        uint32_t mult = ((uint32_t)(csd[9] & 0x03U) << 1) | (csd[10] >> 7);
        sector_count = (c_size + 1U) << (mult + 2U + bl_len - 9U);
    }
}

int sd_spi_init(void)
{
    uint8_t r, csd[16];
    int v2;

    card_type = SD_CARD_NONE;
    sector_count = 0;
    ocr = 0;
    last_detail = 0;
    for (uint32_t i = 0; i < sizeof(ff_buf); i++) {
        ff_buf[i] = 0xFF;
    }

    if (sd_spi_setup(SD_INIT_PRESCALER) != HAL_OK) {
        return fail(SD_ERR_SPI, HAL_SPI_GetError(&sd_hspi));
    }
    spi_div = 256U;

    /* >= 80 clocks with CS high. */
    HAL_GPIO_WritePin(SD_CS_PORT, SD_CS_PIN, GPIO_PIN_SET);
    if (xfer(ff_buf, NULL, 16) != 0) {
        return fail(SD_ERR_SPI, 0);
    }

    /* CMD0 -> idle (R1 = 0x01). */
    r = 0xFF;
    for (uint32_t i = 0; i < 10U; i++) {
        r = sd_cmd(CMD0, 0, 0x95);
        sd_end();
        if (r == 0x01U) {
            break;
        }
        tx_thread_sleep(1);
    }
    if (r != 0x01U) {
        return fail(SD_ERR_CMD0, r);
    }

    /* CMD8: echo -> v2, illegal command -> v1. */
    r = sd_cmd(CMD8, 0x1AA, 0x87);
    if ((r & 0x04U) != 0U && r != 0xFFU) {
        v2 = 0;
        sd_end();
    } else if (r == 0x01U) {
        uint32_t echo = sd_read32();
        sd_end();
        if ((echo & 0xFFFU) != 0x1AAU) {
            return fail(SD_ERR_CMD8, echo);
        }
        v2 = 1;
    } else {
        sd_end();
        return fail(SD_ERR_CMD8, r);
    }

    /* ACMD41 until ready (R1 = 0). */
    {
        const uint32_t start = HAL_GetTick();
        for (;;) {
            r = sd_cmd(CMD55, 0, 0x65);
            sd_end();
            if (r <= 0x01U) {
                r = sd_cmd(CMD41, v2 ? 0x40000000UL : 0UL, 0x77);
                sd_end();
                if (r == 0x00U) {
                    break;
                }
            }
            if ((HAL_GetTick() - start) > SD_ACMD41_TIMEOUT_MS || r > 0x01U) {
                return fail(SD_ERR_ACMD41, r);
            }
            tx_thread_sleep(1);
        }
    }

    /* CMD58: OCR; CCS (bit 30) selects block addressing. */
    r = sd_cmd(CMD58, 0, 0x01);
    if (r != 0x00U) {
        sd_end();
        return fail(SD_ERR_CMD58, r);
    }
    ocr = sd_read32();
    sd_end();
    if (v2 && (ocr & (1UL << 30)) != 0U) {
        card_type = SD_CARD_SDHC;
    } else {
        card_type = v2 ? SD_CARD_V2_SDSC : SD_CARD_V1_SDSC;
        r = sd_cmd(CMD16, SD_SECTOR_SIZE, 0x01);
        sd_end();
        if (r != 0x00U) {
            return fail(SD_ERR_CMD16, r);
        }
    }

    /* CMD9: CSD -> capacity. */
    r = sd_cmd(CMD9, 0, 0x01);
    if (r != 0x00U) {
        sd_end();
        return fail(SD_ERR_CSD, r);
    }
    r = sd_wait_token();
    if (r != SD_TOKEN_START_BLOCK) {
        sd_end();
        return fail(SD_ERR_CSD, r);
    }
    if (xfer(ff_buf, csd, sizeof(csd)) != 0) {
        sd_end();
        return fail(SD_ERR_CSD, 0);
    }
    (void)sd_byte(0xFF);    /* 16-bit CRC, ignored */
    (void)sd_byte(0xFF);
    sd_end();
    parse_csd(csd);

    /* Full speed. */
    (void)HAL_SPI_DeInit(&sd_hspi);
    if (sd_spi_setup(SD_RUN_PRESCALER) != HAL_OK) {
        return fail(SD_ERR_SPI, HAL_SPI_GetError(&sd_hspi));
    }
    spi_div = SD_RUN_DIV;
    return 0;
}

int sd_spi_read(uint32_t sector, uint8_t *buf, uint32_t count)
{
    if (card_type == SD_CARD_NONE || buf == NULL || count == 0U ||
        sector >= sector_count || count > sector_count - sector) {
        return fail(SD_ERR_RANGE, sector);
    }

    for (uint32_t i = 0; i < count; i++) {
        uint32_t s = sector + i;
        uint32_t addr = (card_type == SD_CARD_SDHC) ? s : s * SD_SECTOR_SIZE;
        uint8_t r = sd_cmd(CMD17, addr, 0x01);

        if (r != 0x00U) {
            sd_end();
            return fail(SD_ERR_READ, r);
        }
        r = sd_wait_token();
        if (r != SD_TOKEN_START_BLOCK) {
            sd_end();
            return fail(SD_ERR_READ, r);
        }
        if (xfer(ff_buf, buf + i * SD_SECTOR_SIZE, SD_SECTOR_SIZE) != 0) {
            sd_end();
            return fail(SD_ERR_READ, 0);
        }
        (void)sd_byte(0xFF);    /* 16-bit CRC, ignored */
        (void)sd_byte(0xFF);
        sd_end();
    }
    return 0;
}

/* Write failed: read the card status (CMD13, R1 + 1 byte) so the failure detail records it. */
static int write_fail(int code, uint32_t cause)
{
    uint32_t r1, r2;

    sd_end();
    r1 = sd_cmd(CMD13, 0, 0x01);
    r2 = sd_byte(0xFF);
    sd_end();
    return fail(code, (r2 << 16) | (r1 << 8) | (cause & 0xFFU));
}

int sd_spi_write(uint32_t sector, const uint8_t *buf, uint32_t count)
{
    if (card_type == SD_CARD_NONE || buf == NULL || count == 0U ||
        sector >= sector_count || count > sector_count - sector) {
        return fail(SD_ERR_RANGE, sector);
    }

    for (uint32_t i = 0; i < count; i++) {
        uint32_t s = sector + i;
        uint32_t addr = (card_type == SD_CARD_SDHC) ? s : s * SD_SECTOR_SIZE;
        uint8_t r = sd_cmd(CMD24, addr, 0x01);
        uint8_t resp = 0xFF;
        uint32_t start;

        if (r != 0x00U) {
            return write_fail(SD_ERR_WRITE, r);
        }
        (void)sd_byte(0xFF);                        /* one gap byte before the token */
        (void)sd_byte(SD_TOKEN_START_BLOCK);
        if (xfer(buf + i * SD_SECTOR_SIZE, NULL, SD_SECTOR_SIZE) != 0) {
            return write_fail(SD_ERR_WRITE, 0);
        }
        (void)sd_byte(0xFF);                        /* dummy CRC */
        (void)sd_byte(0xFF);

        for (uint32_t k = 0; k < 8U; k++) {         /* data response: xxx0sss1 */
            resp = sd_byte(0xFF);
            if ((resp & 0x10U) == 0U) {
                break;
            }
        }
        if ((resp & 0x1FU) != SD_DATA_RESP_ACCEPTED) {      /* 0x0B CRC error, 0x0D write error */
            return write_fail(SD_ERR_WRITE, resp);
        }

        start = HAL_GetTick();
        while (sd_byte(0xFF) != 0xFFU) {            /* DO low while programming */
            if ((HAL_GetTick() - start) > SD_WRITE_BUSY_TIMEOUT_MS) {
                return write_fail(SD_ERR_WRITE_BUSY, 0);
            }
        }
        sd_end();
    }
    return 0;
}

uint32_t sd_spi_sector_count(void) { return sector_count; }
uint32_t sd_spi_ocr(void)          { return ocr; }
int sd_spi_card_type(void)         { return card_type; }
uint32_t sd_spi_detail(void)       { return last_detail; }
int sd_spi_last_error(void)        { return last_error; }

uint32_t sd_spi_clock_hz(void)
{
    return (spi_div == 0U) ? 0U : HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_SPI1) / spi_div;
}

/* HAL hook (weak in the HAL): SPI1 clock and pins. */
void HAL_SPI_MspInit(SPI_HandleTypeDef *h)
{
    GPIO_InitTypeDef gpio = {0};

    if (h->Instance != SPI1) {
        return;
    }
    __HAL_RCC_SPI1_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    /* External 10k pull-ups on MISO/MOSI; PB3/PB4 reset as JTAG pins, AF5 takes them over. */
    gpio.Pin       = SD_SCK_PIN | SD_MISO_PIN | SD_MOSI_PIN;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_NOPULL;
    gpio.Speed     = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = SD_SPI_AF;
    HAL_GPIO_Init(SD_SCK_PORT, &gpio);
}
