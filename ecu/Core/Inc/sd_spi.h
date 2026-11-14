/*
 * SD card over SPI1 (SPI mode, polling). Reads and single-block writes; no multi-block commands, no write cache.
 * Not thread-safe; use from one thread (the sd thread).
 */
#ifndef SD_SPI_H
#define SD_SPI_H

#include <stdint.h>

#define SD_SECTOR_SIZE          512U

#define SD_CARD_NONE            0
#define SD_CARD_V1_SDSC         1
#define SD_CARD_V2_SDSC         2
#define SD_CARD_SDHC            3   /* SDHC / SDXC, block addressing */

/* sd_spi_init() failure codes (negative); sd_spi_detail() holds the R1 / token / HAL status. */
#define SD_ERR_SPI             (-1)
#define SD_ERR_CMD0            (-2)
#define SD_ERR_CMD8            (-3)
#define SD_ERR_ACMD41          (-4)
#define SD_ERR_CMD58           (-5)
#define SD_ERR_CMD16           (-6)
#define SD_ERR_CSD             (-7)
#define SD_ERR_READ            (-8)
#define SD_ERR_RANGE           (-9)
#define SD_ERR_WRITE          (-10)     /* CMD24 rejected or data response not 'accepted' */
#define SD_ERR_WRITE_BUSY     (-11)     /* card stayed busy after the block */

/*
 * Identify the card. SPI1 starts at kernel/256 (390 kHz at 100 MHz) for identification, then switches to
 * kernel/8 (12.5 MHz) by re-initialising SPI1 with a new BaudRatePrescaler (SPI_CFG1.MBR can only change while
 * the peripheral is disabled). Returns 0 or a negative SD_ERR_*.
 */
int sd_spi_init(void);

/* Read count 512-byte sectors starting at sector (CMD17 per sector). 0 on success or negative SD_ERR_*. */
int sd_spi_read(uint32_t sector, uint8_t *buf, uint32_t count);

/*
 * Write count 512-byte sectors starting at sector (CMD24 per sector, waits for the card to finish each).
 * On failure sd_spi_detail() = (CMD13 second status byte << 16) | (CMD13 R1 << 8) | (R1 or data response).
 */
int sd_spi_write(uint32_t sector, const uint8_t *buf, uint32_t count);

uint32_t sd_spi_sector_count(void);
uint32_t sd_spi_ocr(void);
int sd_spi_card_type(void);
uint32_t sd_spi_clock_hz(void);     /* current SCK */
int sd_spi_last_error(void);        /* last SD_ERR_* returned (0 = none) */
uint32_t sd_spi_detail(void);       /* R1 / data token / HAL status at the last failure */

#endif /* SD_SPI_H */
