/*
 * FileX media driver on top of sd_spi (SPI-mode SD card). Read/write; FLUSH is a no-op because sd_spi
 * has no write cache (each write returns only after the card has finished programming).
 */
#ifndef FX_SD_DRIVER_H
#define FX_SD_DRIVER_H

#include "fx_api.h"
#include <stdint.h>

/* Why the boot-record lookup failed (fx_sd_driver_boot_error()); 0 = none. */
#define FX_SD_BOOT_OK            0U
#define FX_SD_BOOT_READ_FAIL     1U     /* sd_spi_read failed */
#define FX_SD_BOOT_GPT           2U     /* GPT protective MBR (type 0xEE): not handled, not guessed */
#define FX_SD_BOOT_NO_PARTITION  3U     /* no boot record and no usable first MBR partition */
#define FX_SD_BOOT_EXFAT         4U     /* volume is exFAT: this FileX tree has no exFAT support */

VOID fx_sd_driver(FX_MEDIA *media_ptr);

/* Start sector of the volume found by the last FX_DRIVER_BOOT_READ (0 = superfloppy). */
uint32_t fx_sd_driver_partition_start(void);
uint32_t fx_sd_driver_boot_error(void);

#endif /* FX_SD_DRIVER_H */
