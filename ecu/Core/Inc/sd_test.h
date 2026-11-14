/*
 * SD card bring-up test: mounts the card through FileX, lists the root directory into g_sd_listing and writes
 * /hi_gabe.txt ("from ecu") then reads it back; progress and results are in g_sd_status. Both are meant to be read over SWD.
 */
#ifndef SD_TEST_H
#define SD_TEST_H

#include "main.h"

#define SD_STATUS_MAGIC    0x5DCA0001UL
#define SD_LISTING_SIZE    2048U

enum sd_step {
    SD_STEP_NONE = 0,
    SD_STEP_CARD_INIT,
    SD_STEP_MEDIA_OPEN,
    SD_STEP_VOLUME,
    SD_STEP_LIST,
    SD_STEP_SPACE,
    SD_STEP_WRITE,
    SD_STEP_VERIFY,
    SD_STEP_CLOSE,
    SD_STEP_DONE,
};

/* All fields uint32_t; negative results appear as two's complement. */
struct sd_status {
    uint32_t magic;
    uint32_t step;          /* last step reached (enum sd_step) */
    uint32_t result;        /* 0 ok, else -(step that failed) */
    uint32_t detail;        /* FileX status or sd_spi_detail() at the failing step */
    uint32_t card_type;     /* 1 v1 SDSC, 2 v2 SDSC, 3 SDHC/SDXC */
    uint32_t ocr;
    uint32_t sector_count;
    uint32_t partition_lba; /* start of the FAT volume (0 = superfloppy) */
    uint32_t fs_type;       /* 12 / 16 / 32 from FX_MEDIA fx_media_12_bit_FAT / fx_media_32_bit_FAT; 0xEF = exFAT seen */
    uint32_t entry_count;   /* root entries listed (files + directories, no . / ..) */
    uint32_t bytes_free_lo; /* fx_media_extended_space_available, low/high 32 bits */
    uint32_t bytes_free_hi;
    uint32_t listing_len;   /* strlen(g_sd_listing) */
    uint32_t spi_hz;
    uint32_t boot_error;    /* FX_SD_BOOT_* from the media driver (appended) */
    uint32_t sd_error;      /* raw SD_ERR_* of the last failing sd_spi_init/sd_spi_read (0x3C) */
    uint32_t write_status;  /* FileX status of the first failing call in WRITE, 0 ok (0x40) */
    uint32_t verify_len;    /* bytes read back from the file (0x44) */
    uint32_t verify_ok;     /* 1 if the file read back as exactly "from ecu" (0x48) */
};

extern volatile struct sd_status g_sd_status;
extern char g_sd_listing[SD_LISTING_SIZE];

/* Call from tx_application_define(); also initialises FileX. */
void sd_test_create(void);

#endif /* SD_TEST_H */
