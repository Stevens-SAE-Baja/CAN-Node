/*
 * FileX media driver on top of sd_spi (see fx_sd_driver.h). Sectors are 512 bytes.
 *
 * Partition offset: FileX's logical sector numbers are relative to the start of the volume and FileX never
 * adds fx_media_hidden_sectors itself, so the driver must. This driver adds the partition start it found in
 * BOOT_READ (stored in partition_start) and NOT fx_media_hidden_sectors, so the offset is applied exactly
 * once; the BPB hidden-sectors field is unreliable (often 0 or CHS-era values on cards formatted by cameras).
 */
#include "fx_sd_driver.h"
#include "sd_spi.h"

/* Defined in FileX (fx_partition_offset_calculate.c) but not declared in any FileX header. */
UINT _fx_partition_offset_calculate(void *partition_sector, UINT partition, ULONG *partition_start,
                                    ULONG *partition_size);

static uint32_t partition_start;
static uint32_t boot_error;
static int card_ready;

uint32_t fx_sd_driver_partition_start(void)
{
    return partition_start;
}

uint32_t fx_sd_driver_boot_error(void)
{
    return boot_error;
}

static int is_exfat(const uint8_t *s)
{
    static const uint8_t sig[8] = { 'E', 'X', 'F', 'A', 'T', ' ', ' ', ' ' };

    for (uint32_t i = 0; i < sizeof(sig); i++) {
        if (s[3U + i] != sig[i]) {
            return 0;
        }
    }
    return 1;
}

/* FAT12/16/32 boot record: jump, 512 bytes/sector, a FAT size, 0x55AA. */
static int is_fat_boot_record(const uint8_t *s)
{
    const int jump = (s[0] == 0xEBU) || (s[0] == 0xE9U);
    const uint32_t bytes_per_sector = (uint32_t)s[11] | ((uint32_t)s[12] << 8);
    const int fat_size = (s[0x16] | s[0x17] | s[0x24] | s[0x25] | s[0x26] | s[0x27]) != 0U;

    return jump && bytes_per_sector == SD_SECTOR_SIZE && fat_size && s[510] == 0x55U && s[511] == 0xAAU;
}

static int has_gpt_entry(const uint8_t *mbr)
{
    for (uint32_t i = 446; i <= 494U; i += 16U) {
        if (mbr[i + 4U] == 0xEEU) {
            return 1;
        }
    }
    return 0;
}

static UINT boot_read(FX_MEDIA *media)
{
    uint8_t *buf = media->fx_media_driver_buffer;
    ULONG start = 0, size = 0;

    boot_error = FX_SD_BOOT_OK;
    partition_start = 0;

    if (sd_spi_read(0, buf, 1) != 0) {
        boot_error = FX_SD_BOOT_READ_FAIL;
        return FX_IO_ERROR;
    }
    if (!is_fat_boot_record(buf) && !is_exfat(buf)) {
        /* Not a boot record: treat sector 0 as an MBR. */
        if (buf[510] == 0x55U && buf[511] == 0xAAU && has_gpt_entry(buf)) {
            boot_error = FX_SD_BOOT_GPT;
            return FX_MEDIA_INVALID;
        }
        if (_fx_partition_offset_calculate(buf, 0, &start, &size) != FX_SUCCESS || start == 0U) {
            boot_error = FX_SD_BOOT_NO_PARTITION;
            return FX_MEDIA_INVALID;
        }
        if (sd_spi_read(start, buf, 1) != 0) {
            boot_error = FX_SD_BOOT_READ_FAIL;
            return FX_IO_ERROR;
        }
        partition_start = start;
    }
    if (is_exfat(buf)) {
        boot_error = FX_SD_BOOT_EXFAT;
        return FX_MEDIA_INVALID;
    }
    return FX_SUCCESS;
}

VOID fx_sd_driver(FX_MEDIA *media_ptr)
{
    switch (media_ptr->fx_media_driver_request) {
    case FX_DRIVER_INIT:
        if (!card_ready) {
            if (sd_spi_init() != 0) {
                media_ptr->fx_media_driver_status = FX_IO_ERROR;
                return;
            }
            card_ready = 1;
        }
        media_ptr->fx_media_driver_write_protect = FX_FALSE;
        media_ptr->fx_media_driver_status = FX_SUCCESS;
        break;

    case FX_DRIVER_UNINIT:
    case FX_DRIVER_FLUSH:
    case FX_DRIVER_ABORT:
    case FX_DRIVER_RELEASE_SECTORS:
        media_ptr->fx_media_driver_status = FX_SUCCESS;
        break;

    case FX_DRIVER_BOOT_READ:
        media_ptr->fx_media_driver_status = boot_read(media_ptr);
        break;

    case FX_DRIVER_READ:
        media_ptr->fx_media_driver_status =
            (sd_spi_read((uint32_t)media_ptr->fx_media_driver_logical_sector + partition_start,
                         media_ptr->fx_media_driver_buffer,
                         media_ptr->fx_media_driver_sectors) == 0) ? FX_SUCCESS : FX_IO_ERROR;
        break;

    case FX_DRIVER_WRITE:
        media_ptr->fx_media_driver_status =
            (sd_spi_write((uint32_t)media_ptr->fx_media_driver_logical_sector + partition_start,
                          media_ptr->fx_media_driver_buffer,
                          media_ptr->fx_media_driver_sectors) == 0) ? FX_SUCCESS : FX_IO_ERROR;
        break;

    case FX_DRIVER_BOOT_WRITE:
        /* The boot sector is the first sector of the volume. */
        media_ptr->fx_media_driver_status =
            (sd_spi_write(partition_start, media_ptr->fx_media_driver_buffer, 1) == 0) ? FX_SUCCESS : FX_IO_ERROR;
        break;

    default:
        media_ptr->fx_media_driver_status = FX_IO_ERROR;
        break;
    }
}
