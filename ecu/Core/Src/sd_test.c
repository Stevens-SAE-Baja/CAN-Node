/*
 * SD card bring-up test (see sd_test.h). The only thing written to the card is /hi_gabe.txt; it is
 * deleted and recreated on every boot, so repeated runs leave the same 8-byte file.
 */
#include "sd_test.h"
#include "fx_sd_driver.h"
#include "sd_spi.h"
#include "tx_api.h"

#define SD_THREAD_STACK_SIZE    4096U
#define SD_THREAD_PRIORITY      14U
#define SD_MEDIA_BUF_SIZE       2048U

#define TEST_FILE_NAME          "hi_gabe.txt"
#define TEST_FILE_TEXT          "from ecu"      /* exactly 8 bytes, no newline */
#define TEST_FILE_LEN           8U

#define MS_TO_TICKS(ms)  ((ULONG)(((ms) * TX_TIMER_TICKS_PER_SECOND) / 1000UL))

volatile struct sd_status g_sd_status = { .magic = SD_STATUS_MAGIC };
char g_sd_listing[SD_LISTING_SIZE];

static TX_THREAD sd_thread;
static ULONG sd_thread_stack[SD_THREAD_STACK_SIZE / sizeof(ULONG)];

static FX_MEDIA sd_media;
static uint8_t sd_media_buf[SD_MEDIA_BUF_SIZE] __attribute__((aligned(512)));

static uint32_t list_len;
static int list_full;

/* Append s to g_sd_listing; when it does not fit, end the listing with "...\n" and stop appending. */
static void list_add(const char *s)
{
    uint32_t n = 0;

    while (s[n] != '\0') {
        n++;
    }
    if (list_full) {
        return;
    }
    if (list_len + n + 4U > SD_LISTING_SIZE) {      /* keep room for "...\n" and NUL */
        g_sd_listing[list_len++] = '.';
        g_sd_listing[list_len++] = '.';
        g_sd_listing[list_len++] = '.';
        g_sd_listing[list_len++] = '\n';
        g_sd_listing[list_len] = '\0';
        list_full = 1;
        return;
    }
    for (uint32_t i = 0; i < n; i++) {
        g_sd_listing[list_len++] = s[i];
    }
    g_sd_listing[list_len] = '\0';
}

static void list_add_u32(uint32_t v)
{
    char tmp[11];
    uint32_t i = sizeof(tmp) - 1U;

    tmp[i] = '\0';
    do {
        tmp[--i] = (char)('0' + (v % 10U));
        v /= 10U;
    } while (v != 0U);
    list_add(&tmp[i]);
}

static int fail(enum sd_step step, uint32_t detail)
{
    g_sd_status.step = (uint32_t)step;
    g_sd_status.result = (uint32_t)(-(int)step);
    g_sd_status.detail = detail;
    g_sd_status.boot_error = fx_sd_driver_boot_error();
    g_sd_status.sd_error = (uint32_t)sd_spi_last_error();
    g_sd_status.partition_lba = fx_sd_driver_partition_start();
    if (fx_sd_driver_boot_error() == FX_SD_BOOT_EXFAT) {
        g_sd_status.fs_type = 0xEF;
    }
    return -1;
}

/* Replace /hi_gabe.txt with "from ecu". Returns the FileX status of the first failing call. */
static UINT write_test_file(void)
{
    FX_FILE f;
    UINT st;

    st = fx_file_delete(&sd_media, TEST_FILE_NAME);
    if (st != FX_SUCCESS && st != FX_NOT_FOUND) {
        return st;
    }
    st = fx_file_create(&sd_media, TEST_FILE_NAME);
    if (st != FX_SUCCESS) {
        return st;
    }
    st = fx_file_open(&sd_media, &f, TEST_FILE_NAME, FX_OPEN_FOR_WRITE);
    if (st != FX_SUCCESS) {
        return st;
    }
    st = fx_file_write(&f, TEST_FILE_TEXT, TEST_FILE_LEN);
    if (st != FX_SUCCESS) {
        (void)fx_file_close(&f);
        return st;
    }
    st = fx_file_close(&f);
    if (st != FX_SUCCESS) {
        return st;
    }
    return fx_media_flush(&sd_media);
}

/* Read /hi_gabe.txt back; sets verify_len / verify_ok. */
static UINT verify_test_file(void)
{
    FX_FILE f;
    char buf[32];
    ULONG got = 0;
    UINT st;

    st = fx_file_open(&sd_media, &f, TEST_FILE_NAME, FX_OPEN_FOR_READ);
    if (st != FX_SUCCESS) {
        return st;
    }
    st = fx_file_read(&f, buf, sizeof(buf), &got);
    (void)fx_file_close(&f);
    g_sd_status.verify_len = got;
    if (st != FX_SUCCESS && st != FX_END_OF_FILE) {
        return st;
    }
    g_sd_status.verify_ok = (got == TEST_FILE_LEN) ? 1U : 0U;
    for (uint32_t i = 0; got == TEST_FILE_LEN && i < TEST_FILE_LEN; i++) {
        if (buf[i] != TEST_FILE_TEXT[i]) {
            g_sd_status.verify_ok = 0;
        }
    }
    return FX_SUCCESS;
}

static int probe(void)
{
    CHAR label[16] = "";
    CHAR name[FX_MAX_LONG_NAME_LEN + 1];
    UINT attr, y, mo, d, h, mi, sec, st;
    ULONG size;
    ULONG64 avail = 0;

    g_sd_status.step = SD_STEP_CARD_INIT;
    if (sd_spi_init() != 0) {
        return fail(SD_STEP_CARD_INIT, sd_spi_detail());
    }
    g_sd_status.card_type = (uint32_t)sd_spi_card_type();
    g_sd_status.ocr = sd_spi_ocr();
    g_sd_status.sector_count = sd_spi_sector_count();
    g_sd_status.spi_hz = sd_spi_clock_hz();

    g_sd_status.step = SD_STEP_MEDIA_OPEN;
    st = fx_media_open(&sd_media, "SD", fx_sd_driver, NULL, sd_media_buf, sizeof(sd_media_buf));
    if (st != FX_SUCCESS) {
        return fail(SD_STEP_MEDIA_OPEN, st);
    }
    g_sd_status.partition_lba = fx_sd_driver_partition_start();
    g_sd_status.boot_error = fx_sd_driver_boot_error();
    if (sd_media.fx_media_32_bit_FAT != 0U) {
        g_sd_status.fs_type = 32;
    } else if (sd_media.fx_media_12_bit_FAT != 0U) {
        g_sd_status.fs_type = 12;
    } else {
        g_sd_status.fs_type = 16;
    }

    g_sd_status.step = SD_STEP_VOLUME;
    st = fx_media_volume_get(&sd_media, label, FX_DIRECTORY_SECTOR);
    if (st != FX_SUCCESS) {
        label[0] = '\0';
        st = fx_media_volume_get(&sd_media, label, FX_BOOT_SECTOR);
        if (st != FX_SUCCESS) {
            label[0] = '\0';
        }
    }
    list_add("VOL ");
    list_add(label);
    list_add("\n");

    g_sd_status.step = SD_STEP_LIST;
    st = fx_directory_first_full_entry_find(&sd_media, name, &attr, &size, &y, &mo, &d, &h, &mi, &sec);
    while (st == FX_SUCCESS) {
        const int dot = (name[0] == '.' && (name[1] == '\0' || (name[1] == '.' && name[2] == '\0')));

        if (!dot && (attr & FX_VOLUME) == 0U) {
            list_add((attr & FX_DIRECTORY) != 0U ? "D " : "F ");
            list_add_u32((uint32_t)size);
            list_add(" ");
            list_add(name);
            list_add("\n");
            g_sd_status.entry_count++;
        }
        st = fx_directory_next_full_entry_find(&sd_media, name, &attr, &size, &y, &mo, &d, &h, &mi, &sec);
    }
    g_sd_status.listing_len = list_len;
    if (st != FX_NO_MORE_ENTRIES) {
        (void)fx_media_close(&sd_media);
        return fail(SD_STEP_LIST, st);
    }

    g_sd_status.step = SD_STEP_SPACE;
    st = fx_media_extended_space_available(&sd_media, &avail);
    if (st != FX_SUCCESS) {
        (void)fx_media_close(&sd_media);
        return fail(SD_STEP_SPACE, st);
    }
    g_sd_status.bytes_free_lo = (uint32_t)avail;
    g_sd_status.bytes_free_hi = (uint32_t)(avail >> 32);

    g_sd_status.step = SD_STEP_WRITE;
    st = write_test_file();
    g_sd_status.write_status = st;
    if (st != FX_SUCCESS) {
        (void)fx_media_close(&sd_media);
        return fail(SD_STEP_WRITE, st);
    }

    g_sd_status.step = SD_STEP_VERIFY;
    st = verify_test_file();
    if (st != FX_SUCCESS || g_sd_status.verify_ok == 0U) {
        (void)fx_media_close(&sd_media);
        return fail(SD_STEP_VERIFY, st);
    }

    g_sd_status.step = SD_STEP_CLOSE;
    st = fx_media_close(&sd_media);
    if (st != FX_SUCCESS) {
        return fail(SD_STEP_CLOSE, st);
    }
    g_sd_status.step = SD_STEP_DONE;
    return 0;
}

static void sd_thread_entry(ULONG arg)
{
    (void)arg;

    (void)probe();      /* result is left in g_sd_status / g_sd_listing */
    for (;;) {
        tx_thread_sleep(MS_TO_TICKS(1000));
    }
}

void sd_test_create(void)
{
    fx_system_initialize();
    if (tx_thread_create(&sd_thread, "sd", sd_thread_entry, 0,
                         sd_thread_stack, sizeof(sd_thread_stack),
                         SD_THREAD_PRIORITY, SD_THREAD_PRIORITY,
                         TX_NO_TIME_SLICE, TX_AUTO_START) != TX_SUCCESS) {
        Error_Handler();
    }
}
