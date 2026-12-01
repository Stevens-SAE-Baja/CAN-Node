/*
 * MM6108 firmware store reader, see mm_fw_store.h for the flash layout.
 */
#include <string.h>

#include "mm_fw_store.h"
#include "mm_log.h"

#define MM_FW_BOUNCE_LEN 64U   /* morselib's fixed-size struct reads are <= 4 bytes (firmware_mbin.c, static asserts) */

struct store_hdr {
    uint32_t magic, version, index, payload_len, total_len, crc, reserved[2];
};

static struct {
    bool valid;
    uint32_t total;
    uint32_t len0;               /* bytes in half 0 */
    const uint8_t *payload[2];   /* payload of half 0 / half 1 */
} s_store;

/* Loading is single-threaded (one radio boot at a time), so one static bounce buffer is enough. */
static uint8_t s_bounce[MM_FW_BOUNCE_LEN];

static uint32_t crc32_update(uint32_t crc, const uint8_t *p, uint32_t n)
{
    static const uint32_t tab[16] = {
        0x00000000, 0x1DB71064, 0x3B6E20C8, 0x26D930AC, 0x76DC4190, 0x6B6B51F4, 0x4DB26158, 0x5005713C,
        0xEDB88320, 0xF00F9344, 0xD6D6A3E8, 0xCB61B38C, 0x9B64C2B0, 0x86D3D2D4, 0xA00AE278, 0xBDBDF21C,
    };
    while (n--) {
        crc ^= *p++;
        crc = (crc >> 4) ^ tab[crc & 15];
        crc = (crc >> 4) ^ tab[crc & 15];
    }
    return crc;
}

bool mm_fw_store_validate(void)
{
    static const char hint[] = "MM6108 firmware store missing/corrupt: flash it with the flash_mmfw target";
    const struct store_hdr *h[2];
    const struct store_hdr *half[2] = { NULL, NULL };

    s_store.valid = false;
    h[0] = (const struct store_hdr *)MM_FW_STORE_MAP(MM_FW_STORE_ADDR_A);
    h[1] = (const struct store_hdr *)MM_FW_STORE_MAP(MM_FW_STORE_ADDR_B);
    for (int i = 0; i < 2; i++) {
        if (h[i]->magic != MM_FW_STORE_MAGIC || h[i]->version != MM_FW_STORE_VERSION || h[i]->index > 1 ||
            h[i]->payload_len > MM_FW_STORE_MAX_PAYLOAD) {
            mm_log_printf("%s (bad header at 0x%08lx: magic 0x%08lx, version %lu)\n", hint,
                          i ? MM_FW_STORE_ADDR_B : MM_FW_STORE_ADDR_A, (unsigned long)h[i]->magic,
                          (unsigned long)h[i]->version);
            return false;
        }
        half[h[i]->index] = h[i];
    }
    if (half[0] == NULL || half[1] == NULL) {
        mm_log_printf("%s (both regions have the same half index)\n", hint);
        return false;
    }
    uint32_t total = half[0]->total_len, crc = half[0]->crc;
    if (half[1]->total_len != total || half[1]->crc != crc ||
        half[0]->payload_len + half[1]->payload_len != total || total == 0) {
        mm_log_printf("%s (inconsistent headers)\n", hint);
        return false;
    }
    const uint8_t *p0 = (const uint8_t *)half[0] + MM_FW_STORE_HDR_SIZE;
    const uint8_t *p1 = (const uint8_t *)half[1] + MM_FW_STORE_HDR_SIZE;
    uint32_t c = crc32_update(0xFFFFFFFFUL, p0, half[0]->payload_len);
    c = ~crc32_update(c, p1, half[1]->payload_len);
    if (c != crc) {
        mm_log_printf("%s (CRC 0x%08lx, expected 0x%08lx)\n", hint, (unsigned long)c, (unsigned long)crc);
        return false;
    }
    s_store.total = total;
    s_store.len0 = half[0]->payload_len;
    s_store.payload[0] = p0;
    s_store.payload[1] = p1;
    s_store.valid = true;
    return true;
}

void mm_fw_store_read(uint32_t offset, uint32_t requested_len, struct mmhal_robuf *robuf)
{
    robuf->buf = NULL;
    robuf->len = 0;
    robuf->free_arg = NULL;
    robuf->free_cb = NULL;

    if ((offset == 0 || !s_store.valid) && !mm_fw_store_validate()) {
        return;
    }
    if (offset >= s_store.total) {
        mm_log_printf("Attempt to read off the end of the firmware file\n");
        return;
    }

    uint32_t n = s_store.total - offset;
    if (n > requested_len) {
        n = requested_len;
    }

    if (offset >= s_store.len0) {
        robuf->buf = s_store.payload[1] + (offset - s_store.len0);
        robuf->len = n;
        return;
    }
    uint32_t in0 = s_store.len0 - offset;   /* bytes left in half 0 */
    if (n <= in0) {
        robuf->buf = s_store.payload[0] + offset;
        robuf->len = n;
    } else if (in0 >= MM_FW_BOUNCE_LEN) {
        /* Straddles the boundary: only bulk data reads (which loop on short reads) get here. */
        robuf->buf = s_store.payload[0] + offset;
        robuf->len = in0;
    } else {
        /* Small fixed-size reads cast the buffer and expect the full length: copy across the boundary. */
        uint32_t m = (n < MM_FW_BOUNCE_LEN) ? n : MM_FW_BOUNCE_LEN;
        memcpy(s_bounce, s_store.payload[0] + offset, in0);
        memcpy(s_bounce + in0, s_store.payload[1], m - in0);
        robuf->buf = s_bounce;
        robuf->len = m;
    }
}
