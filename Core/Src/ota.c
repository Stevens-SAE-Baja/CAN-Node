/*
 * CAN OTA firmware update: protocol state machine + boot/rollback state. See ota.h and the protocol description in
 * common/Inc/can_proto.h. Pure logic: all hardware goes through ota_hw.h (target: ota_port.c).
 */
#include "ota.h"
#include "ota_hw.h"
#include <string.h>

#define RAM_BASE            0x20000000UL
#define RAM_END             0x20008000UL            /* 32 KB */
#define FLASH_RUN_BASE      0x08000000UL

#define SEND_RETRIES        50U                     /* x 1 tick */

enum { S_IDLE = 0, S_RECEIVING = 1, S_COMPLETE = 2 };

struct ota_stats g_ota_stats;

static struct {
    uint32_t node;
    uint32_t state;
    uint32_t size;                  /* image size from BEGIN */
    uint32_t crc;                   /* image CRC from BEGIN */
    uint32_t next_off;              /* image bytes programmed so far */
    uint32_t last_act_ms;
    uint32_t blk_active;
    uint32_t blk_off, blk_len, blk_crc, blk_got, blk_last_ms;
    uint32_t run_crc, run_size, run_valid;
    uint8_t  buf[CAN_OTA_BLOCK_SIZE];
} s;

/* ---- CRC-32 (zlib), 16 entry nibble table ---- */

uint32_t ota_crc32(uint32_t crc, const void *buf, uint32_t len)
{
    static const uint32_t tbl[16] = {
        0x00000000U, 0x1DB71064U, 0x3B6E20C8U, 0x26D930ACU, 0x76DC4190U, 0x6B6B51F4U, 0x4DB26158U, 0x5005713CU,
        0xEDB88320U, 0xF00F9344U, 0xD6D6A3E8U, 0xCB61B38CU, 0x9B64C2B0U, 0x86D3D2D4U, 0xA00AE278U, 0xBDBDF21CU
    };
    const uint8_t *p = (const uint8_t *)buf;
    uint32_t c = ~crc;

    while (len--) {
        c ^= *p++;
        c = (c >> 4) ^ tbl[c & 0xFU];
        c = (c >> 4) ^ tbl[c & 0xFU];
    }
    return ~c;
}

/* ---- boot state ---- */

uint32_t ota_boot_word(uint32_t state, uint32_t trial_swap, uint32_t count)
{
    return ((uint32_t)OTA_BOOT_MAGIC << 16) | ((trial_swap & 1U) << 11) | ((state & 7U) << 8) | (count & 0xFFU);
}

static uint32_t word_state(uint32_t w)
{
    if ((w >> 16) != OTA_BOOT_MAGIC) {
        return CAN_OTA_BOOT_CONFIRMED;
    }
    uint32_t st = (w >> 8) & 7U;

    return (st == CAN_OTA_BOOT_TRIAL || st == CAN_OTA_BOOT_ROLLED_BACK) ? st : CAN_OTA_BOOT_CONFIRMED;
}

/*
 * Decide what to do at boot from the stored word and the SWAP_BANK value in effect. TRIAL: count this boot; more
 * than CAN_OTA_TRIAL_MAX_BOOTS boots without confirmation = roll back (swap back, state ROLLED_BACK). A TRIAL word
 * whose recorded swap value differs from the one in effect means the commit was interrupted before the option byte
 * took effect (we are still on the old image): treat as CONFIRMED instead of "rolling back" onto the new one.
 */
int ota_boot_decide(uint32_t word, int cur_swap, uint32_t *new_word)
{
    *new_word = word;
    if (word_state(word) != CAN_OTA_BOOT_TRIAL) {
        return OTA_BOOT_NORMAL;
    }
    if ((int)((word >> 11) & 1U) != (cur_swap ? 1 : 0)) {
        *new_word = ota_boot_word(CAN_OTA_BOOT_CONFIRMED, 0, 0);
        return OTA_BOOT_NORMAL;
    }
    uint32_t count = (word & 0xFFU) + 1U;

    if (count > 0xFFU) {
        count = 0xFFU;
    }
    if (count > CAN_OTA_TRIAL_MAX_BOOTS) {
        *new_word = ota_boot_word(CAN_OTA_BOOT_ROLLED_BACK, 0, count);
        return OTA_BOOT_ROLLBACK;
    }
    *new_word = ota_boot_word(CAN_OTA_BOOT_TRIAL, (uint32_t)(cur_swap ? 1 : 0), count);
    return OTA_BOOT_NORMAL;
}

void ota_boot_check(void)
{
    uint32_t w = ota_hw_bkp_get();
    uint32_t nw;
    int swap = ota_hw_get_swap();
    int act = ota_boot_decide(w, swap, &nw);

    if (act == OTA_BOOT_ROLLBACK) {
        if (ota_hw_set_swap(!swap) == 0) {
            ota_hw_bkp_set(nw);
            ota_hw_reset();
            return;
        }
        /* Could not swap back: keep counting, retry on the next boot (the watchdog resets a hung image). */
        nw = ota_boot_word(CAN_OTA_BOOT_TRIAL, (uint32_t)(swap ? 1 : 0), CAN_OTA_TRIAL_MAX_BOOTS);
    }
    if (nw != w) {
        ota_hw_bkp_set(nw);
    }
}

uint32_t ota_boot_state(void)
{
    return word_state(ota_hw_bkp_get());
}

uint32_t ota_boot_trial_count(void)
{
    uint32_t w = ota_hw_bkp_get();

    return (word_state(w) == CAN_OTA_BOOT_TRIAL) ? (w & 0xFFU) : 0U;
}

void ota_boot_confirm(void)
{
    if (ota_boot_state() == CAN_OTA_BOOT_TRIAL) {
        ota_hw_bkp_set(ota_boot_word(CAN_OTA_BOOT_CONFIRMED, 0, 0));
    }
}

/* ---- protocol ---- */

void ota_init(uint32_t node_id)
{
    memset(&s, 0, sizeof(s));
    s.node = node_id & 0xFU;
}

int ota_session_open(void)
{
    return s.state != S_IDLE;
}

static void send_reply(uint32_t op, uint32_t status, const uint8_t extra[6])
{
    uint8_t d[8] = { (uint8_t)op, (uint8_t)status, 0, 0, 0, 0, 0, 0 };

    if (extra != 0) {
        memcpy(&d[2], extra, 6);
    }
    for (uint32_t i = 0; i < SEND_RETRIES; i++) {
        if (ota_hw_can_send(can_ota_reply_id(s.node), d) == 0) {
            return;
        }
        ota_hw_yield();
    }
}

static void reply_status(uint32_t op, uint32_t status)
{
    send_reply(op, status, 0);
}

static void drop_session(void)
{
    s.state = S_IDLE;
    s.blk_active = 0;
}

static void do_begin(const uint8_t *d)
{
    uint32_t size = can_proto_get_u24le(&d[1]);
    uint32_t crc = can_proto_get_u32le(&d[4]);
    uint32_t sectors;
    uint8_t ex[6] = { 0 };

    drop_session();
    if (size < CAN_OTA_IMAGE_MIN || size > CAN_OTA_IMAGE_MAX) {
        reply_status(CAN_OTA_OP_BEGIN, CAN_OTA_ST_BAD_ARG);
        return;
    }
    /* In TRIAL the inactive bank holds the rollback image; never destroy it. */
    if (ota_boot_state() == CAN_OTA_BOOT_TRIAL || !ota_hw_exec_below_inactive()) {
        reply_status(CAN_OTA_OP_BEGIN, CAN_OTA_ST_BAD_STATE);
        return;
    }
    sectors = (size + OTA_HW_SECTOR_SIZE - 1U) / OTA_HW_SECTOR_SIZE;
    for (uint32_t i = 0; i < sectors; i++) {
        if (ota_hw_erase_sector(i) != 0) {
            reply_status(CAN_OTA_OP_BEGIN, CAN_OTA_ST_ERASE_FAIL);
            return;
        }
        ota_hw_yield();
    }
    const uint8_t *inact = ota_hw_inactive_base();

    for (uint32_t i = 0; i < sectors * OTA_HW_SECTOR_SIZE; i++) {
        if (inact[i] != 0xFFU) {
            reply_status(CAN_OTA_OP_BEGIN, CAN_OTA_ST_ERASE_FAIL);
            return;
        }
    }
    s.state = S_RECEIVING;
    s.size = size;
    s.crc = crc;
    s.next_off = 0;
    can_proto_put_u24le(&ex[0], size);
    ex[3] = (uint8_t)sectors;
    send_reply(CAN_OTA_OP_BEGIN, CAN_OTA_ST_OK, ex);
}

static void block_reply(uint32_t status, uint32_t off)
{
    uint8_t ex[6];

    can_proto_put_u24le(&ex[0], off);
    can_proto_put_u24le(&ex[3], s.next_off);
    send_reply(CAN_OTA_OP_BLOCK, status, ex);
}

static void do_block_header(const uint8_t *d)
{
    uint32_t off = can_proto_get_u24le(&d[1]);

    s.blk_active = 0;
    if (s.state == S_IDLE) {
        block_reply(CAN_OTA_ST_BAD_STATE, off);
        return;
    }
    if ((off % CAN_OTA_BLOCK_SIZE) != 0U || off >= s.size || off > s.next_off) {
        block_reply(CAN_OTA_ST_BAD_ARG, off);
        return;
    }
    s.blk_off = off;
    s.blk_len = ((s.size - off) < CAN_OTA_BLOCK_SIZE) ? (s.size - off) : CAN_OTA_BLOCK_SIZE;
    s.blk_crc = can_proto_get_u32le(&d[4]);
    s.blk_got = 0;
    s.blk_last_ms = ota_hw_now_ms();
    s.blk_active = 1;
}

static void block_complete(void)
{
    const uint8_t *inact = ota_hw_inactive_base();
    uint32_t off = s.blk_off, len = s.blk_len;
    uint32_t padded = (len + OTA_HW_QW_SIZE - 1U) & ~(OTA_HW_QW_SIZE - 1U);

    s.blk_active = 0;
    if (ota_crc32(0, s.buf, len) != s.blk_crc) {
        g_ota_stats.crc_fail++;
        block_reply(CAN_OTA_ST_CRC_FAIL, off);
        return;
    }
    if (off < s.next_off) {
        /* Already programmed: OK only if it is the same data (lost ACK); quad-words are never reprogrammed. */
        if (ota_crc32(0, &inact[off], len) == s.blk_crc) {
            g_ota_stats.blocks_dup++;
            block_reply(CAN_OTA_ST_OK, off);
        } else {
            block_reply(CAN_OTA_ST_BAD_ARG, off);
        }
        return;
    }
    memset(&s.buf[len], 0xFF, padded - len);
    if (ota_hw_program(off, s.buf, padded) != 0 || memcmp(&inact[off], s.buf, len) != 0) {
        drop_session();
        block_reply(CAN_OTA_ST_PROG_FAIL, off);
        return;
    }
    s.next_off = off + len;
    if (s.next_off >= s.size) {
        s.state = S_COMPLETE;
    }
    g_ota_stats.blocks_ok++;
    block_reply(CAN_OTA_ST_OK, off);
}

static void do_data(const uint8_t *d)
{
    uint32_t n;

    if (!s.blk_active) {
        return;
    }
    n = s.blk_len - s.blk_got;
    if (n > 8U) {
        n = 8U;
    }
    memcpy(&s.buf[s.blk_got], d, n);
    s.blk_got += n;
    s.blk_last_ms = ota_hw_now_ms();
    if (s.blk_got >= s.blk_len) {
        block_complete();
    }
}

static int vector_table_ok(const uint8_t *img, uint32_t size)
{
    uint32_t sp = can_proto_get_u32le(&img[0]);
    uint32_t rst = can_proto_get_u32le(&img[4]);

    if (sp <= RAM_BASE || sp > RAM_END || (sp & 3U) != 0U) {
        return 0;
    }
    if ((rst & 1U) == 0U || (rst & ~1UL) < FLASH_RUN_BASE || (rst & ~1UL) >= FLASH_RUN_BASE + size) {
        return 0;
    }
    return 1;
}

static void do_commit(void)
{
    uint8_t ex[6] = { 0 };
    const uint8_t *inact = ota_hw_inactive_base();
    uint32_t old_word, size = s.size;
    int swap, target;

    if (s.state != S_COMPLETE) {
        reply_status(CAN_OTA_OP_COMMIT, CAN_OTA_ST_BAD_STATE);
        return;
    }
    if (ota_crc32(0, inact, size) != s.crc) {
        drop_session();
        reply_status(CAN_OTA_OP_COMMIT, CAN_OTA_ST_CRC_FAIL);
        return;
    }
    if (!vector_table_ok(inact, size)) {
        drop_session();
        reply_status(CAN_OTA_OP_COMMIT, CAN_OTA_ST_IMAGE_INVALID);
        return;
    }
    /* TRIAL word first (it records the swap value the new image will run with), then the option byte. If the
     * option byte write fails we restore the old word and keep running this image. */
    old_word = ota_hw_bkp_get();
    swap = ota_hw_get_swap();
    target = !swap;
    ota_hw_bkp_set(ota_boot_word(CAN_OTA_BOOT_TRIAL, (uint32_t)target, 0));
    if (ota_hw_set_swap(target) != 0) {
        ota_hw_bkp_set(old_word);
        drop_session();
        reply_status(CAN_OTA_OP_COMMIT, CAN_OTA_ST_PROG_FAIL);
        return;
    }
    can_proto_put_u24le(&ex[0], size);
    drop_session();
    send_reply(CAN_OTA_OP_COMMIT, CAN_OTA_ST_OK, ex);
    g_ota_stats.updates++;
    ota_hw_tx_flush();
    ota_hw_reset();
}

static void do_query(const uint8_t *d)
{
    uint8_t ex[6] = { 0 };
    uint32_t page = d[1];

    if (page > 1U) {
        reply_status(CAN_OTA_OP_QUERY, CAN_OTA_ST_BAD_ARG);
        return;
    }
    if (!s.run_valid) {
        s.run_size = ota_hw_running_size();
        s.run_crc = ota_crc32(0, ota_hw_running_base(), s.run_size);
        s.run_valid = 1;
    }
    ex[0] = (uint8_t)page;
    if (page == 0U) {
        ex[1] = (uint8_t)((ota_hw_get_swap() ? CAN_OTA_QF_SWAP_BANK : 0U) |
                          (ota_boot_state() << CAN_OTA_QF_BOOT_SHIFT) |
                          (s.state != S_IDLE ? CAN_OTA_QF_SESSION : 0U));
        can_proto_put_u32le(&ex[2], s.run_crc);
    } else {
        ex[1] = (uint8_t)CAN_OTA_PROTO_VER;
        ex[2] = (uint8_t)ota_boot_trial_count();
        can_proto_put_u24le(&ex[3], s.run_size);
    }
    send_reply(CAN_OTA_OP_QUERY, CAN_OTA_ST_OK, ex);
}

void ota_on_frame(uint32_t id, uint32_t dlc, const uint8_t *d)
{
    uint32_t now = ota_hw_now_ms();

    if (id == can_ota_data_id(s.node)) {
        g_ota_stats.data_rx++;
        s.last_act_ms = now;
        if (dlc == CAN_OTA_DLC) {
            do_data(d);
        }
        return;
    }
    if (id != can_ota_cmd_id(s.node)) {
        return;
    }
    g_ota_stats.cmd_rx++;
    s.last_act_ms = now;
    if (dlc != CAN_OTA_DLC) {
        reply_status(dlc > 0U ? d[0] : 0U, CAN_OTA_ST_BAD_ARG);
        return;
    }
    switch (d[0]) {
    case CAN_OTA_OP_BEGIN:
        do_begin(d);
        break;
    case CAN_OTA_OP_BLOCK:
        do_block_header(d);
        break;
    case CAN_OTA_OP_COMMIT:
        do_commit();
        break;
    case CAN_OTA_OP_ABORT:
        drop_session();
        reply_status(CAN_OTA_OP_ABORT, CAN_OTA_ST_OK);
        break;
    case CAN_OTA_OP_QUERY:
        do_query(d);
        break;
    default:
        reply_status(d[0], CAN_OTA_ST_BAD_OP);
        break;
    }
}

void ota_poll(void)
{
    uint32_t now = ota_hw_now_ms();

    if (s.state != S_IDLE && (now - s.last_act_ms) >= CAN_OTA_SESSION_TIMEOUT_MS) {
        drop_session();
        g_ota_stats.timeouts++;
    }
    if (s.blk_active && (now - s.blk_last_ms) >= CAN_OTA_BLOCK_TIMEOUT_MS) {
        s.blk_active = 0;
        g_ota_stats.timeouts++;
    }
}
