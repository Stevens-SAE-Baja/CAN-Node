/*
 * ECU -> CAN node update relay (see ota_relay.h for the PC side and the design). Plain C over ota.h / ota_port.h and
 * the ota_relay_port_* hooks, mbedTLS for SHA-256 and the manifest signature (ota_verify_manifest).
 *
 * Contexts (same rules as ota.c):
 *   ota_relay_service()      request context, ota_port_lock() held by the caller: copies a WRITE into a slot, answers.
 *   ota_relay_worker_step()  OTA thread: ONE unit per call (sign check, node pre-check, node BEGIN, one UDP chunk as
 *                            1..4 CAN blocks, verify, COMMIT + reboot wait, a QUERY, a keep-alive). It marks itself
 *                            busy under the lock, does the CAN work without it and publishes under it.
 *   ota_relay_on_frame()     CAN thread: reply frames into a lock free ring read by the OTA thread.
 */
#include "ota.h"
#include "ota_port.h"
#include "ota_relay.h"
#include "can_proto.h"

#include <string.h>

#include "mbedtls/sha256.h"

#define RING_SIZE           16U                 /* node reply frames, power of two */
#define TX_TIMEOUT_MS       100UL
#define QUERY_TIMEOUT_MS    250UL
#define COMMIT_REBOOT_MS    6000UL              /* wait for a heartbeat uptime reset after an unanswered COMMIT */
#define SESSION_BIT_TRIES   2U

enum { PH_SIG, PH_PRE, PH_BEGIN };              /* ERASING */

struct rslot {
    uint8_t  used;                              /* 0 free, 1 queued, 2 being relayed */
    uint32_t offset;
    uint32_t len;
    uint8_t  data[OTA_MAX_WRITE];
};

struct qcache {
    uint8_t  valid, flags, trial, proto;
    uint32_t crc, size, ts;                     /* ts: ota_port_now_ms() at the last page 0 answer */
};

struct ring_item {
    uint8_t node;
    uint8_t d[8];
};

static struct {
    uint8_t  state, error, node_status, node, phase;
    uint8_t  busy, abort_req, verified, node_abort;
    uint8_t  pre_swap, sha_live;
    uint16_t session;
    uint32_t seq_counter;
    uint8_t  manifest[OTA_MANIFEST_LEN];
    uint32_t size, crc;
    uint32_t rx_end;                            /* bytes accepted from the PC (contiguous) */
    uint32_t acked;                             /* bytes the node acknowledged */
    uint32_t crc_acc;                           /* CRC-32 of the acknowledged bytes */
    uint32_t last_act_ms, last_can_ms;
    uint8_t  abort_node_id;
    struct rslot q[OTA_RELAY_SLOTS];
    mbedtls_sha256_context sha;
} R;

static struct qcache qc[CAN_NODE_ID_MAX + 1U];
static volatile uint16_t want_query;            /* bit n: refresh QUERY data of node n */

static struct ring_item ring[RING_SIZE];
static volatile uint8_t ring_head;              /* CAN thread */
static volatile uint8_t ring_tail;              /* OTA thread */

volatile struct ota_relay_status g_ota_relay_status = { .magic = OTA_RELAY_STATUS_MAGIC };

/* ---- helpers ---- */

static uint32_t rd32(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }
static uint16_t rd16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static void wr32(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24); }
static void wr16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }

/* zlib crc32(data, crc) semantics, bitwise: blocks are tiny compared with the CAN time. */
static uint32_t crc32_update(uint32_t crc, const uint8_t *p, uint32_t n)
{
    uint32_t c = ~crc;

    while (n--) {
        c ^= *p++;
        for (int k = 0; k < 8; k++) {
            c = (c >> 1) ^ (0xEDB88320UL & (0U - (c & 1U)));
        }
    }
    return ~c;
}

static void publish(void)
{
    g_ota_relay_status.state = R.state;
    g_ota_relay_status.error = R.error;
    g_ota_relay_status.node_status = R.node_status;
    g_ota_relay_status.node = R.node;
    g_ota_relay_status.session_id = R.session;
}

int ota_relay_active(void)
{
    return R.state != OTA_S_IDLE && R.state != OTA_S_DONE;      /* a finished update does not block the next session */
}

/* Forget the session (lock held, worker not busy). The node's session is aborted by the worker (node_abort). */
static void session_reset(int abort_node)
{
    if (R.sha_live) {
        mbedtls_sha256_free(&R.sha);
        R.sha_live = 0;
    }
    if (abort_node) {
        R.node_abort = 1;
        R.abort_node_id = R.node;
    }
    memset(R.q, 0, sizeof(R.q));
    R.state = OTA_S_IDLE;
    R.error = OTA_E_NONE;
    R.session = 0;
    R.size = R.crc = R.rx_end = R.acked = R.crc_acc = 0;
    R.verified = 0;
    R.abort_req = 0;
    R.node_status = 0;
    publish();
}

static void fail(uint8_t err)
{
    R.state = OTA_S_ERROR;
    R.error = err;
    R.verified = 0;
    R.node_abort = 1;
    R.abort_node_id = R.node;
    memset(R.q, 0, sizeof(R.q));
    publish();
}

static void expire_check(uint32_t now)
{
    if (R.state != OTA_S_IDLE && R.state != OTA_S_COMMITTING && !R.busy &&
        (uint32_t)(now - R.last_act_ms) > OTA_SESSION_TIMEOUT_MS) {
        session_reset(R.state != OTA_S_DONE);
    }
}

/* ---- replies ---- */

static uint32_t put_hdr(uint8_t *out, uint8_t op, uint8_t status, uint16_t session, uint32_t seq)
{
    out[0] = (uint8_t)(op | OTA_REPLY_BIT);
    out[1] = status;
    wr16(out + 2, session);
    wr32(out + 4, seq);
    return OTA_HDR_LEN;
}

static uint32_t slots_free(void)
{
    uint32_t n = 0;

    for (uint32_t i = 0; i < OTA_RELAY_SLOTS; i++) {
        n += (R.q[i].used == 0U);
    }
    return n;
}

static uint32_t reply_blk(uint8_t *out, uint8_t op, uint8_t status, uint32_t seq)
{
    uint32_t n = put_hdr(out, op, status, R.session, seq);
    uint8_t *b = out + n;

    b[0] = R.state;
    b[1] = R.error;
    b[2] = (uint8_t)slots_free();
    b[3] = R.node_status;
    wr32(b + 4, R.state == OTA_S_IDLE ? 0U : R.rx_end);
    wr32(b + 8, R.state == OTA_S_IDLE ? 0U : R.acked);
    wr32(b + 12, R.size);
    return n + OTA_STATUS_BLOCK_LEN;
}

/* Reply for a node that has no session here: idle status block. */
static uint32_t reply_idle(uint8_t *out, uint8_t op, uint32_t seq)
{
    uint32_t n = put_hdr(out, op, OTA_ST_OK, 0, seq);

    memset(out + n, 0, OTA_STATUS_BLOCK_LEN);
    return n + OTA_STATUS_BLOCK_LEN;
}

static uint32_t reply_err(uint8_t *out, uint8_t op, uint8_t status, uint16_t session, uint32_t seq)
{
    return put_hdr(out, op, status, session, seq);
}

/* ---- request handlers (lock held) ---- */

static uint32_t h_info(uint32_t node, uint8_t *out, uint32_t seq, uint32_t now)
{
    uint32_t n = put_hdr(out, OTA_OP_INFO, OTA_ST_OK, R.node == node ? R.session : 0U, seq);
    uint8_t *p = out + n;
    const struct qcache *c = &qc[node];
    uint32_t up = 0, age = OTA_RELAY_AGE_NEVER, qage = c->valid ? (uint32_t)(now - c->ts) : OTA_RELAY_AGE_NEVER;
    int seen = ota_relay_port_node_hb(node, &up, &age);
    int mine = (R.state != OTA_S_IDLE && R.node == node);

    memset(p, 0, 24U + OTA_VERSION_LEN);
    p[0] = OTA_PROTO_VERSION;
    p[1] = OTA_TARGET_CAN_NODE;
    p[2] = c->valid ? (uint8_t)((c->flags >> CAN_OTA_QF_BOOT_SHIFT) & CAN_OTA_QF_BOOT_MASK) : 0U;
    p[3] = c->valid ? c->trial : 0U;
    p[4] = c->valid ? (uint8_t)((c->flags & CAN_OTA_QF_SWAP_BANK) != 0U) : 0U;
    p[5] = mine ? R.state : (uint8_t)OTA_S_IDLE;
    p[6] = c->valid ? c->proto : 0U;
    p[7] = (uint8_t)((ota_pubkey_valid ? 1U : 0U) | (c->valid ? 2U : 0U) |
                     ((seen && age < OTA_RELAY_BUS_ONLINE_MS) ? 4U : 0U) |
                     (c->valid && (c->flags & CAN_OTA_QF_SESSION) ? 8U : 0U));
    wr32(p + 8, OTA_NODE_IMAGE_MAX);
    wr32(p + 12, OTA_MAX_WRITE);
    wr32(p + 16, seen ? up : 0U);
    p[20] = mine ? R.error : 0U;
    p[21] = mine ? R.node_status : 0U;
    wr32(p + 24, c->valid ? c->crc : 0U);
    wr32(p + 28, c->valid ? c->size : 0U);
    wr32(p + 32, qage);
    wr32(p + 36, seen ? age : OTA_RELAY_AGE_NEVER);
    if (!c->valid || qage > OTA_RELAY_QUERY_STALE_MS) {
        want_query |= (uint16_t)(1U << node);
    }
    return n + 24U + OTA_VERSION_LEN;
}

static uint32_t h_begin(uint32_t node, const uint8_t *pl, uint32_t plen, uint8_t *out, uint32_t seq, uint32_t now)
{
    uint32_t size;

    if (plen != OTA_MANIFEST_LEN) {
        return reply_err(out, OTA_OP_BEGIN, OTA_ST_BAD_REQUEST, R.session, seq);
    }
    if (rd32(pl) != OTA_MANIFEST_MAGIC || rd16(pl + 4) != OTA_MANIFEST_FORMAT_NODE ||
        memchr(pl + 48, 0, OTA_VERSION_LEN) == NULL) {
        return reply_err(out, OTA_OP_BEGIN, OTA_ST_BAD_MANIFEST, R.session, seq);
    }
    if (rd16(pl + 6) != OTA_TARGET_CAN_NODE) {
        return reply_err(out, OTA_OP_BEGIN, OTA_ST_WRONG_TARGET, R.session, seq);
    }
    size = rd32(pl + 8);
    if (size < OTA_NODE_IMAGE_MIN) {
        return reply_err(out, OTA_OP_BEGIN, OTA_ST_BAD_MANIFEST, R.session, seq);
    }
    if (size > OTA_NODE_IMAGE_MAX) {
        return reply_err(out, OTA_OP_BEGIN, OTA_ST_TOO_BIG, R.session, seq);
    }
    if (ota_own_active()) {                             /* one OTA session at a time */
        return reply_err(out, OTA_OP_BEGIN, OTA_ST_BAD_STATE, R.session, seq);
    }
    if (R.state == OTA_S_DONE && !R.busy) {
        session_reset(0);
    }
    if (R.state != OTA_S_IDLE) {
        if (R.node != node || memcmp(R.manifest, pl, OTA_MANIFEST_LEN) != 0) {
            return reply_err(out, OTA_OP_BEGIN, OTA_ST_BAD_STATE, R.session, seq);
        }
        if (R.state != OTA_S_ERROR) {                   /* same manifest, same node: resume */
            R.last_act_ms = now;
            return reply_blk(out, OTA_OP_BEGIN, OTA_ST_OK, seq);
        }
        if (R.busy) {
            return reply_err(out, OTA_OP_BEGIN, OTA_ST_BUSY, R.session, seq);
        }
        session_reset(0);                               /* ERROR + same manifest: start over */
    }
    memcpy(R.manifest, pl, OTA_MANIFEST_LEN);
    R.node = (uint8_t)node;
    R.size = size;
    R.crc = rd32(pl + 12);
    R.rx_end = R.acked = 0;
    R.crc_acc = 0;
    R.verified = 0;
    R.node_abort = 0;                                   /* the node's BEGIN restarts its session anyway */
    R.node_status = 0;
    R.seq_counter++;
    R.session = (uint16_t)((now * 2654435761UL) >> 12) ^ (uint16_t)(R.seq_counter * 0x9E37U);
    if (R.session == 0U) {
        R.session = 1U;
    }
    R.state = OTA_S_ERASING;
    R.phase = PH_SIG;
    R.error = OTA_E_NONE;
    R.abort_req = 0;
    R.last_act_ms = now;
    g_ota_relay_status.sessions++;
    publish();
    return reply_blk(out, OTA_OP_BEGIN, OTA_ST_OK, seq);
}

static uint32_t h_write(const uint8_t *pl, uint32_t plen, uint8_t *out, uint32_t seq, uint32_t now)
{
    uint32_t offset, dlen;

    if (plen < 4U + 1U || plen > 4U + OTA_MAX_WRITE) {
        g_ota_relay_status.writes_bad++;
        return reply_err(out, OTA_OP_WRITE, OTA_ST_BAD_REQUEST, R.session, seq);
    }
    if (R.state == OTA_S_ERASING) {
        g_ota_relay_status.writes_busy++;
        R.last_act_ms = now;
        return reply_blk(out, OTA_OP_WRITE, OTA_ST_BUSY, seq);
    }
    if (R.state != OTA_S_READY) {
        g_ota_relay_status.writes_bad++;
        return reply_blk(out, OTA_OP_WRITE, OTA_ST_BAD_STATE, seq);
    }
    R.last_act_ms = now;
    offset = rd32(pl);
    dlen = plen - 4U;
    if ((offset % OTA_UNIT) != 0U || offset >= R.size || dlen > R.size - offset ||
        ((dlen % OTA_UNIT) != 0U && offset + dlen != R.size)) {
        g_ota_relay_status.writes_bad++;
        return reply_blk(out, OTA_OP_WRITE, OTA_ST_BAD_RANGE, seq);
    }
    if (offset + dlen <= R.rx_end) {                    /* already accepted (lost reply): nothing to do */
        g_ota_relay_status.writes_dup++;
        return reply_blk(out, OTA_OP_WRITE, OTA_ST_OK, seq);
    }
    if (offset > R.rx_end) {                            /* a datagram before this one was lost */
        g_ota_relay_status.writes_resend++;
        return reply_blk(out, OTA_OP_WRITE, OTA_ST_RESEND, seq);
    }
    if (offset < R.rx_end) {                            /* straddles the accepted data: not on the client's grid */
        g_ota_relay_status.writes_bad++;
        return reply_blk(out, OTA_OP_WRITE, OTA_ST_BAD_RANGE, seq);
    }
    for (uint32_t i = 0; i < OTA_RELAY_SLOTS; i++) {
        struct rslot *s = &R.q[i];

        if (s->used == 0U) {
            memcpy(s->data, pl + 4, dlen);
            s->offset = offset;
            s->len = dlen;
            s->used = 1;
            R.rx_end = offset + dlen;
            g_ota_relay_status.writes_ok++;
            return reply_blk(out, OTA_OP_WRITE, OTA_ST_QUEUED, seq);
        }
    }
    g_ota_relay_status.writes_busy++;
    return reply_blk(out, OTA_OP_WRITE, OTA_ST_BUSY, seq);
}

static uint32_t h_verify(uint8_t *out, uint32_t seq, uint32_t now)
{
    R.last_act_ms = now;
    if (R.state == OTA_S_VERIFYING || R.state == OTA_S_VERIFIED) {
        return reply_blk(out, OTA_OP_VERIFY, OTA_ST_OK, seq);
    }
    if (R.state != OTA_S_READY) {
        return reply_blk(out, OTA_OP_VERIFY, OTA_ST_BAD_STATE, seq);
    }
    if (R.acked != R.size) {                            /* bytes still queued / in flight to the node */
        return reply_blk(out, OTA_OP_VERIFY, R.rx_end == R.size ? OTA_ST_BUSY : OTA_ST_BAD_STATE, seq);
    }
    R.state = OTA_S_VERIFYING;
    publish();
    return reply_blk(out, OTA_OP_VERIFY, OTA_ST_OK, seq);
}

static uint32_t h_commit(uint8_t *out, uint32_t seq, uint32_t now)
{
    R.last_act_ms = now;
    if (R.state == OTA_S_COMMITTING || R.state == OTA_S_DONE) {
        return reply_blk(out, OTA_OP_COMMIT, OTA_ST_OK, seq);
    }
    if (R.state != OTA_S_VERIFIED || !R.verified) {
        return reply_blk(out, OTA_OP_COMMIT, OTA_ST_BAD_STATE, seq);
    }
    R.state = OTA_S_COMMITTING;
    publish();
    return reply_blk(out, OTA_OP_COMMIT, OTA_ST_OK, seq);
}

static uint32_t h_abort(uint8_t *out, uint32_t seq)
{
    if (R.state == OTA_S_COMMITTING) {
        return reply_blk(out, OTA_OP_ABORT, OTA_ST_BAD_STATE, seq);
    }
    if (R.state != OTA_S_IDLE) {
        if (R.busy) {
            R.abort_req = 1;                            /* the worker drops the session when its step ends */
        } else {
            session_reset(R.state != OTA_S_DONE);
        }
    }
    return reply_blk(out, OTA_OP_ABORT, OTA_ST_OK, seq);
}

uint32_t ota_relay_service(uint32_t node, uint8_t op, uint16_t session, uint32_t seq, const uint8_t *pl, uint32_t plen,
                           uint8_t *out, uint32_t now)
{
    int mine;

    expire_check(now);
    mine = (R.state != OTA_S_IDLE && R.node == node);
    switch (op) {
    case OTA_OP_INFO:
        return h_info(node, out, seq, now);
    case OTA_OP_BEGIN:
        return h_begin(node, pl, plen, out, seq, now);
    case OTA_OP_STATUS:
        if (!mine) {
            return session != 0U ? reply_err(out, op, OTA_ST_BAD_SESSION, R.session, seq) : reply_idle(out, op, seq);
        }
        if (session != 0U && session != R.session) {
            return reply_err(out, op, OTA_ST_BAD_SESSION, R.session, seq);
        }
        if (session != 0U) {
            R.last_act_ms = now;
        }
        return reply_blk(out, op, OTA_ST_OK, seq);
    case OTA_OP_ABORT:
        if (!mine) {
            return session != 0U ? reply_err(out, op, OTA_ST_BAD_SESSION, R.session, seq) : reply_idle(out, op, seq);
        }
        if (session != 0U && session != R.session) {
            return reply_err(out, op, OTA_ST_BAD_SESSION, R.session, seq);
        }
        return h_abort(out, seq);
    case OTA_OP_WRITE:
    case OTA_OP_VERIFY:
    case OTA_OP_COMMIT:
        if (!mine || session != R.session) {
            return reply_err(out, op, OTA_ST_BAD_SESSION, R.session, seq);
        }
        if (op == OTA_OP_WRITE) {
            return h_write(pl, plen, out, seq, now);
        }
        return (op == OTA_OP_VERIFY) ? h_verify(out, seq, now) : h_commit(out, seq, now);
    default:                                            /* CONFIRM: the node confirms itself */
        return put_hdr(out, op, OTA_ST_NOT_SUPPORTED, session, seq);
    }
}

/* ---- CAN side (OTA thread) ---- */

void ota_relay_on_frame(uint32_t node, const uint8_t d[8])
{
    uint8_t head = ring_head;
    uint8_t next = (uint8_t)((head + 1U) & (RING_SIZE - 1U));

    if (next == ring_tail) {
        return;                                         /* full of stale replies: the reader drains before every wait */
    }
    ring[head].node = (uint8_t)node;
    memcpy(ring[head].d, d, 8);
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    ring_head = next;
}

static void ring_drain(void)
{
    ring_tail = ring_head;
}

/* Pop one frame; 0 if empty. */
static int ring_pop(struct ring_item *it)
{
    uint8_t tail = ring_tail;

    if (tail == ring_head) {
        return 0;
    }
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    *it = ring[tail];
    ring_tail = (uint8_t)((tail + 1U) & (RING_SIZE - 1U));
    return 1;
}

enum { M_ANY, M_OFFSET, M_PAGE };

/* Wait for a reply of `node` with opcode `op` (and the offset echo / page, kind `m`); 1 + frame in out, 0 on timeout. */
static int wait_reply(uint32_t node, uint8_t op, int m, uint32_t arg, uint32_t timeout_ms, uint8_t out[8])
{
    uint32_t t0 = ota_port_now_ms();

    for (;;) {
        struct ring_item it;

        while (ring_pop(&it)) {
            if (it.node != node || it.d[0] != op) {
                continue;
            }
            if ((m == M_OFFSET && can_proto_get_u24le(&it.d[2]) != arg) || (m == M_PAGE && it.d[2] != arg)) {
                continue;
            }
            memcpy(out, it.d, 8);
            return 1;
        }
        if ((uint32_t)(ota_port_now_ms() - t0) >= timeout_ms) {
            return 0;
        }
        ota_relay_port_sleep();
    }
}

static int tx_frame(uint32_t id, const uint8_t d[8])
{
    uint32_t t0 = ota_port_now_ms();

    for (;;) {
        if (ota_relay_port_can_send(id, d) == 0) {
            return 0;
        }
        if ((uint32_t)(ota_port_now_ms() - t0) >= TX_TIMEOUT_MS) {
            g_ota_relay_status.tx_fail++;
            ota_relay_port_can_abort();
            return -1;
        }
        ota_relay_port_tx_wait();
    }
}

static int send_cmd(uint32_t node, uint8_t op, uint32_t a24, uint32_t w32)
{
    uint8_t d[8];

    d[0] = op;
    can_proto_put_u24le(&d[1], a24);
    wr32(&d[4], w32);
    R.last_can_ms = ota_port_now_ms();
    return tx_frame(can_ota_cmd_id(node), d);
}

/* QUERY page 0 (and page 1 when `both`) of a node into the cache; 1 = page 0 answered. */
static int node_query(uint32_t node, int both, uint32_t tries, uint8_t page0[8])
{
    uint8_t r[8];
    uint8_t p0[8];
    int ok = 0;

    for (uint32_t t = 0; t < tries && !ok; t++) {
        ring_drain();
        if (send_cmd(node, CAN_OTA_OP_QUERY, 0, 0) != 0) {      /* d[1] = page 0, rest 0 */
            continue;
        }
        ok = wait_reply(node, CAN_OTA_OP_QUERY, M_PAGE, 0, QUERY_TIMEOUT_MS, p0) && p0[1] == CAN_OTA_ST_OK;
    }
    if (!ok) {
        return 0;
    }
    if (page0 != NULL) {
        memcpy(page0, p0, 8);
    }
    ota_port_lock();
    qc[node].flags = p0[3];
    qc[node].crc = rd32(&p0[4]);
    qc[node].ts = ota_port_now_ms();
    qc[node].valid = 1;
    ota_port_unlock();
    if (both) {
        uint8_t d[8] = { CAN_OTA_OP_QUERY, 1, 0, 0, 0, 0, 0, 0 };

        ring_drain();
        R.last_can_ms = ota_port_now_ms();
        if (tx_frame(can_ota_cmd_id(node), d) == 0 && wait_reply(node, CAN_OTA_OP_QUERY, M_PAGE, 1, QUERY_TIMEOUT_MS, r) &&
            r[1] == CAN_OTA_ST_OK) {
            ota_port_lock();
            qc[node].proto = r[3];
            qc[node].trial = r[4];
            qc[node].size = can_proto_get_u24le(&r[5]);
            ota_port_unlock();
        }
    }
    return 1;
}

/* One 256 byte (or last, shorter) block with retries. 0 = acknowledged, else an OTA_E_* (R.node_status = detail). */
static uint8_t xfer_block(uint32_t off, const uint8_t *data, uint32_t len)
{
    uint32_t crc = crc32_update(0, data, len);
    uint8_t err = OTA_E_NODE_TIMEOUT;

    for (uint32_t attempt = 0; attempt < OTA_RELAY_BLOCK_TRIES; attempt++) {
        uint8_t r[8], f[8];
        int tx_ok;

        if (attempt != 0U) {
            g_ota_relay_status.block_retries++;
        }
        ring_drain();
        tx_ok = (send_cmd(R.node, CAN_OTA_OP_BLOCK, off, crc) == 0);
        for (uint32_t i = 0; tx_ok && i < len; i += 8U) {
            uint32_t n = len - i < 8U ? len - i : 8U;

            memset(f, 0, 8);
            memcpy(f, data + i, n);
            tx_ok = (tx_frame(can_ota_data_id(R.node), f) == 0);
        }
        if (!tx_ok) {
            err = OTA_E_CAN_TX;
            continue;
        }
        if (!wait_reply(R.node, CAN_OTA_OP_BLOCK, M_OFFSET, off, CAN_OTA_ACK_TIMEOUT_MS, r)) {
            g_ota_relay_status.block_timeouts++;
            err = OTA_E_NODE_TIMEOUT;
            continue;
        }
        R.node_status = r[1];
        switch (r[1]) {
        case CAN_OTA_ST_OK:
            if (can_proto_get_u24le(&r[5]) >= off + len) {
                g_ota_relay_status.blocks_ok++;
                return 0;
            }
            return OTA_E_NODE_LOST;                     /* OK but the node's progress is behind: out of sync */
        case CAN_OTA_ST_CRC_FAIL:
            g_ota_relay_status.block_crc_fail++;
            err = OTA_E_NODE_TIMEOUT;
            break;                                      /* resend the whole block */
        case CAN_OTA_ST_PROG_FAIL:
            return OTA_E_NODE_PROG;
        default:                                        /* BAD_STATE (session gone), BAD_ARG (gap / mismatch) */
            return OTA_E_NODE_LOST;
        }
    }
    return err;
}

/* ---- worker steps ---- */

static void step_done_locked(void)
{
    R.busy = 0;
    if (R.abort_req) {
        session_reset(1);
    } else {
        publish();
    }
}

static void send_node_abort(uint32_t node)
{
    uint8_t r[8];

    ring_drain();
    if (send_cmd(node, CAN_OTA_OP_ABORT, 0, 0) == 0) {
        (void)wait_reply(node, CAN_OTA_OP_ABORT, M_ANY, 0, QUERY_TIMEOUT_MS, r);
    }
    g_ota_relay_status.node_aborts++;
}

static void step_erasing(void)
{
    uint8_t err = 0;
    uint8_t phase = R.phase;
    uint8_t next = phase;
    uint32_t node = R.node;

    switch (phase) {
    case PH_SIG:
        err = ota_verify_manifest(R.manifest);
        next = PH_PRE;
        break;
    case PH_PRE: {
        uint32_t up, age;
        uint8_t p0[8];

        if (!ota_relay_port_node_hb(node, &up, &age) || age >= OTA_RELAY_BUS_ONLINE_MS ||
            !node_query(node, 1, 3, p0)) {
            err = OTA_E_NODE_OFFLINE;
        } else if (((p0[3] >> CAN_OTA_QF_BOOT_SHIFT) & CAN_OTA_QF_BOOT_MASK) == CAN_OTA_BOOT_TRIAL) {
            err = OTA_E_NODE_TRIAL;
        } else {
            R.pre_swap = (uint8_t)((p0[3] & CAN_OTA_QF_SWAP_BANK) != 0U);
        }
        next = PH_BEGIN;
        break;
    }
    default: {                                          /* PH_BEGIN: the node erases (up to ~300 ms) */
        uint8_t r[8];
        int got = 0;

        for (uint32_t t = 0; t < 2U && !got; t++) {     /* BEGIN restarts the node session: safe to repeat */
            ring_drain();
            if (send_cmd(node, CAN_OTA_OP_BEGIN, R.size, R.crc) != 0) {
                err = OTA_E_CAN_TX;
                continue;
            }
            got = wait_reply(node, CAN_OTA_OP_BEGIN, M_ANY, 0, CAN_OTA_BEGIN_TIMEOUT_MS, r);
            err = got ? 0U : OTA_E_NODE_TIMEOUT;
        }
        if (got) {
            R.node_status = r[1];
            if (r[1] == CAN_OTA_ST_ERASE_FAIL) {
                err = OTA_E_NODE_PROG;
            } else if (r[1] != CAN_OTA_ST_OK) {
                err = OTA_E_NODE_REFUSED;
            }
        }
        break;
    }
    }

    ota_port_lock();
    if (R.abort_req) {
        /* dropped meanwhile */
    } else if (err != 0U) {
        fail(err);
    } else if (phase == PH_BEGIN) {
        if (mbedtls_sha256_starts(&R.sha, 0) != 0) {    /* the context was init'ed by the worker when it saw ERASING */
            fail(OTA_E_CRYPTO);
        } else {
            R.state = OTA_S_READY;
            R.last_act_ms = ota_port_now_ms();
        }
    } else {
        R.phase = next;
    }
    step_done_locked();
    ota_port_unlock();
}

static void step_chunk(struct rslot *s)
{
    uint8_t err = 0;

    for (uint32_t pos = 0; pos < s->len && err == 0U; pos += CAN_OTA_BLOCK_SIZE) {
        uint32_t len = s->len - pos < CAN_OTA_BLOCK_SIZE ? s->len - pos : CAN_OTA_BLOCK_SIZE;

        err = xfer_block(s->offset + pos, s->data + pos, len);
        if (err == 0U) {
            if (mbedtls_sha256_update(&R.sha, s->data + pos, len) != 0) {
                err = OTA_E_CRYPTO;
                break;
            }
            R.crc_acc = crc32_update(R.crc_acc, s->data + pos, len);
            ota_port_lock();
            R.acked = s->offset + pos + len;
            R.last_act_ms = ota_port_now_ms();
            ota_port_unlock();
        }
    }
    ota_port_lock();
    if (R.abort_req) {
        /* dropped meanwhile */
    } else if (err != 0U) {
        fail(err);
    } else {
        s->used = 0;
    }
    step_done_locked();
    ota_port_unlock();
}

static void step_verifying(void)
{
    uint8_t digest[32];
    uint8_t err = 0;

    if (mbedtls_sha256_finish(&R.sha, digest) != 0) {
        err = OTA_E_CRYPTO;
    } else if (memcmp(digest, R.manifest + 16, 32) != 0) {
        err = OTA_E_HASH;
    } else if (R.crc_acc != R.crc) {
        err = OTA_E_CRC;
    } else {
        err = ota_verify_manifest(R.manifest);
    }
    mbedtls_sha256_free(&R.sha);
    R.sha_live = 0;

    ota_port_lock();
    if (R.abort_req) {
        /* dropped meanwhile */
    } else if (err != 0U) {
        fail(err);
    } else {
        R.verified = 1;
        R.state = OTA_S_VERIFIED;
        R.last_act_ms = ota_port_now_ms();
    }
    step_done_locked();
    ota_port_unlock();
}

/* Poll the node until it runs the new image (CRC == manifest, SWAP_BANK flipped); 0 = yes, else an OTA_E_*. */
static uint8_t wait_new_image(void)
{
    uint32_t t0 = ota_port_now_ms();

    while ((uint32_t)(ota_port_now_ms() - t0) < OTA_RELAY_NODE_BOOT_MS) {
        uint8_t p0[8];
        uint32_t t1 = ota_port_now_ms();

        if (node_query(R.node, 1, 1, p0)) {
            uint32_t crc = rd32(&p0[4]);
            int swap = (p0[3] & CAN_OTA_QF_SWAP_BANK) != 0U;

            if (crc == R.crc && swap != (int)R.pre_swap) {
                return 0;
            }
            if (((p0[3] >> CAN_OTA_QF_BOOT_SHIFT) & CAN_OTA_QF_BOOT_MASK) == CAN_OTA_BOOT_ROLLED_BACK) {
                return OTA_E_NODE_NOBOOT;
            }
        }
        while ((uint32_t)(ota_port_now_ms() - t1) < 250U) {
            ota_relay_port_sleep();
        }
    }
    return OTA_E_NODE_NOBOOT;
}

static void step_commit(void)
{
    uint8_t err = OTA_E_NODE_TIMEOUT;
    uint32_t node = R.node;
    uint32_t up0 = 0, age0 = 0, up, age;
    int got_ok = 0, rebooted = 0;

    (void)ota_relay_port_node_hb(node, &up0, &age0);
    for (uint32_t t = 0; t < 3U && !got_ok && !rebooted; t++) {
        uint8_t r[8];

        ring_drain();
        if (send_cmd(node, CAN_OTA_OP_COMMIT, 0, 0) != 0) {
            err = OTA_E_CAN_TX;
            continue;
        }
        if (wait_reply(node, CAN_OTA_OP_COMMIT, M_ANY, 0, CAN_OTA_ACK_TIMEOUT_MS, r)) {
            R.node_status = r[1];
            if (r[1] == CAN_OTA_ST_OK) {
                got_ok = 1;
            } else {
                err = OTA_E_NODE_COMMIT;
                break;
            }
        } else {
            /* No reply: did the node commit and reset (the OK was lost / the node was already gone)? The heartbeat
             * uptime restarts, or the node goes silent for a while. */
            uint32_t t0 = ota_port_now_ms();

            while ((uint32_t)(ota_port_now_ms() - t0) < (t == 2U ? COMMIT_REBOOT_MS : 400U) && !rebooted) {
                if (ota_relay_port_node_hb(node, &up, &age) && (up < up0 || age > 1500U)) {
                    rebooted = 1;
                }
                ota_relay_port_sleep();
            }
        }
    }
    if (got_ok || rebooted) {
        err = wait_new_image();
    }

    ota_port_lock();
    if (err != 0U) {
        fail(err);
    } else {
        R.state = OTA_S_DONE;
        R.last_act_ms = ota_port_now_ms();
        g_ota_relay_status.commits++;
    }
    R.busy = 0;
    publish();
    ota_port_unlock();
}

/* Idle keep-alive: a QUERY keeps the node's 10 s session timer running and shows whether it still has the session. */
static void step_keepalive(void)
{
    uint8_t p0[8];
    uint8_t err = 0;
    int ok = 0;

    for (uint32_t t = 0; t < SESSION_BIT_TRIES && !ok; t++) {
        ok = node_query(R.node, 0, 1, p0);
    }
    if (!ok) {
        err = OTA_E_NODE_OFFLINE;
    } else if ((p0[3] & CAN_OTA_QF_SESSION) == 0U) {
        err = OTA_E_NODE_LOST;
    }
    ota_port_lock();
    if (!R.abort_req && err != 0U) {
        fail(err);
    }
    step_done_locked();
    ota_port_unlock();
}

int ota_relay_worker_step(void)
{
    struct rslot *job = NULL;
    uint8_t state;
    uint32_t now;

    ota_port_lock();
    now = ota_port_now_ms();
    expire_check(now);
    if (R.busy) {
        ota_port_unlock();
        return 0;
    }
    state = R.state;
    if (R.node_abort && (state == OTA_S_IDLE || state == OTA_S_ERROR)) {
        uint32_t node = R.abort_node_id;

        R.node_abort = 0;
        R.busy = 1;
        ota_port_unlock();
        send_node_abort(node);
        ota_port_lock();
        step_done_locked();                             /* honours an ABORT that arrived meanwhile */
        ota_port_unlock();
        return 1;
    }
    switch (state) {
    case OTA_S_ERASING:
        if (!R.sha_live) {
            mbedtls_sha256_init(&R.sha);
            R.sha_live = 1;
        }
        break;
    case OTA_S_READY:
        for (uint32_t i = 0; i < OTA_RELAY_SLOTS; i++) {
            if (R.q[i].used == 1U && R.q[i].offset == R.acked) {
                job = &R.q[i];
                break;
            }
        }
        if (job == NULL) {
            if ((uint32_t)(now - R.last_can_ms) < OTA_RELAY_KEEPALIVE_MS) {
                state = 0xFF;
            }
        } else {
            job->used = 2;
        }
        break;
    case OTA_S_VERIFIED:
        if ((uint32_t)(now - R.last_can_ms) < OTA_RELAY_KEEPALIVE_MS) {
            state = 0xFF;
        }
        break;
    case OTA_S_VERIFYING:
    case OTA_S_COMMITTING:
        break;
    default:
        state = 0xFF;                                   /* IDLE, ERROR, DONE: no session work */
        break;
    }
    if (state == 0xFF) {
        uint16_t w = want_query;
        uint32_t node = 0;

        if (w == 0U) {
            ota_port_unlock();
            return 0;
        }
        while (((w >> node) & 1U) == 0U) {
            node++;
        }
        want_query = (uint16_t)(want_query & ~(1U << node));
        R.busy = 1;
        ota_port_unlock();
        (void)node_query(node, 1, 2, NULL);
        ota_port_lock();
        step_done_locked();
        ota_port_unlock();
        return 1;
    }
    R.busy = 1;
    ota_port_unlock();

    switch (state) {
    case OTA_S_ERASING:   step_erasing();   break;
    case OTA_S_READY:     if (job != NULL) { step_chunk(job); } else { step_keepalive(); } break;
    case OTA_S_VERIFYING: step_verifying(); break;
    case OTA_S_VERIFIED:  step_keepalive(); break;
    default:              step_commit();    break;
    }
    return 1;
}
