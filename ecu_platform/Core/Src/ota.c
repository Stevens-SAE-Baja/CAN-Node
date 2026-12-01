/*
 * OTA firmware update: protocol, session state machine, verification and boot-state / rollback logic (ota.h has the
 * protocol description). Plain C over ota_port.h (flash, option bytes, backup registers, clock, lock) and mbedTLS
 * (SHA-256, ECDSA P-256), so a host test can compile this file unchanged against a fake flash.
 *
 * Contexts:
 *   ota_service()      bridge local-input context (bridge mutex held): short, copies a WRITE into a queue slot and
 *                      returns. Takes ota_port_lock() for the whole request.
 *   ota_worker_step()  OTA thread (ota_hw.c), lowest priority: ONE unit of long work per call (a sector erase, one
 *                      queued chunk programmed, 16 KB hashed, an ECDSA verify, ...). It marks itself busy under the
 *                      lock, works without the lock, and publishes the result under the lock, so requests never wait
 *                      for flash. While busy the flash is not read by ota_service (BUSY instead).
 *
 * Erase safety (see ota_port.h, ota_hw.c): the bank-select used by the erase is verified at run time on sector 101
 * (the highest app sector, beyond the running image) before anything else is erased: a marker is programmed there,
 * the sector erased with the assumed BKSEL, and the marker must be gone; if it survives the other BKSEL
 * interpretation is tried, if that fails too the OTA stops with OTA_E_BKSEL. A wrong guess only ever erases sector 101
 * of the RUNNING bank, which holds no code (the running image must end below it; checked).
 */
#include "ota.h"
#include "ota_port.h"
#if defined(ECU_ROLE_STA)
#include "ota_relay.h"
#endif

#include <stddef.h>
#include <string.h>

#include "mbedtls/ecdsa.h"
#include "mbedtls/ecp.h"
#include "mbedtls/sha256.h"

#if defined(ECU_ROLE_STA)
#define OTA_SELF_TARGET     OTA_TARGET_VEHICLE_ECU
#elif defined(ECU_ROLE_AP)
#define OTA_SELF_TARGET     OTA_TARGET_BASE_STATION
#else
#error "ECU_ROLE_STA or ECU_ROLE_AP must be defined"
#endif

#define BOOT_MAGIC          0x07A5U
#define COMMIT_DELAY_MS     500UL           /* let the COMMIT reply leave before the reset */
#define HASH_STEP           16384U
#define BLANK_STEP          8192U
#define PROBE_SECTOR        (OTA_SLOT_SECTORS - 1U)
#define MAX_UNITS           (OTA_SLOT_SIZE / OTA_UNIT)
#define BM_BYTES            ((MAX_UNITS + 7U) / 8U)
#define SELF_TEST_PATTERN   0xA5U

enum { PH_SIG, PH_PROBE, PH_ERASE, PH_BLANK };          /* ERASING */
enum { PH_HASH, PH_CHECK };                             /* VERIFYING */

struct slot {
    uint8_t  used;                  /* 0 free, 1 queued, 2 being programmed */
    uint32_t offset;
    uint32_t len;                   /* data bytes */
    uint32_t plen;                  /* programmed bytes (len rounded up to 16, 0xFF padded) */
    uint8_t  data[OTA_MAX_WRITE + 16];
};

static struct {
    uint8_t  state, error, phase;
    uint8_t  busy, abort_req, bksel_mode, committed;
    uint16_t session;
    uint32_t seq_counter;
    uint8_t  manifest[OTA_MANIFEST_LEN];
    uint32_t size, units, done_units, contig_units;
    uint32_t pos, nsec;
    uint32_t last_act_ms, commit_at_ms;
    uint8_t  done_bm[BM_BYTES], queued_bm[BM_BYTES];
    struct slot q[OTA_QUEUE_SLOTS];
    mbedtls_sha256_context sha;
} S;

static uint8_t g_boot_state, g_boot_trial;

volatile struct ota_status g_ota_status = { .magic = OTA_STATUS_MAGIC };

/* ---- little helpers ---- */

static uint32_t rd32(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }
static uint16_t rd16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static void wr32(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24); }
static void wr16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }

static int bm_get(const uint8_t *bm, uint32_t i) { return (bm[i >> 3] >> (i & 7U)) & 1; }
static void bm_set(uint8_t *bm, uint32_t i) { bm[i >> 3] |= (uint8_t)(1U << (i & 7U)); }
static void bm_clr(uint8_t *bm, uint32_t i) { bm[i >> 3] &= (uint8_t)~(1U << (i & 7U)); }

static uint32_t crc32(const uint8_t *p, size_t n)
{
    uint32_t c = 0xFFFFFFFFUL;

    while (n--) {
        c ^= *p++;
        for (int k = 0; k < 8; k++) {
            c = (c >> 1) ^ (0xEDB88320UL & (0U - (c & 1U)));
        }
    }
    return ~c;
}

static uint32_t version_guard(const char *ver)
{
    return crc32((const uint8_t *)ver, strnlen(ver, OTA_VERSION_LEN));
}

static int all_ff(const uint8_t *p, uint32_t n)
{
    for (uint32_t i = 0; i < n; i++) {
        if (p[i] != 0xFFU) {
            return 0;
        }
    }
    return 1;
}

static uint32_t unit_bytes(uint32_t u)
{
    uint32_t rem = S.size - u * OTA_UNIT;

    return rem < OTA_UNIT ? rem : OTA_UNIT;
}

static uint32_t done_bytes(void)
{
    uint32_t b = S.done_units * OTA_UNIT;

    if (S.units != 0U && bm_get(S.done_bm, S.units - 1U)) {
        b -= OTA_UNIT - unit_bytes(S.units - 1U);
    }
    return b;
}

static uint32_t contig_bytes(void)
{
    uint32_t b = S.contig_units * OTA_UNIT;

    return b > S.size ? S.size : b;
}

static uint32_t queue_free(void)
{
    uint32_t n = 0;

    for (uint32_t i = 0; i < OTA_QUEUE_SLOTS; i++) {
        n += (S.q[i].used == 0U);
    }
    return n;
}

static uint32_t queue_used(void) { return OTA_QUEUE_SLOTS - queue_free(); }

static void publish(void)
{
    g_ota_status.state = S.state;
    g_ota_status.error = S.error;
    g_ota_status.boot_state = g_boot_state;
    g_ota_status.trial_count = g_boot_trial;
    g_ota_status.session_id = S.session;
    g_ota_status.bksel_mode = S.bksel_mode;
}

/* Forget the session (caller holds the lock, worker not busy). The bank content is left as is. */
static void session_reset(void)
{
    memset(S.q, 0, sizeof(S.q));
    S.state = OTA_S_IDLE;
    S.error = OTA_E_NONE;
    S.session = 0;
    S.size = S.units = S.done_units = S.contig_units = 0;
    S.abort_req = 0;
    S.committed = 0;
    memset(S.done_bm, 0, sizeof(S.done_bm));
    memset(S.queued_bm, 0, sizeof(S.queued_bm));
    publish();
}

static void fail(uint8_t err)
{
    S.state = OTA_S_ERROR;
    S.error = err;
    memset(S.q, 0, sizeof(S.q));
    publish();
}

static void expire_check(uint32_t now)
{
    if (S.state != OTA_S_IDLE && S.state != OTA_S_COMMITTING && !S.busy &&
        (uint32_t)(now - S.last_act_ms) > OTA_SESSION_TIMEOUT_MS) {
        session_reset();
    }
}

/* ---- crypto ---- */

/* 0 = valid; else an OTA_E_* code. Signature = r || s over SHA-256 of the manifest body. */
uint8_t ota_verify_manifest(const uint8_t *m)
{
    mbedtls_ecp_group grp;
    mbedtls_ecp_point Q;
    mbedtls_mpi r, s;
    uint8_t hash[32];
    int rc;
    uint8_t res;

    if (!ota_pubkey_valid) {
        return OTA_E_NO_KEY;
    }
    if (mbedtls_sha256(m, OTA_MANIFEST_BODY_LEN, hash, 0) != 0) {
        return OTA_E_CRYPTO;
    }
    mbedtls_ecp_group_init(&grp);
    mbedtls_ecp_point_init(&Q);
    mbedtls_mpi_init(&r);
    mbedtls_mpi_init(&s);
    rc = mbedtls_ecp_group_load(&grp, MBEDTLS_ECP_DP_SECP256R1);
    if (rc == 0) {
        rc = mbedtls_ecp_point_read_binary(&grp, &Q, ota_pubkey, sizeof(ota_pubkey));
    }
    if (rc == 0) {
        rc = mbedtls_ecp_check_pubkey(&grp, &Q);
    }
    if (rc == 0) {
        rc = mbedtls_mpi_read_binary(&r, m + OTA_MANIFEST_BODY_LEN, 32);
    }
    if (rc == 0) {
        rc = mbedtls_mpi_read_binary(&s, m + OTA_MANIFEST_BODY_LEN + 32, 32);
    }
    if (rc != 0) {
        res = OTA_E_CRYPTO;
    } else {
        rc = mbedtls_ecdsa_verify(&grp, hash, sizeof(hash), &Q, &r, &s);
        if (rc == 0) {
            res = 0;
        } else if (rc == MBEDTLS_ERR_ECP_VERIFY_FAILED || rc == MBEDTLS_ERR_ECP_BAD_INPUT_DATA) {
            res = OTA_E_SIGNATURE;
        } else {
            res = OTA_E_CRYPTO;
        }
    }
    mbedtls_mpi_free(&s);
    mbedtls_mpi_free(&r);
    mbedtls_ecp_point_free(&Q);
    mbedtls_ecp_group_free(&grp);
    return res;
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

static uint32_t put_block(uint8_t *out)
{
    out[0] = S.state;
    out[1] = S.error;
    out[2] = (uint8_t)queue_free();
    out[3] = g_boot_state;
    wr32(out + 4, S.state == OTA_S_IDLE ? 0U : contig_bytes());
    wr32(out + 8, S.state == OTA_S_IDLE ? 0U : done_bytes());
    wr32(out + 12, S.size);
    return OTA_STATUS_BLOCK_LEN;
}

static uint32_t reply_blk(uint8_t *out, uint8_t op, uint8_t status, uint32_t seq)
{
    uint32_t n = put_hdr(out, op, status, S.session, seq);

    return n + put_block(out + n);
}

static uint32_t reply_err(uint8_t *out, uint8_t op, uint8_t status, uint16_t session, uint32_t seq)
{
    return put_hdr(out, op, status, session, seq);
}

/* ---- request handlers (lock held) ---- */

static uint32_t h_info(uint8_t *out, uint32_t seq, uint32_t now)
{
    uint32_t n = put_hdr(out, OTA_OP_INFO, OTA_ST_OK, S.session, seq);
    uint8_t *p = out + n;
    uint32_t remain = 0;

    if (g_boot_state == OTA_BOOT_TRIAL && now < OTA_TRIAL_TIMEOUT_MS) {
        remain = OTA_TRIAL_TIMEOUT_MS - now;
    }
    p[0] = OTA_PROTO_VERSION;
    p[1] = OTA_SELF_TARGET;
    p[2] = g_boot_state;
    p[3] = g_boot_trial;
    p[4] = (uint8_t)(ota_port_swap_get() != 0);
    p[5] = S.state;
    p[6] = S.bksel_mode;
    p[7] = (ota_pubkey_valid ? 1U : 0U) | (ota_port_bkp_get(OTA_PORT_BKP_SWAPFAIL) == OTA_SWAPFAIL_MAGIC ? 2U : 0U);
    wr32(p + 8, (uint32_t)OTA_SLOT_SIZE);
    wr32(p + 12, OTA_MAX_WRITE);
    wr32(p + 16, now);
    wr32(p + 20, remain);
    memset(p + 24, 0, OTA_VERSION_LEN);
    memcpy(p + 24, ota_fwinfo.version, strnlen(ota_fwinfo.version, OTA_VERSION_LEN));
    return n + 24U + OTA_VERSION_LEN;
}

static uint32_t h_begin(const uint8_t *pl, uint32_t plen, uint8_t *out, uint32_t seq, uint32_t now)
{
    uint32_t size;

    if (plen != OTA_MANIFEST_LEN) {
        return reply_err(out, OTA_OP_BEGIN, OTA_ST_BAD_REQUEST, S.session, seq);
    }
    if (rd32(pl) != OTA_MANIFEST_MAGIC || (rd16(pl + 4) != OTA_MANIFEST_FORMAT && rd16(pl + 4) != OTA_MANIFEST_FORMAT_NODE) ||
        memchr(pl + 48, 0, OTA_VERSION_LEN) == NULL) {
        return reply_err(out, OTA_OP_BEGIN, OTA_ST_BAD_MANIFEST, S.session, seq);
    }
    if (rd16(pl + 6) != OTA_SELF_TARGET) {
        return reply_err(out, OTA_OP_BEGIN, OTA_ST_WRONG_TARGET, S.session, seq);
    }
    if (rd16(pl + 4) != OTA_MANIFEST_FORMAT) {          /* format 2 is for CAN nodes only */
        return reply_err(out, OTA_OP_BEGIN, OTA_ST_BAD_MANIFEST, S.session, seq);
    }
    size = rd32(pl + 8);
    if (size == 0U) {
        return reply_err(out, OTA_OP_BEGIN, OTA_ST_BAD_MANIFEST, S.session, seq);
    }
    if (size > OTA_SLOT_SIZE) {
        return reply_err(out, OTA_OP_BEGIN, OTA_ST_TOO_BIG, S.session, seq);
    }
    if (g_boot_state == OTA_BOOT_TRIAL) {               /* the inactive bank is the rollback image: CONFIRM first */
        return reply_err(out, OTA_OP_BEGIN, OTA_ST_BAD_STATE, S.session, seq);
    }
#if defined(ECU_ROLE_STA)
    if (ota_relay_active()) {                           /* one OTA session at a time: a node update is open */
        return reply_err(out, OTA_OP_BEGIN, OTA_ST_BAD_STATE, S.session, seq);
    }
#endif
    if (S.state != OTA_S_IDLE) {
        if (memcmp(S.manifest, pl, OTA_MANIFEST_LEN) != 0) {
            return reply_err(out, OTA_OP_BEGIN, OTA_ST_BAD_STATE, S.session, seq);
        }
        if (S.state != OTA_S_ERROR) {                   /* same manifest: resume */
            S.last_act_ms = now;
            return reply_blk(out, OTA_OP_BEGIN, OTA_ST_OK, seq);
        }
        if (S.busy) {
            return reply_err(out, OTA_OP_BEGIN, OTA_ST_BUSY, S.session, seq);
        }
        session_reset();                                /* ERROR + same manifest: start over */
    }
    memcpy(S.manifest, pl, OTA_MANIFEST_LEN);
    S.size = size;
    S.units = (size + OTA_UNIT - 1U) / OTA_UNIT;
    S.nsec = (size + OTA_SECTOR_SIZE - 1U) / OTA_SECTOR_SIZE;
    S.done_units = S.contig_units = 0;
    S.seq_counter++;
    S.session = (uint16_t)((now * 2654435761UL) >> 12) ^ (uint16_t)(S.seq_counter * 0x9E37U);
    if (S.session == 0U) {
        S.session = 1U;
    }
    S.state = OTA_S_ERASING;
    S.phase = PH_SIG;
    S.pos = 0;
    S.error = OTA_E_NONE;
    S.abort_req = 0;
    S.last_act_ms = now;
    g_ota_status.sessions++;
    publish();
    return reply_blk(out, OTA_OP_BEGIN, OTA_ST_OK, seq);
}

/* Find the queued slot holding the unit u; NULL if none. */
static const struct slot *queued_slot_for_unit(uint32_t u)
{
    uint32_t off = u * OTA_UNIT;

    for (uint32_t i = 0; i < OTA_QUEUE_SLOTS; i++) {
        const struct slot *s = &S.q[i];

        if (s->used != 0U && off >= s->offset && off < s->offset + s->len) {
            return s;
        }
    }
    return NULL;
}

static uint32_t h_write(const uint8_t *pl, uint32_t plen, uint8_t *out, uint32_t seq, uint32_t now)
{
    uint32_t offset, dlen, u0, nu, nnew = 0, ndup = 0;
    const uint8_t *data;
    const uint8_t *flash = NULL;

    if (plen < 4U + 1U || plen > 4U + OTA_MAX_WRITE) {
        g_ota_status.writes_bad++;
        return reply_err(out, OTA_OP_WRITE, OTA_ST_BAD_REQUEST, S.session, seq);
    }
    if (S.state == OTA_S_ERASING) {
        g_ota_status.writes_busy++;
        S.last_act_ms = now;
        return reply_blk(out, OTA_OP_WRITE, OTA_ST_BUSY, seq);
    }
    if (S.state != OTA_S_READY) {
        g_ota_status.writes_bad++;
        return reply_blk(out, OTA_OP_WRITE, OTA_ST_BAD_STATE, seq);
    }
    S.last_act_ms = now;
    offset = rd32(pl);
    data = pl + 4;
    dlen = plen - 4U;
    if ((offset % OTA_UNIT) != 0U || offset >= S.size || dlen > S.size - offset ||
        ((dlen % OTA_UNIT) != 0U && offset + dlen != S.size)) {
        g_ota_status.writes_bad++;
        return reply_blk(out, OTA_OP_WRITE, OTA_ST_BAD_RANGE, seq);
    }
    u0 = offset / OTA_UNIT;
    nu = (dlen + OTA_UNIT - 1U) / OTA_UNIT;

    /* classify the units: all new, or all already programmed / queued (duplicate) */
    for (uint32_t i = 0; i < nu; i++) {
        uint32_t u = u0 + i;
        uint32_t ub = unit_bytes(u);
        const uint8_t *src = data + i * OTA_UNIT;

        if (bm_get(S.done_bm, u)) {
            if (S.busy) {                               /* the worker may be programming / erasing this bank */
                g_ota_status.writes_busy++;
                return reply_blk(out, OTA_OP_WRITE, OTA_ST_BUSY, seq);
            }
            if (flash == NULL) {
                flash = ota_port_slot_read();
            }
            if (memcmp(flash + u * OTA_UNIT, src, ub) != 0) {
                g_ota_status.writes_bad++;
                return reply_blk(out, OTA_OP_WRITE, OTA_ST_DATA_MISMATCH, seq);
            }
            ndup++;
        } else if (bm_get(S.queued_bm, u)) {
            const struct slot *s = queued_slot_for_unit(u);

            if (s == NULL || memcmp(s->data + (u * OTA_UNIT - s->offset), src, ub) != 0) {
                g_ota_status.writes_bad++;
                return reply_blk(out, OTA_OP_WRITE, OTA_ST_DATA_MISMATCH, seq);
            }
            ndup++;
        } else {
            nnew++;
        }
    }
    if (nnew == 0U) {
        g_ota_status.writes_dup++;
        return reply_blk(out, OTA_OP_WRITE, OTA_ST_OK, seq);
    }
    if (ndup != 0U) {                                   /* straddles programmed and new units: not on the client's grid */
        g_ota_status.writes_bad++;
        return reply_blk(out, OTA_OP_WRITE, OTA_ST_BAD_RANGE, seq);
    }
    for (uint32_t i = 0; i < OTA_QUEUE_SLOTS; i++) {
        struct slot *s = &S.q[i];

        if (s->used == 0U) {
            uint32_t plen16 = (dlen + 15U) & ~15U;

            memcpy(s->data, data, dlen);
            memset(s->data + dlen, 0xFF, plen16 - dlen);
            s->offset = offset;
            s->len = dlen;
            s->plen = plen16;
            s->used = 1;
            for (uint32_t k = 0; k < nu; k++) {
                bm_set(S.queued_bm, u0 + k);
            }
            g_ota_status.writes_ok++;
            return reply_blk(out, OTA_OP_WRITE, OTA_ST_QUEUED, seq);
        }
    }
    g_ota_status.writes_busy++;
    return reply_blk(out, OTA_OP_WRITE, OTA_ST_BUSY, seq);
}

static uint32_t h_verify(uint8_t *out, uint32_t seq, uint32_t now)
{
    S.last_act_ms = now;
    if (S.state == OTA_S_VERIFYING || S.state == OTA_S_VERIFIED) {
        return reply_blk(out, OTA_OP_VERIFY, OTA_ST_OK, seq);
    }
    if (S.state == OTA_S_ERROR && S.error == OTA_E_CRYPTO && !S.busy) {
        S.state = OTA_S_VERIFYING;                      /* mbedTLS failed (heap): retry */
        S.phase = PH_HASH;
        S.pos = 0;
        S.error = OTA_E_NONE;
        publish();
        return reply_blk(out, OTA_OP_VERIFY, OTA_ST_OK, seq);
    }
    if (S.state != OTA_S_READY) {
        return reply_blk(out, OTA_OP_VERIFY, OTA_ST_BAD_STATE, seq);
    }
    if (S.done_units != S.units) {
        return reply_blk(out, OTA_OP_VERIFY, queue_used() != 0U ? OTA_ST_BUSY : OTA_ST_BAD_STATE, seq);
    }
    S.state = OTA_S_VERIFYING;
    S.phase = PH_HASH;
    S.pos = 0;
    publish();
    return reply_blk(out, OTA_OP_VERIFY, OTA_ST_OK, seq);
}

static uint32_t h_commit(uint8_t *out, uint32_t seq, uint32_t now)
{
    S.last_act_ms = now;
    if (S.state == OTA_S_COMMITTING) {
        return reply_blk(out, OTA_OP_COMMIT, OTA_ST_OK, seq);
    }
    if (S.state != OTA_S_VERIFIED) {
        return reply_blk(out, OTA_OP_COMMIT, OTA_ST_BAD_STATE, seq);
    }
    S.state = OTA_S_COMMITTING;
    S.commit_at_ms = now + COMMIT_DELAY_MS;
    publish();
    return reply_blk(out, OTA_OP_COMMIT, OTA_ST_OK, seq);
}

static void boot_store(uint8_t state, uint8_t count)
{
    ota_port_bkp_set(OTA_PORT_BKP_STATE, ((uint32_t)BOOT_MAGIC << 16) | ((uint32_t)state << 8) | count);
}

static uint32_t h_confirm(uint8_t *out, uint32_t seq)
{
    uint32_t n = put_hdr(out, OTA_OP_CONFIRM, OTA_ST_OK, 0, seq);

    if (g_boot_state == OTA_BOOT_TRIAL) {
        g_boot_state = OTA_BOOT_CONFIRMED;
        g_boot_trial = 0;
        boot_store(OTA_BOOT_CONFIRMED, 0);
        publish();
    }
    out[n] = g_boot_state;
    out[n + 1] = g_boot_trial;
    out[n + 2] = 0;
    out[n + 3] = 0;
    return n + 4U;
}

static uint32_t h_abort(uint8_t *out, uint32_t seq)
{
    if (S.state == OTA_S_COMMITTING) {
        return reply_blk(out, OTA_OP_ABORT, OTA_ST_BAD_STATE, seq);
    }
    if (S.state != OTA_S_IDLE) {
        if (S.busy) {
            S.abort_req = 1;                            /* the worker drops the session when its step ends */
        } else {
            session_reset();
        }
    }
    return reply_blk(out, OTA_OP_ABORT, OTA_ST_OK, seq);
}

uint32_t ota_service(const uint8_t *req, uint32_t len, uint8_t *out, uint32_t size)
{
    uint8_t op, target;
    uint16_t session;
    uint32_t seq, now, n;
    const uint8_t *pl;
    uint32_t plen;

    if (len < OTA_HDR_LEN || size < OTA_REPLY_MAX) {
        return 0;
    }
    op = req[0];
    target = req[1];
    session = rd16(req + 2);
    seq = rd32(req + 4);
    pl = req + OTA_HDR_LEN;
    plen = len - OTA_HDR_LEN;
    if (!((op >= OTA_OP_INFO && op <= OTA_OP_ABORT) || (op >= OTA_OP_RELAY_FIRST && op <= OTA_OP_RELAY_LAST))) {
        return 0;                                       /* includes replies (bit 7) and the poller's JSON */
    }
    if (target == 0U && op >= OTA_OP_RELAY_FIRST) {
        return put_hdr(out, op, OTA_ST_NOT_SUPPORTED, session, seq);
    }
    if (target > 16U) {
        return put_hdr(out, op, OTA_ST_BAD_REQUEST, session, seq);
    }
    if (target != 0U) {                                 /* CAN node relay (vehicle ECU only) */
#if defined(ECU_ROLE_STA)
        if (op >= OTA_OP_RELAY_FIRST) {
            return put_hdr(out, op, OTA_ST_NOT_SUPPORTED, session, seq);
        }
        ota_port_lock();
        n = ota_relay_service(target - 1U, op, session, seq, pl, plen, out, ota_port_now_ms());
        ota_port_unlock();
        return n;
#else
        return put_hdr(out, op, OTA_ST_NOT_SUPPORTED, session, seq);
#endif
    }

    ota_port_lock();
    now = ota_port_now_ms();
    expire_check(now);
    switch (op) {
    case OTA_OP_INFO:
        n = h_info(out, seq, now);
        break;
    case OTA_OP_CONFIRM:
        n = h_confirm(out, seq);
        break;
    case OTA_OP_BEGIN:
        n = h_begin(pl, plen, out, seq, now);
        break;
    case OTA_OP_STATUS:
        if (session != 0U && (S.state == OTA_S_IDLE || session != S.session)) {
            n = reply_err(out, op, OTA_ST_BAD_SESSION, S.session, seq);
        } else {
            if (S.state != OTA_S_IDLE && session != 0U) {
                S.last_act_ms = now;
            }
            n = reply_blk(out, op, OTA_ST_OK, seq);
        }
        break;
    case OTA_OP_ABORT:
        if (session != 0U && S.state != OTA_S_IDLE && session != S.session) {
            n = reply_err(out, op, OTA_ST_BAD_SESSION, S.session, seq);
        } else {
            n = h_abort(out, seq);
        }
        break;
    case OTA_OP_WRITE:
    case OTA_OP_VERIFY:
    case OTA_OP_COMMIT:
        if (S.state == OTA_S_IDLE || session != S.session) {
            n = reply_err(out, op, OTA_ST_BAD_SESSION, S.session, seq);
        } else if (op == OTA_OP_WRITE) {
            n = h_write(pl, plen, out, seq, now);
        } else if (op == OTA_OP_VERIFY) {
            n = h_verify(out, seq, now);
        } else {
            n = h_commit(out, seq, now);
        }
        break;
    default:
        n = put_hdr(out, op, OTA_ST_NOT_SUPPORTED, session, seq);
        break;
    }
    ota_port_unlock();
    return n;
}

/* ---- OTA thread work ---- */

/* End of a step, lock held: publish the outcome, honour an ABORT that arrived meanwhile. */
static void step_done(void)
{
    S.busy = 0;
    if (S.abort_req) {
        session_reset();
    } else {
        publish();
    }
}

/* Erase-selection self-test and erase of sector PROBE_SECTOR; returns 0 and sets S.bksel_mode, or an OTA_E_*. */
static uint8_t bksel_probe(void)
{
    static const uint8_t marker[16] = {
        SELF_TEST_PATTERN, SELF_TEST_PATTERN, SELF_TEST_PATTERN, SELF_TEST_PATTERN,
        SELF_TEST_PATTERN, SELF_TEST_PATTERN, SELF_TEST_PATTERN, SELF_TEST_PATTERN,
        SELF_TEST_PATTERN, SELF_TEST_PATTERN, SELF_TEST_PATTERN, SELF_TEST_PATTERN,
        SELF_TEST_PATTERN, SELF_TEST_PATTERN, SELF_TEST_PATTERN, SELF_TEST_PATTERN };
    const uint32_t off = PROBE_SECTOR * OTA_SECTOR_SIZE;
    uint32_t running_limit = 0x08000000UL + PROBE_SECTOR * OTA_SECTOR_SIZE;

    if (ota_port_running_image_end() > running_limit) {
        return OTA_E_BKSEL;                             /* a wrong guess could erase running code */
    }
    if (all_ff(ota_port_slot_read() + off, OTA_SECTOR_SIZE) && ota_port_program(off, marker, 16) != 0) {
        return OTA_E_PROGRAM;
    }
    for (uint32_t mode = 1; mode <= 2U; mode++) {
        if (ota_port_erase_sector(PROBE_SECTOR, mode) != 0) {
            return OTA_E_ERASE;
        }
        if (all_ff(ota_port_slot_read() + off, OTA_SECTOR_SIZE)) {
            S.bksel_mode = (uint8_t)mode;
            return 0;
        }
    }
    return OTA_E_BKSEL;
}

static void step_erasing(void)
{
    uint8_t err = 0;
    uint32_t pos = S.pos;
    uint8_t phase = S.phase;
    uint32_t next_pos = pos;
    uint8_t next_phase = phase;

    switch (phase) {
    case PH_SIG:
        err = ota_verify_manifest(S.manifest);
        if (err == 0U && !ota_port_exec_ok()) {
            err = OTA_E_EXEC_ADDR;
        }
        next_phase = PH_PROBE;
        break;
    case PH_PROBE:
        err = (S.bksel_mode != 0U) ? 0U : bksel_probe();
        next_phase = PH_ERASE;
        next_pos = 0;
        break;
    case PH_ERASE:
        if (!ota_port_exec_ok() || pos >= OTA_SLOT_SECTORS || pos >= S.nsec) {
            err = OTA_E_EXEC_ADDR;
        } else if (ota_port_erase_sector(pos, S.bksel_mode) != 0) {
            err = OTA_E_ERASE;
        }
        next_pos = pos + 1U;
        if (next_pos >= S.nsec) {
            next_phase = PH_BLANK;
            next_pos = 0;
        }
        break;
    default: {                                          /* PH_BLANK */
        const uint8_t *f = ota_port_slot_read();
        uint32_t total = S.nsec * OTA_SECTOR_SIZE;
        uint32_t n = total - pos < BLANK_STEP ? total - pos : BLANK_STEP;

        if (!all_ff(f + pos, n)) {
            err = OTA_E_NOT_BLANK;
        }
        next_pos = pos + n;
        break;
    }
    }

    ota_port_lock();
    if (err != 0U) {
        fail(err);
    } else if (phase == PH_BLANK && next_pos >= S.nsec * OTA_SECTOR_SIZE) {
        S.state = OTA_S_READY;
        S.last_act_ms = ota_port_now_ms();
    } else {
        S.phase = next_phase;
        S.pos = next_pos;
    }
    step_done();
    ota_port_unlock();
}

static void step_program(struct slot *s)
{
    uint8_t err = 0;
    int rc;

    rc = ota_port_program(s->offset, s->data, s->plen);
    if (rc != 0) {
        err = OTA_E_PROGRAM;
    } else if (memcmp(ota_port_slot_read() + s->offset, s->data, s->plen) != 0) {
        err = OTA_E_READBACK;
    }

    ota_port_lock();
    if (err != 0U) {
        fail(err);
    } else if (!S.abort_req && S.state == OTA_S_READY) {
        uint32_t u0 = s->offset / OTA_UNIT;
        uint32_t nu = (s->len + OTA_UNIT - 1U) / OTA_UNIT;

        for (uint32_t k = 0; k < nu; k++) {
            bm_set(S.done_bm, u0 + k);
            bm_clr(S.queued_bm, u0 + k);
            S.done_units++;
        }
        while (S.contig_units < S.units && bm_get(S.done_bm, S.contig_units)) {
            S.contig_units++;
        }
        g_ota_status.bytes_programmed += s->len;
        s->used = 0;
    }
    step_done();
    ota_port_unlock();
}

static int image_sane(const uint8_t *f)
{
    uint32_t sp = rd32(f);
    uint32_t reset = rd32(f + 4);

    return sp >= 0x20000000UL && sp <= 0x20000000UL + 640UL * 1024UL && (reset & 1U) != 0U &&
           (reset & ~1UL) >= 0x08000000UL && (reset & ~1UL) < 0x08000000UL + S.size;
}

static void step_verifying(void)
{
    uint8_t err = 0;
    uint8_t phase = S.phase;
    uint32_t pos = S.pos;
    uint32_t next_pos = pos;
    uint8_t next_phase = phase;

    if (phase == PH_HASH) {
        uint32_t n = S.size - pos < HASH_STEP ? S.size - pos : HASH_STEP;

        if (pos == 0U) {
            mbedtls_sha256_init(&S.sha);
            if (mbedtls_sha256_starts(&S.sha, 0) != 0) {
                err = OTA_E_CRYPTO;
            }
        }
        if (err == 0U && mbedtls_sha256_update(&S.sha, ota_port_slot_read() + pos, n) != 0) {
            err = OTA_E_CRYPTO;
        }
        next_pos = pos + n;
        if (err == 0U && next_pos >= S.size) {
            uint8_t digest[32];

            if (mbedtls_sha256_finish(&S.sha, digest) != 0) {
                err = OTA_E_CRYPTO;
            } else if (memcmp(digest, S.manifest + 16, 32) != 0) {
                err = OTA_E_HASH;
            }
            next_phase = PH_CHECK;
        }
        if (err != 0U || next_phase == PH_CHECK) {
            mbedtls_sha256_free(&S.sha);
        }
    } else {                                            /* PH_CHECK */
        if (!image_sane(ota_port_slot_read())) {
            err = OTA_E_BAD_IMAGE;
        } else {
            err = ota_verify_manifest(S.manifest);
        }
    }

    ota_port_lock();
    if (err != 0U) {
        fail(err);
    } else if (phase == PH_CHECK) {
        S.state = OTA_S_VERIFIED;
        S.last_act_ms = ota_port_now_ms();
    } else {
        S.phase = next_phase;
        S.pos = next_pos;
    }
    step_done();
    ota_port_unlock();
}

static void step_commit(void)
{
    const char *ver = (const char *)S.manifest + 48;
    uint32_t guard = version_guard(ver);
    int rc;

    ota_port_bkp_set(OTA_PORT_BKP_GUARD, guard);
    ota_port_bkp_set(OTA_PORT_BKP_SWAPFAIL, 0);
    boot_store(OTA_BOOT_TRIAL, 0);
    rc = ota_port_swap_toggle();
    if (rc == 0) {
        g_ota_status.commits++;
        ota_port_reset();                               /* does not return on the target */
    }
    ota_port_lock();
    if (rc != 0) {
        boot_store(g_boot_state, g_boot_trial);
        fail(OTA_E_SWAP);
    } else {
        S.committed = 1;
    }
    step_done();
    ota_port_unlock();
}

int ota_own_active(void)
{
    return S.state != OTA_S_IDLE;
}

static int own_worker_step(void)
{
    struct slot *job = NULL;
    uint8_t state;
    uint32_t now;

    ota_port_lock();
    now = ota_port_now_ms();
    expire_check(now);
    state = S.state;
    if (S.busy || state == OTA_S_IDLE || state == OTA_S_ERROR || state == OTA_S_VERIFIED ||
        (state == OTA_S_COMMITTING && (S.committed || (int32_t)(now - S.commit_at_ms) < 0))) {
        ota_port_unlock();
        return 0;
    }
    if (state == OTA_S_READY) {
        for (uint32_t i = 0; i < OTA_QUEUE_SLOTS; i++) {
            if (S.q[i].used == 1U) {
                job = &S.q[i];
                break;
            }
        }
        if (job == NULL) {
            ota_port_unlock();
            return 0;
        }
        job->used = 2;
    }
    S.busy = 1;
    ota_port_unlock();

    switch (state) {
    case OTA_S_ERASING:   step_erasing();   break;
    case OTA_S_READY:     step_program(job); break;
    case OTA_S_VERIFYING: step_verifying(); break;
    default:              step_commit();    break;
    }
    return 1;
}

int ota_worker_step(void)
{
    if (own_worker_step()) {
        return 1;
    }
#if defined(ECU_ROLE_STA)
    return ota_relay_worker_step();
#else
    return 0;
#endif
}

/* ---- boot state ---- */

void ota_boot_early(void)
{
    uint32_t rec = ota_port_bkp_get(OTA_PORT_BKP_STATE);
    uint8_t state = OTA_BOOT_CONFIRMED, count = 0;

    ota_port_wdg_start();
    if ((rec >> 16) == BOOT_MAGIC) {
        state = (uint8_t)(rec >> 8);
        count = (uint8_t)rec;
    }
    if (state == OTA_BOOT_TRIAL) {
        if (ota_port_bkp_get(OTA_PORT_BKP_GUARD) != version_guard(ota_fwinfo.version)) {
            state = OTA_BOOT_CONFIRMED;                 /* not the image that was committed (reflashed by a probe, ...) */
            count = 0;
        } else {
            count++;
            if (count > OTA_TRIAL_MAX_BOOTS) {          /* never confirmed: back to the previous bank */
                boot_store(OTA_BOOT_CONFIRMED, 0);
                g_boot_state = OTA_BOOT_CONFIRMED;
                g_boot_trial = 0;
                g_ota_status.rollbacks++;
                (void)ota_port_swap_toggle();
                ota_port_reset();
                return;
            }
        }
    } else {
        state = OTA_BOOT_CONFIRMED;
        count = 0;
    }
    boot_store(state, count);
    g_boot_state = state;
    g_boot_trial = count;
    publish();
}

void ota_watchdog_service(void)
{
    if (g_boot_state == OTA_BOOT_TRIAL && ota_port_now_ms() >= OTA_TRIAL_TIMEOUT_MS) {
        ota_port_reset();                               /* not confirmed in time: counts as a trial */
        return;
    }
    ota_port_wdg_kick();
}
