/*
 * Simulator only: a BNO086 on I2C address 0x4A with RST on PIN_MISO and INT on PIN_MOSI (never built into the
 * firmware). It speaks SHTP like the chip:
 *   RST low, then high: the chip boots for 100 ms, then INT goes low and it sends an advertisement (channel 0, 284
 *   bytes, so the driver must read it in pieces) and "reset complete" (channel 1). It answers a product ID request
 *   and "set feature" on channel 2. Enabled sensors send reports on channel 3 (a 0xFB timebase, then accelerometer
 *   0x01, gyroscope 0x02, linear acceleration 0x04, rotation vector 0x05) at the requested interval.
 *   INT stays low while a packet waits. A 4 byte read only shows the header and does not take the packet. A full read
 *   in the same millisecond as that peek returns zeros, like the real chip.
 * The motion is a slow circle (5 m/s, 100 m radius) with a little vibration.
 *
 * Faults, for testing the driver: environment variable SIM_BNO
 *   absent  nobody answers on the bus
 *   nack    one transfer in ten gets a NACK
 *   dies    at 3 s the chip stops sending reports until a hardware reset (RST low, then high)
 */
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "sim.h"

#define ADDR            0x4AU
#define BOOT_MS         100U
#define QUEUE_LEN       32U
#define CARGO_MAX       300U
#define ADVERT_BYTES    280U
#define DIES_AT_MS      3000U
#define NACK_ONE_IN     10U
#define CH_COUNT        6U
#define PART_NUMBER     10004095UL

#define RADIUS_M        100.0
#define SPEED_MPS       5.0
#define GRAVITY         9.81
#define HEADING_ACC_RAD 0.026       /* about 1.5 degrees */

enum fault { FAULT_NONE, FAULT_ABSENT, FAULT_NACK, FAULT_DIES };

struct packet {
    uint8_t  channel, seq;
    uint16_t len;                   /* cargo bytes */
    uint16_t sent;                  /* cargo bytes the host has read so far */
    uint8_t  cargo[CARGO_MAX];
};

struct feature {
    uint8_t  id;
    uint8_t  seq;
    uint32_t interval_ms;           /* 0 = off */
    uint32_t next_ms;
};

static struct packet queue[QUEUE_LEN];
static uint32_t q_head, q_tail;
static uint8_t chan_seq[CH_COUNT];
static struct feature features[4] = { { 0x01U, 0U, 0U, 0U }, { 0x02U, 0U, 0U, 0U }, { 0x04U, 0U, 0U, 0U },
                                      { 0x05U, 0U, 0U, 0U } };
static enum fault fault;
static uint32_t now_ms;
static uint32_t boot_done_ms = BOOT_MS;    /* powered up with the MCU, like the real board */
static bool booting = true, in_reset, dead, died_once, peeked;
static uint32_t peek_ms;
static uint32_t rng = 12345U;

static bool queue_empty(void)
{
    return q_head == q_tail;
}

static void queue_clear(void)
{
    q_head = q_tail = 0U;
}

static struct packet *queue_add(uint8_t channel, const uint8_t *cargo, uint16_t len)
{
    struct packet *p;

    if (q_tail - q_head >= QUEUE_LEN || len > CARGO_MAX) {
        return NULL;                /* the chip's FIFO is full: the newest data is lost */
    }
    p = &queue[q_tail++ % QUEUE_LEN];
    p->channel = channel;
    p->seq = chan_seq[channel]++;
    p->len = len;
    p->sent = 0U;
    memcpy(p->cargo, cargo, len);
    return p;
}

static void put16(uint8_t *d, int32_t v)
{
    d[0] = (uint8_t)v;
    d[1] = (uint8_t)(v >> 8);
}

static void put32(uint8_t *d, uint32_t v)
{
    put16(d, (int32_t)(v & 0xFFFFU));
    put16(d + 2, (int32_t)(v >> 16));
}

static int32_t q_fixed(double v, double scale)
{
    double x = v * scale;

    return (int32_t)lround((x > 32767.0) ? 32767.0 : (x < -32768.0) ? -32768.0 : x);
}

static void stop_everything(void)
{
    queue_clear();
    peeked = false;
    for (uint32_t i = 0; i < 4U; i++) {
        features[i].interval_ms = 0U;
    }
}

static void power_up_packets(void)
{
    uint8_t advert[ADVERT_BYTES];
    const uint8_t reset_complete[1] = { 0x01U };

    for (uint32_t i = 0; i < sizeof(advert); i++) {
        advert[i] = (uint8_t)(i * 7U + 3U);     /* the content does not matter, only the size */
    }
    advert[0] = 0x00U;
    queue_add(0U, advert, sizeof(advert));
    queue_add(1U, reset_complete, 1U);
}

/* One report of a feature at time t (seconds), appended to buf at n. Returns the new n. */
static uint32_t add_report(uint8_t *buf, uint32_t n, struct feature *f, double t)
{
    double centripetal = SPEED_MPS * SPEED_MPS / RADIUS_M;
    double omega = SPEED_MPS / RADIUS_M;                                    /* rad/s */
    double vx = 0.3 * sin(t * 40.0), vy = 0.2 * sin(t * 25.0 + 1.0), vz = 0.2 * sin(t * 31.0 + 2.0);
    uint8_t *r = &buf[n];

    memset(r, 0, 14U);
    r[0] = f->id;
    r[1] = f->seq++;
    r[2] = 3U;                      /* accuracy: high */
    switch (f->id) {
    case 0x01U:
        put16(&r[4], q_fixed(vx, 256.0));
        put16(&r[6], q_fixed(centripetal + vy, 256.0));
        put16(&r[8], q_fixed(GRAVITY + vz, 256.0));
        return n + 10U;
    case 0x04U:
        put16(&r[4], q_fixed(vx, 256.0));
        put16(&r[6], q_fixed(centripetal + vy, 256.0));
        put16(&r[8], q_fixed(vz, 256.0));
        return n + 10U;
    case 0x02U:
        put16(&r[8], q_fixed(omega, 512.0));        /* turning about z, in rad/s */
        return n + 10U;
    default:                        /* rotation vector: i, j, k, real, accuracy; the heading follows the circle */
        put16(&r[8], q_fixed(sin(omega * t / 2.0), 16384.0));
        put16(&r[10], q_fixed(cos(omega * t / 2.0), 16384.0));
        put16(&r[12], q_fixed(HEADING_ACC_RAD, 4096.0));
        return n + 14U;
    }
}

static void send_reports(void)
{
    uint8_t buf[CARGO_MAX];
    uint32_t n = 5U;
    bool any = false;

    buf[0] = 0xFBU;                 /* timebase: no delay */
    put32(&buf[1], 0U);
    for (uint32_t i = 0; i < 4U; i++) {
        struct feature *f = &features[i];

        if (f->interval_ms != 0U && now_ms >= f->next_ms) {
            n = add_report(buf, n, f, (double)f->next_ms / 1000.0);
            f->next_ms += f->interval_ms;
            any = true;
        }
    }
    if (any) {
        queue_add(3U, buf, (uint16_t)n);
    }
}

static void on_tick(uint32_t ms)
{
    now_ms = ms;
    if (fault == FAULT_ABSENT || in_reset) {
        return;
    }
    if (booting) {
        if (ms >= boot_done_ms) {
            booting = false;
            power_up_packets();
        }
        return;
    }
    if (fault == FAULT_DIES && !died_once && ms >= DIES_AT_MS) {
        dead = true;                /* hangs until a hardware reset */
        died_once = true;
        stop_everything();
    }
    if (!dead) {
        send_reports();
    }
}

static void on_pin_write(enum node_pin pin, bool level)
{
    if (pin != PIN_MISO || fault == FAULT_ABSENT) {     /* RST */
        return;
    }
    if (!level) {
        in_reset = true;
        booting = false;
        stop_everything();
    } else if (in_reset) {
        in_reset = false;
        booting = true;
        dead = false;
        boot_done_ms = now_ms + BOOT_MS;
    }
}

static bool on_pin_read(enum node_pin pin, bool *level)
{
    if (pin != PIN_MOSI || fault == FAULT_ABSENT) {     /* INT */
        return false;
    }
    *level = in_reset || booting || queue_empty();      /* low = a packet waits */
    return true;
}

static void on_host_packet(uint8_t channel, const uint8_t *c, uint32_t n)
{
    if (channel != 2U || n == 0U) {
        return;
    }
    if (c[0] == 0xF9U) {            /* product ID request */
        uint8_t resp[16] = { 0xF8U, 0U, 3U, 2U };

        put32(&resp[4], PART_NUMBER);
        put32(&resp[8], 1234U);
        queue_add(2U, resp, sizeof(resp));
    } else if (c[0] == 0xFDU && n >= 17U) {     /* set feature: id, flags, sensitivity, interval us, ... */
        uint8_t resp[17];
        uint32_t interval_us = (uint32_t)c[5] | ((uint32_t)c[6] << 8) | ((uint32_t)c[7] << 16) |
                               ((uint32_t)c[8] << 24);

        for (uint32_t i = 0; i < 4U; i++) {
            if (features[i].id == c[1]) {
                features[i].interval_ms = (interval_us + 500U) / 1000U;
                features[i].next_ms = now_ms + features[i].interval_ms;
            }
        }
        memcpy(resp, c, sizeof(resp));
        resp[0] = 0xFCU;            /* get feature response: the chip repeats what it was told */
        queue_add(2U, resp, sizeof(resp));
    }
}

static void fill_header(uint8_t *rx, const struct packet *p)
{
    uint32_t left = (uint32_t)p->len - p->sent;
    uint32_t total = left + 4U;

    put16(rx, (int32_t)((p->sent > 0U) ? (total | 0x8000U) : total));     /* continuation pieces have bit 15 */
    rx[2] = p->channel;
    rx[3] = p->seq;
}

static bool on_i2c(uint8_t addr, const uint8_t *tx, size_t ntx, uint8_t *rx, size_t nrx)
{
    if (addr != ADDR || fault == FAULT_ABSENT || in_reset || booting) {
        return false;
    }
    rng = rng * 1664525U + 1013904223U;
    if (fault == FAULT_NACK && (rng >> 16) % NACK_ONE_IN == 0U) {
        return false;
    }
    if (ntx >= 4U) {                /* a host packet: length (2), channel, sequence, cargo */
        uint32_t len = ((uint32_t)tx[0] | ((uint32_t)tx[1] << 8)) & 0x7FFFU;

        if (len > ntx) {
            len = (uint32_t)ntx;
        }
        if (!dead && len > 4U) {
            on_host_packet(tx[2], &tx[4], len - 4U);
        }
        return true;
    }
    if (nrx == 0U || dead || queue_empty()) {
        return true;                /* nothing to say: zeros (length 0 = no packet) */
    }
    struct packet *p = &queue[q_head % QUEUE_LEN];

    if (nrx == 4U) {                /* header only: the packet stays */
        peeked = true;
        peek_ms = now_ms;
        fill_header(rx, p);
        return true;
    }
    if (peeked && peek_ms == now_ms && p->sent == 0U) {
        peeked = false;             /* the chip is not ready yet: this read gives zeros and takes nothing */
        return true;
    }
    peeked = false;
    fill_header(rx, p);
    uint32_t take = (uint32_t)p->len - p->sent;

    if (take > nrx - 4U) {
        take = (uint32_t)nrx - 4U;
    }
    memcpy(&rx[4], &p->cargo[p->sent], take);
    p->sent = (uint16_t)(p->sent + take);
    if (p->sent >= p->len) {
        q_head++;
    }
    return true;
}

static const struct sim_device bno086 = {
    .name = "bno086",
    .tick = on_tick,
    .i2c = on_i2c,
    .pin_read = on_pin_read,
    .pin_write = on_pin_write,
};

static void __attribute__((constructor)) register_device(void)
{
    const char *mode = getenv("SIM_BNO");

    if (mode != NULL) {
        fault = (strcmp(mode, "absent") == 0) ? FAULT_ABSENT : (strcmp(mode, "nack") == 0) ? FAULT_NACK :
                (strcmp(mode, "dies") == 0) ? FAULT_DIES : FAULT_NONE;
    }
    sim_device_add(&bno086);
}
