/*
 * Host test of node_sched.c with 32 registered channels: which frame goes out next, how fair it is, and how the
 * channel descriptions (DESC) are paced. Run by "./node check", or by hand:
 *   gcc -std=gnu11 -g -Wall -Wextra -fsanitize=address,undefined -I harness/Inc -I common/Inc -DCAN_NODE_ID=3 \
 *       harness/sim/test_sched.c harness/Src/node_sched.c harness/Src/node_common.c common/Src/can_channels.c \
 *       -lm -o /tmp/test_sched && /tmp/test_sched
 */
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "can_proto.h"
#include "node_port.h"

static uint32_t now;

uint32_t node_millis(void) { return now; }
void node_port_log_line(const char *line, size_t len) { fprintf(stderr, "log: %.*s\n", (int)len, line); }
void node_port_can_send(uint32_t channel, const uint8_t data[8]) { node_sched_put_channel(channel, data); }
void node_port_channel_added(uint32_t channel) { (void)channel; }
void node_port_telemetry_send(uint32_t type, const uint8_t data[8]) { node_sched_put_telemetry(type, data); }
bool node_port_is_static(const void *p, size_t len) { (void)p; (void)len; return true; }
uint32_t node_port_lock(void) { return 0; }
void node_port_unlock(uint32_t state) { (void)state; }

/* The channels: names ch00..ch31, the number of fields and their types vary so the descriptions have 1 to 8+ pieces. */
static char names[NODE_CHANNELS][8];
static struct node_field fields[NODE_CHANNELS][2];
static uint32_t pieces_total;
static uint32_t active;                     /* channels 0..active-1 are registered */

static void register_channel(uint32_t c)
{
    snprintf(names[c], sizeof(names[c]), "ch%02u", (unsigned)c);
    fields[c][0] = (struct node_field){ "value", "unit", NODE_F32, 0 };
    fields[c][1] = (struct node_field){ "second", (c % 2U) ? "m/s" : "", (c % 3U) ? NODE_I16 : NODE_U32, 0.5f };
    assert(node_channel(c, names[c], fields[c], 2));
}

static uint32_t desc_pieces(uint32_t c)
{
    struct can_ch_desc d;
    uint8_t enc[CAN_CH_DESC_MAX];

    assert(node_channel_desc(c, &d));
    return can_ch_pieces(can_ch_encode(&d, enc));
}

/* ---- a model of the receiver: collects pieces per channel, checks the finished descriptions ---- */

static uint8_t rx_buf[NODE_CHANNELS][CAN_CH_DESC_MAX + 5];
static uint64_t rx_seen[NODE_CHANNELS];
static uint32_t rx_done[NODE_CHANNELS];

static void receive_piece(const uint8_t *d)
{
    uint32_t c = d[0], k = d[1], total = d[2], np = can_ch_pieces(total);
    struct can_ch_desc got, want;

    assert(c < NODE_CHANNELS && np != 0U && k < np);
    memcpy(&rx_buf[c][k * 5U], d + 3, 5U);
    rx_seen[c] |= 1ULL << k;
    if (rx_seen[c] == ((1ULL << np) - 1ULL)) {
        rx_seen[c] = 0;
        assert(can_ch_decode(&got, rx_buf[c], total));
        assert(node_channel_desc(c, &want));
        assert(memcmp(&got, &want, sizeof(got)) == 0);
        rx_done[c]++;
    }
}

/* ---- a bus model: runs the scheduler one ms at a time and checks the rules on every frame ---- */

struct model {
    uint32_t last_ms[NODE_CHANNELS];
    bool     ever[NODE_CHANNELS];
    bool     pending[NODE_CHANNELS];
    uint32_t sent[NODE_CHANNELS];
    uint32_t tel_sent;
    uint32_t desc_sent;
    uint32_t last_desc_ms;
    bool     any_desc;
    uint32_t max_wait;                      /* longest time a value waited for a free slot beyond its gap */
};
static struct model m;

static bool channel_due(uint32_t c)
{
    return m.pending[c] && (!m.ever[c] || now - m.last_ms[c] >= NODE_CAN_MIN_GAP_MS);
}

static void put(uint32_t c, uint32_t v)
{
    uint8_t d[8] = { (uint8_t)v, (uint8_t)(v >> 8), 0, 0, 0, 0, 0, 0 };

    node_sched_put_channel(c, d);
    m.pending[c] = true;
}

/* One pass. gaps: called with the DESC spacing so the caller can check it. Returns the frame kind or -1 if none. */
static int step(uint32_t *desc_gap)
{
    struct node_frame f;
    bool any_due = false;

    for (uint32_t c = 0; c < NODE_CHANNELS; c++) {
        any_due = any_due || channel_due(c);
    }
    if (desc_gap != NULL) {
        *desc_gap = 0;
    }
    if (!node_sched_next(now, &f)) {
        assert(!any_due || 0);              /* nothing may be left undone: a due channel always gets the pass */
        return -1;
    }
    if (f.kind == NODE_FRAME_DATA) {
        uint32_t c = f.index;

        assert(c < NODE_CHANNELS && f.id == can_ch_data_id(c, CAN_NODE_ID) && channel_due(c));
        assert(!m.ever[c] || now - m.last_ms[c] >= NODE_CAN_MIN_GAP_MS);    /* at most one frame per channel per 10 ms */
        m.ever[c] = true;
        m.last_ms[c] = now;
        m.pending[c] = false;
        m.sent[c]++;
    } else if (f.kind == NODE_FRAME_DESC) {
        assert(!any_due);                   /* a description never takes the place of data */
        assert(f.id == can_ch_desc_id(CAN_NODE_ID));
        if (desc_gap != NULL && m.any_desc) {
            *desc_gap = now - m.last_desc_ms;
        }
        m.any_desc = true;
        m.last_desc_ms = now;
        m.desc_sent++;
        receive_piece(f.data);
    } else {
        m.tel_sent++;
    }
    return (int)f.kind;
}

static void reset_model(void)
{
    memset(&m, 0, sizeof(m));
}

/* ---- the tests ---- */

/* Overload: all 31 channels get a new value every ms. The bus cannot carry them all: they must share it equally. */
static void test_overload_is_fair(void)
{
    uint32_t min = 0xFFFFFFFFU, max = 0;
    int last_kind = -1;

    reset_model();
    now += 1000;
    for (uint32_t k = 0; k < 3200U; k++, now++) {
        for (uint32_t c = 0; c < active; c++) {
            put(c, now);
        }
        int kind = step(NULL);

        assert(kind == NODE_FRAME_DATA);    /* one frame every pass, always data */
        last_kind = kind;
    }
    (void)last_kind;
    for (uint32_t c = 0; c < active; c++) {
        min = (m.sent[c] < min) ? m.sent[c] : min;
        max = (m.sent[c] > max) ? m.sent[c] : max;
    }
    printf("overload, 31 channels, 3.2 s: frames per channel %u..%u, descriptions %u\n", (unsigned)min, (unsigned)max,
           (unsigned)m.desc_sent);
    assert(max - min <= 1U);                /* round robin: every channel got the same share */
    assert(min >= 99U && m.desc_sent == 0U);
}

/* Telemetry goes before channel data, lowest type first. */
static void test_telemetry_first(void)
{
    uint8_t d[8] = { 9, 0, 0, 0, 0, 0, 0, 0 };
    struct node_frame f;

    reset_model();
    now += 1000;
    for (uint32_t c = 0; c < active; c++) {
        put(c, 1);
    }
    node_sched_put_telemetry(CAN_DATA_IMU_STAT, d);
    node_sched_put_telemetry(CAN_DATA_GPS_POS, d);
    node_sched_put_telemetry(CAN_DATA_HB, d);
    assert(node_sched_next(now, &f) && f.kind == NODE_FRAME_TELEMETRY && f.index == CAN_DATA_HB &&
           f.id == can_data_id(CAN_DATA_HB, CAN_NODE_ID));
    assert(node_sched_next(now, &f) && f.kind == NODE_FRAME_TELEMETRY && f.index == CAN_DATA_GPS_POS);
    assert(node_sched_next(now, &f) && f.kind == NODE_FRAME_TELEMETRY && f.index == CAN_DATA_IMU_STAT);
    uint32_t seen = 0, prev = 0;                                                      /* then the channels, in turn */
    for (uint32_t i = 0; i < active; i++) {
        assert(node_sched_next(now, &f) && f.kind == NODE_FRAME_DATA);
        assert(i == 0U || f.index == (prev + 1U) % active);                            /* from where it stopped */
        assert(((seen >> f.index) & 1U) == 0U);
        seen |= 1U << f.index;
        prev = f.index;
        m.sent[f.index]++;
    }
    assert(seen == (1U << active) - 1U);                                              /* nobody was left out */
    /* the telemetry gap is 5 ms: a new value of the same type waits */
    node_sched_put_telemetry(CAN_DATA_GPS_POS, d);
    assert(!node_sched_next(now + 1, &f) || f.kind != NODE_FRAME_TELEMETRY);
    assert(node_sched_next(now + NODE_TELEMETRY_GAP_MS, &f) && f.kind == NODE_FRAME_TELEMETRY);
    /* nothing is left: the next frames are descriptions or nothing, never stale data */
    for (uint32_t t = now + 1; t < now + 40U; t++) {
        if (node_sched_next(t, &f)) {
            assert(f.kind == NODE_FRAME_DESC);
        }
    }
    now += 100;
    for (uint32_t c = 0; c < active; c++) {                                    /* leave nothing pending */
        m.pending[c] = false;
    }
}

/* Light load: every channel sends 10 times a second. The descriptions fit in between, paced by the contract. */
static void test_desc_pacing(void)
{
    uint32_t t0, gap, n = 0, max_gap_fast = 0, min_gap_slow = 0xFFFFFFFFU, per_round = pieces_total;

    reset_model();
    memset(rx_done, 0, sizeof(rx_done));
    memset(rx_seen, 0, sizeof(rx_seen));
    now += 1000;
    t0 = now;
    for (uint32_t k = 0; k < 20000U; k++, now++) {
        if ((now - t0) % 100U % 3U == 0U && (now - t0) % 100U / 3U < active) {
            put((now - t0) % 100U / 3U, now);   /* channel c gets a new value at 3 c ms of every 100 ms */
        }
        int kind = step(&gap);

        if (kind != NODE_FRAME_DESC) {
            continue;
        }
        if (n != 0U && n < 2U * per_round) {                /* gap before piece n: pieces 1 .. 2 rounds - 1 are fast */
            assert(gap >= CAN_CH_DESC_FAST_MS && gap <= CAN_CH_DESC_FAST_MS + 1U);
            max_gap_fast = (gap > max_gap_fast) ? gap : max_gap_fast;
        } else if (n != 0U) {                               /* then every piece is 100 ms after the one before */
            assert(gap >= CAN_CH_DESC_SLOW_MS && gap <= CAN_CH_DESC_SLOW_MS + 1U);
            min_gap_slow = (gap < min_gap_slow) ? gap : min_gap_slow;
        }
        n++;
    }
    printf("light load, 31 channels at 10 Hz, 20 s: 2 rounds = %u pieces at 20 ms (max gap %u ms), then 100 ms (min "
           "gap %u ms); data frames per channel %u\n", (unsigned)(2U * per_round), (unsigned)max_gap_fast,
           (unsigned)min_gap_slow, (unsigned)m.sent[0]);
    assert(n > 2U * per_round + 50U);
    for (uint32_t c = 0; c < active; c++) {
        assert(rx_done[c] >= 2U);           /* every description arrived whole at least twice (the fast rounds) */
        assert(m.sent[c] >= 195U);          /* 10 Hz for 20 s: nothing was held back */
    }
    for (uint32_t c = 0; c < active; c++) {
        m.pending[c] = false;
    }
}

/* A new registration starts the fast rounds again, and the new channel is described within the first of them. */
static void test_new_registration(void)
{
    uint32_t gap, start, done_at = 0, fast_gaps = 0;

    reset_model();
    memset(rx_seen, 0, sizeof(rx_seen));
    memset(rx_done, 0, sizeof(rx_done));
    now += 5000;                            /* the slow phase has long begun */
    for (uint32_t k = 0; k < 400U; k++, now++) {
        (void)step(&gap);                   /* only descriptions now, spaced 100 ms apart */
        if (gap != 0U) {
            assert(gap >= CAN_CH_DESC_SLOW_MS);
        }
    }
    register_channel(31);
    active = NODE_CHANNELS;
    pieces_total += desc_pieces(31);
    assert(node_channels_registered() == 0xFFFFFFFFU && node_channels_generation() == NODE_CHANNELS);
    assert(node_channel(5, names[5], fields[5], 2) && node_channels_generation() == NODE_CHANNELS);   /* same again */
    start = now;
    m.any_desc = false;
    for (uint32_t k = 0; k < 20000U && done_at == 0U; k++, now++) {
        (void)step(&gap);
        if (gap != 0U) {                    /* every piece after the first is 20 ms after the one before */
            assert(gap >= CAN_CH_DESC_FAST_MS && gap <= CAN_CH_DESC_FAST_MS + 1U);
            fast_gaps++;
        }
        if (rx_done[31] >= 2U) {
            done_at = now - start;
        }
    }
    printf("new registration after 5 s of slow pacing: channel 31 described twice after %u ms, %u fast gaps\n",
           (unsigned)done_at, (unsigned)fast_gaps);
    assert(done_at != 0U && done_at <= 100U + 2U * pieces_total * (CAN_CH_DESC_FAST_MS + 1U));
}

int main(void)
{
    setvbuf(stdout, NULL, _IOLBF, 0);
    for (uint32_t c = 0; c < NODE_CHANNELS - 1U; c++) {
        register_channel(c);
        pieces_total += desc_pieces(c);
    }
    active = NODE_CHANNELS - 1U;
    assert(node_channels_registered() == 0x7FFFFFFFU && node_channels_generation() == NODE_CHANNELS - 1U);
    test_desc_pacing();                     /* first: it counts the pieces from the registration on */
    test_overload_is_fair();
    test_telemetry_first();
    test_new_registration();
    printf("test_sched: all checks passed\n");
    return 0;
}
