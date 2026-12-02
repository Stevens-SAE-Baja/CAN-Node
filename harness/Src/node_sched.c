/*
 * Which CAN frame goes out next: telemetry, then channel data, then channel descriptions (see node_port.h).
 * Pure logic, no hardware: the board's CAN thread (Core/Src/can_if.c), the PC simulator and the tests use this same
 * code, so what the simulator shows is what the board sends.
 * RAM: 42 slots of 16 bytes, plus 232 bytes for the description that is being sent.
 */
#include "node_port.h"
#include "can_proto.h"

#include <string.h>

#ifndef CAN_NODE_ID
#define CAN_NODE_ID             0U
#endif

#define TELEMETRY_SLOTS         10U         /* CAN_DATA_HB .. CAN_DATA_IMU_STAT */

struct slot {
    uint8_t  data[8];
    uint8_t  dirty;                         /* written and not sent yet */
    uint8_t  sent_once;
    uint32_t last_ms;                       /* when it was last sent */
};

static struct slot tel[TELEMETRY_SLOTS];
static struct slot chan[NODE_CHANNELS];
static uint32_t next_channel;               /* round robin: the first channel to look at next time */

static void put(struct slot *s, const uint8_t data[8])
{
    uint32_t lock = node_port_lock();

    for (uint32_t i = 0; i < 8U; i++) {
        s->data[i] = data[i];
    }
    s->dirty = 1U;
    node_port_unlock(lock);
}

void node_sched_put_telemetry(uint32_t type, const uint8_t data[8])
{
    if (type < TELEMETRY_SLOTS) {
        put(&tel[type], data);
    }
}

void node_sched_put_channel(uint32_t channel, const uint8_t data[8])
{
    if (channel < NODE_CHANNELS) {
        put(&chan[channel], data);
    }
}

/* Caller holds the lock. If s is due, take its data and mark it sent. */
static bool take(struct slot *s, uint32_t now, uint32_t gap, uint8_t out[8])
{
    if (s->dirty == 0U || (s->sent_once != 0U && (uint32_t)(now - s->last_ms) < gap)) {
        return false;
    }
    for (uint32_t i = 0; i < 8U; i++) {
        out[i] = s->data[i];
    }
    s->dirty = 0U;
    s->sent_once = 1U;
    s->last_ms = now;
    return true;
}

/* ---- descriptions ---- */

static struct {
    uint32_t gen;                           /* registration count this state belongs to */
    uint32_t next_ms;                       /* the next piece may go out at this time */
    uint8_t  channel;                       /* the channel being sent */
    uint8_t  piece;
    uint8_t  rounds;                        /* complete passes over all channels since the last registration (max 2) */
    uint8_t  enc_valid;
    uint8_t  len;
    uint8_t  enc[CAN_CH_DESC_MAX];          /* the encoded description of `channel`, made on the fly */
} desc;

/* The first registered channel at or after `from`, or NODE_CHANNELS if there is none. */
static uint32_t registered_from(uint32_t mask, uint32_t from)
{
    while (from < NODE_CHANNELS && ((mask >> from) & 1U) == 0U) {
        from++;
    }
    return from;
}

static void desc_advance(uint32_t mask)
{
    uint32_t next;

    desc.piece++;
    if (desc.piece < can_ch_pieces(desc.len)) {
        return;
    }
    desc.piece = 0U;
    desc.enc_valid = 0U;
    next = registered_from(mask, (uint32_t)desc.channel + 1U);
    if (next >= NODE_CHANNELS) {                    /* a full pass is done: start the next one */
        next = registered_from(mask, 0U);
        if (desc.rounds < 2U) {
            desc.rounds++;
        }
    }
    desc.channel = (uint8_t)next;
}

static bool desc_next(uint32_t now, struct node_frame *f)
{
    uint32_t mask = node_channels_registered();
    uint32_t gen = node_channels_generation();

    if (mask == 0U) {
        return false;
    }
    if (gen != desc.gen || (((mask >> desc.channel) & 1U) == 0U)) {     /* a registration: both passes start again */
        desc.gen = gen;
        desc.channel = (uint8_t)registered_from(mask, 0U);
        desc.piece = 0U;
        desc.rounds = 0U;
        desc.enc_valid = 0U;
    }
    if ((int32_t)(now - desc.next_ms) < 0) {
        return false;
    }
    if (desc.enc_valid == 0U) {
        struct can_ch_desc d;
        size_t n = 0;

        if (node_channel_desc(desc.channel, &d)) {
            n = can_ch_encode(&d, desc.enc);
        }
        desc.len = (uint8_t)n;
        desc.enc_valid = 1U;
        if (n == 0U) {                              /* cannot happen: it was checked when it was registered */
            desc.len = 1U;
            desc_advance(mask);
            return false;
        }
    }
    f->kind = NODE_FRAME_DESC;
    f->index = desc.channel;
    f->id = can_ch_desc_id(CAN_NODE_ID);
    can_ch_make_piece(desc.channel, desc.piece, desc.enc, desc.len, f->data);
    desc_advance(mask);
    desc.next_ms = now + ((desc.rounds < 2U) ? CAN_CH_DESC_FAST_MS : CAN_CH_DESC_SLOW_MS);
    return true;
}

/* ---- the choice ---- */

bool node_sched_next(uint32_t now, struct node_frame *f)
{
    uint32_t lock = node_port_lock();

    for (uint32_t t = 0; t < TELEMETRY_SLOTS; t++) {
        if (take(&tel[t], now, NODE_TELEMETRY_GAP_MS, f->data)) {
            node_port_unlock(lock);
            f->kind = NODE_FRAME_TELEMETRY;
            f->index = t;
            f->id = can_data_id(t, CAN_NODE_ID);
            return true;
        }
    }
    for (uint32_t k = 0; k < NODE_CHANNELS; k++) {
        uint32_t c = (next_channel + k) % NODE_CHANNELS;

        if (take(&chan[c], now, NODE_CAN_MIN_GAP_MS, f->data)) {
            node_port_unlock(lock);
            next_channel = (c + 1U) % NODE_CHANNELS;
            f->kind = NODE_FRAME_DATA;
            f->index = c;
            f->id = can_ch_data_id(c, CAN_NODE_ID);
            return true;
        }
    }
    node_port_unlock(lock);
    return desc_next(now, f);
}
