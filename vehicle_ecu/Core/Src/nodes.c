/*
 * CAN node table (see nodes.h). Every update and every snapshot runs with interrupts disabled (a few dozen cycles,
 * at most ~80 frames/s), so a reader never sees a half-updated entry even though the writer (CAN thread, priority 9)
 * can be preempted by the UDP service (bridge thread, priority 7).
 */
#include "nodes.h"
#include "tx_api.h"
#include <math.h>
#include <string.h>

volatile struct nodes_status g_nodes = { .magic = NODES_MAGIC };

#define PK_TICKS ((TX_TIMER_TICKS_PER_SECOND * NODES_PK_BUCKET_MS) / 1000U)
_Static_assert(PK_TICKS >= 1U, "tick rate too low for the 100 ms peak buckets");

static inline uint32_t lock(void)
{
    uint32_t p = __get_PRIMASK();

    __disable_irq();
    return p;
}

static inline void unlock(uint32_t p)
{
    if (p == 0U) {
        __enable_irq();
    }
}

static void get_xyz(volatile int16_t *dst, const uint8_t *d)
{
    for (uint32_t i = 0; i < 3U; i++) {
        dst[i] = (int16_t)can_proto_get_u16le(d + 2U * i);
    }
}

void nodes_rx(uint32_t id, const uint8_t *d, uint32_t now_tick)
{
    uint32_t type = can_data_type(id);
    volatile struct node_entry *e = &g_nodes.node[can_data_node(id)];
    uint32_t p;

    if (type > CAN_DATA_IMU_STAT) {
        p = lock();
        g_nodes.rx_bad++;
        unlock(p);
        return;
    }
    p = lock();
    switch (type) {
    case CAN_DATA_HB:
        e->hb_uptime_ms = can_proto_get_u32le(d);
        e->caps = d[4];
        e->ver = d[5];
        e->hb_seq = d[6];
        e->hb_count++;
        break;
    case CAN_DATA_GPS_POS:
        e->lat_e7 = can_proto_get_i32le(d);
        e->lon_e7 = can_proto_get_i32le(d + 4);
        break;
    case CAN_DATA_GPS_VEL:
        e->alt_cm = can_proto_get_i32le(d);
        e->spd_cmps = (uint16_t)can_proto_get_u16le(d + 4);
        e->crs_x100 = (uint16_t)can_proto_get_u16le(d + 6);
        break;
    case CAN_DATA_GPS_STAT:
        e->fix_valid = d[0] & CAN_GPS_STAT_FIX_VALID;
        e->quality = (d[0] >> CAN_GPS_STAT_QUAL_SHIFT) & CAN_GPS_STAT_QUAL_MASK;
        e->sats = d[1];
        e->hdop_x100 = (uint16_t)can_proto_get_u16le(d + 2);
        e->fix_age_ms = can_proto_get_u32le(d + 4);
        break;
    case CAN_DATA_IMU_ACCEL:
        get_xyz(e->acc, d);
        e->acc_q = d[6] & 3U;
        break;
    case CAN_DATA_IMU_LINACC: {
        uint32_t slot = (now_tick / PK_TICKS) % NODES_PK_BUCKETS, epoch = now_tick / PK_TICKS;
        int32_t x, y, z;
        uint32_t sq;

        get_xyz(e->lin, d);
        e->lin_q = d[6] & 3U;
        x = e->lin[0];
        y = e->lin[1];
        z = e->lin[2];
        sq = (uint32_t)(x * x) + (uint32_t)(y * y) + (uint32_t)(z * z);     /* <= 3 * 32768^2 < 2^32 */
        if (e->pk_epoch[slot] != epoch) {
            e->pk_epoch[slot] = epoch;
            e->pk_sq[slot] = sq;
        } else if (sq > e->pk_sq[slot]) {
            e->pk_sq[slot] = sq;
        }
        break;
    }
    case CAN_DATA_IMU_GYRO:
        get_xyz(e->gyr, d);
        e->gyr_q = d[6] & 3U;
        break;
    case CAN_DATA_IMU_QUAT:
        for (uint32_t i = 0; i < 4U; i++) {
            e->quat[i] = (int16_t)can_proto_get_u16le(d + 2U * i);
        }
        break;
    case CAN_DATA_IMU_STAT:
        e->state = d[0];
        e->rv_q = d[1] & 3U;
        e->hdg_acc_x100 = (uint16_t)can_proto_get_u16le(d + 2);
        e->resets = d[4];
        e->i2c_err = d[5];
        e->rate_hz = d[6];
        break;
    default:    /* CAN_DATA_GPS_TIME: last frame of a GPS group */
        e->utc_ms = can_proto_get_u32le(d);
        e->day = d[4];
        e->month = d[5];
        e->year = d[6];
        e->gps_groups++;
        break;
    }
    if (type >= CAN_DATA_IMU_ACCEL) {
        e->imu_seen = 1;
        e->last_imu_tick = now_tick;
        e->imu_frames++;
    } else if (type != CAN_DATA_HB) {
        e->gps_seen = 1;
        e->last_gps_tick = now_tick;
    }
    e->seen = 1;
    e->last_rx_tick = now_tick;
    e->frames++;
    g_nodes.rx_frames++;
    unlock(p);
}

void nodes_count_bad(void)
{
    uint32_t p = lock();

    g_nodes.rx_bad++;
    unlock(p);
}

void nodes_snapshot(uint32_t id, struct node_entry *out)
{
    uint32_t p;

    if (id >= NODES_COUNT) {
        memset(out, 0, sizeof(*out));
        return;
    }
    p = lock();
    memcpy(out, (const void *)&g_nodes.node[id], sizeof(*out));
    unlock(p);
    /* Peak over the last 1 s: buckets whose epoch is within NODES_PK_BUCKETS of now (ages out without new frames). */
    {
        uint32_t now = (uint32_t)tx_time_get() / PK_TICKS, mx = 0;

        for (uint32_t i = 0; i < NODES_PK_BUCKETS; i++) {
            if (out->pk_sq[i] > mx && (uint32_t)(now - out->pk_epoch[i]) < NODES_PK_BUCKETS) {
                mx = out->pk_sq[i];
            }
        }
        out->lin_pk = (uint16_t)fminf(sqrtf((float)mx), 65535.0f);
    }
}

int nodes_hb(uint32_t id, uint32_t *uptime_ms, uint32_t *age_ms)
{
    uint32_t p, up, tick, count;

    if (id >= NODES_COUNT) {
        return 0;
    }
    p = lock();
    up = g_nodes.node[id].hb_uptime_ms;
    tick = g_nodes.node[id].last_rx_tick;
    count = g_nodes.node[id].hb_count;
    unlock(p);
    if (count == 0U) {
        return 0;
    }
    *uptime_ms = up;
    *age_ms = nodes_age_ms(tick);
    return 1;
}

uint32_t nodes_age_ms(uint32_t tick)
{
    return (uint32_t)(((uint64_t)((uint32_t)tx_time_get() - tick) * 1000U) / TX_TIMER_TICKS_PER_SECOND);
}

int nodes_online(uint32_t id)
{
    struct node_entry e;

    nodes_snapshot(id, &e);
    return e.seen && nodes_age_ms(e.last_rx_tick) < CAN_NODE_ONLINE_MS;
}
