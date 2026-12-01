/*
 * Vehicle ECU UDP service on port 4210 (ecu_app_service). One ASCII JSON object per request. Commands:
 *   status            platform radio / link status + "can":{init,bus_off,tec,rec,rx} + "nodes_online" + "imu_nodes"
 *   telem [first_id]  CAN node table snapshot, <= 1200 bytes, "next" when paged
 *   node <id>         the full table entry of one node
 * Runs under the bridge's local mutex; it never calls mmwlan.
 */
#include "ecu_app.h"
#include "can_if.h"
#include "nodes.h"
#include "svc_common.h"
#include "wifi.h"
#include <limits.h>
#include <math.h>

#define S g_wifi_status
#define TELEM_MAX         1200U     /* `telem` reply budget (the base station caches it, BASE_POLL_CACHE_MAX) */
#define TELEM_TAIL_RESERVE 20U      /* ],"next":15} plus margin */
#define NODE_ENTRY_MAX    640U      /* scratch for one rendered node entry (worst case 580 bytes, see cmd_telem) */

static int node_is_online(const struct node_entry *e)
{
    return e->seen && nodes_age_ms(e->last_rx_tick) < CAN_NODE_ONLINE_MS;
}

static void reply_status(struct svc_out *o)
{
    uint32_t ecr = g_can_status.ecr;
    uint32_t online = 0, imu = 0;

    for (uint32_t id = 0; id < NODES_COUNT; id++) {
        struct node_entry e;

        nodes_snapshot(id, &e);
        if (node_is_online(&e)) {
            online++;
            imu += (uint32_t)(e.imu_seen && e.state == CAN_IMU_STATE_RUNNING);
        }
    }
    svc_put(o, "{");
    svc_put_radio_status(o);
    svc_put(o, ",\"can\":{\"init\":%lu,\"bus_off\":%lu,\"tec\":%lu,\"rec\":%lu,\"rx\":%lu},\"nodes_online\":%lu,\"imu_nodes\":%lu}",
            (unsigned long)g_can_status.init_result, (unsigned long)g_can_status.bus_off_count,
            (unsigned long)(ecr & 0xFFU), (unsigned long)((ecr >> 8) & 0x7FU), (unsigned long)g_can_status.rx_count,
            (unsigned long)online, (unsigned long)imu);
}

/* ---- CAN node table (nodes.c) ---- */

/* gps object of one node entry; the caller checks e->gps_seen. */
static void put_node_gps(struct svc_out *o, const struct node_entry *e)
{
    uint32_t date = (e->month != 0U && e->day != 0U) ? (2000U + e->year) * 10000U + e->month * 100U + e->day : 0U;

    svc_put(o, "{\"age_ms\":%lu,\"fix\":%u,\"q\":%u,\"sats\":%u,\"hdop\":%u,\"lat\":%ld,\"lon\":%ld,"
               "\"alt_cm\":%ld,\"spd_cmps\":%u,\"crs\":%u,\"fix_age_ms\":%lu,\"utc_ms\":%lu,\"date\":%lu}",
            (unsigned long)nodes_age_ms(e->last_gps_tick), (unsigned)e->fix_valid, (unsigned)e->quality,
            (unsigned)e->sats, (unsigned)e->hdop_x100, (long)e->lat_e7, (long)e->lon_e7, (long)e->alt_cm,
            (unsigned)e->spd_cmps, (unsigned)e->crs_x100, (unsigned long)e->fix_age_ms, (unsigned long)e->utc_ms,
            (unsigned long)date);
}

/*
 * Orientation from the Q14 rotation-vector quaternion (i, j, k, real = x, y, z, w), aerospace ZYX:
 *   roll = atan2(2(wx + yz), 1 - 2(x^2 + y^2)), pitch = asin(2(wy - zx)), yaw = atan2(2(wz + xy), 1 - 2(y^2 + z^2)).
 * The BNO08x rotation vector is referenced to an ENU world frame (X east, Y magnetic north, Z up), so yaw is
 * counter-clockwise from east. Output (single place to change once the mounting is known):
 *   roll, pitch: degrees x 100, -18000..18000 / -9000..9000 (sensor frame as is, no mounting offset),
 *   heading: compass heading of the sensor +X axis, degrees x 100, 0..35999 = (90 deg - yaw_enu) mod 360
 *            (0 = +X toward magnetic north, 90 = east, clockwise).
 */
static void imu_rpy(const int16_t *q, int32_t *roll, int32_t *pitch, int32_t *heading)
{
    const float k = 1.0f / 16384.0f;
    const float rad = 18000.0f / 3.14159265f;
    float x = (float)q[0] * k, y = (float)q[1] * k, z = (float)q[2] * k, w = (float)q[3] * k;
    float sp = 2.0f * (w * y - z * x);
    float yaw, hd;

    sp = fmaxf(-1.0f, fminf(1.0f, sp));
    *roll = (int32_t)lroundf(atan2f(2.0f * (w * x + y * z), 1.0f - 2.0f * (x * x + y * y)) * rad);
    *pitch = (int32_t)lroundf(asinf(sp) * rad);
    yaw = atan2f(2.0f * (w * z + x * y), 1.0f - 2.0f * (y * y + z * z)) * rad;     /* -18000..18000 */
    hd = 9000.0f - yaw;
    if (hd < 0.0f) {
        hd += 36000.0f;
    }
    if (hd >= 36000.0f) {
        hd -= 36000.0f;
    }
    *heading = (int32_t)lroundf(hd) % 36000;
}

/* imu object of one node entry; the caller checks e->imu_seen. */
static void put_node_imu(struct svc_out *o, const struct node_entry *e)
{
    int32_t r, p, h;

    imu_rpy(e->quat, &r, &p, &h);
    svc_put(o, "{\"age_ms\":%lu,\"state\":%u,\"acc\":[%d,%d,%d],\"lin\":[%d,%d,%d],\"gyr\":[%d,%d,%d],"
               "\"q\":[%d,%d,%d,%d],\"rpy\":[%ld,%ld,%ld],\"acc_q\":%u,\"gyr_q\":%u,\"rv_q\":%u,"
               "\"hdg_acc\":%u,\"lin_pk\":%u,\"resets\":%u,\"i2c_err\":%u,\"hz\":%u}",
            (unsigned long)nodes_age_ms(e->last_imu_tick), (unsigned)e->state, e->acc[0], e->acc[1], e->acc[2],
            e->lin[0], e->lin[1], e->lin[2], e->gyr[0], e->gyr[1], e->gyr[2], e->quat[0], e->quat[1], e->quat[2],
            e->quat[3], (long)r, (long)p, (long)h, (unsigned)e->acc_q, (unsigned)e->gyr_q, (unsigned)e->rv_q,
            (unsigned)e->hdg_acc_x100, (unsigned)e->lin_pk, (unsigned)e->resets, (unsigned)e->i2c_err,
            (unsigned)e->rate_hz);
}

/* One entry of the `telem` nodes array (with_gps = 0 renders "gps":null and "imu":null even if the node has such data). */
static void put_node_entry(struct svc_out *o, uint32_t id, const struct node_entry *e, int with_gps)
{
    svc_put(o, "{\"id\":%lu,\"online\":%d,\"age_ms\":%lu,\"uptime_ms\":%lu,\"caps\":%u,\"ver\":%u,\"gps\":",
            (unsigned long)id, node_is_online(e), (unsigned long)nodes_age_ms(e->last_rx_tick),
            (unsigned long)e->hb_uptime_ms, (unsigned)e->caps, (unsigned)e->ver);
    if (with_gps && e->gps_seen) {
        put_node_gps(o, e);
    } else {
        svc_put(o, "null");
    }
    svc_put(o, ",\"imu\":");
    if (with_gps && e->imu_seen) {
        put_node_imu(o, e);
    } else {
        svc_put(o, "null");
    }
    svc_put(o, "}");
}

/* Render an entry into scratch; returns its length (0 if it did not fit). */
static uint32_t render_node(char *scratch, uint32_t id, const struct node_entry *e, int with_gps)
{
    struct svc_out so = { scratch, NODE_ENTRY_MAX, 0, 0 };

    put_node_entry(&so, id, e, with_gps);
    return so.overflow ? 0U : so.len;
}

/* telem [first_id]: compact vehicle snapshot, always <= TELEM_MAX bytes. Nodes seen since boot, in id order from
 * first_id. Worst case sizes (every field at its extreme): header 106 bytes, gps object 205, imu object 277, so a full
 * entry is 580 bytes (+1 comma); the reply prefix up to "nodes":[ is 176 and the tail reserve 20, leaving 1004 bytes
 * for entries: at least one full node (GPS + IMU) always fits in a page, typically 2 to 4 with real values. When all
 * entries would not fit, offline nodes are rendered with "gps":null,"imu":null first, and if that is still too long
 * the list stops and the reply ends with "next":<id> (the id to pass as first_id for the rest). "next" is absent when
 * the list is complete. */
static void cmd_telem(struct svc_out *o, const char *args)
{
    uint32_t first = 0;
    uint32_t avail, used = 0, next = NODES_COUNT;
    uint32_t seen_mask = 0, short_mask = 0, total = 0;
    int32_t rssi = S.sta_rssi;
    char scratch[NODE_ENTRY_MAX];
    struct node_entry e;
    uint32_t ecr = g_can_status.ecr;
    int comma = 0;

    if (*args != '\0' && (svc_parse_uint(&args, &first) || *args != '\0' || first >= NODES_COUNT)) {
        svc_reply_err(o, "bad command");
        return;
    }
    svc_put(o, "{\"ok\":1,\"role\":\"%s\",\"uptime_ms\":%lu,\"link_up\":%lu,",
            (S.role == WIFI_ROLE_AP) ? "AP" : "STA", (unsigned long)svc_uptime_ms(), (unsigned long)S.link_up);
    if (S.role == WIFI_ROLE_AP || rssi == INT32_MIN) {
        svc_put(o, "\"rssi\":null,");
    } else {
        svc_put(o, "\"rssi\":%ld,", (long)rssi);
    }
    svc_put(o, "\"can\":{\"init\":%lu,\"bus_off\":%lu,\"tec\":%lu,\"rec\":%lu,\"rx\":%lu},\"nodes\":[",
            (unsigned long)g_can_status.init_result, (unsigned long)g_can_status.bus_off_count,
            (unsigned long)(ecr & 0xFFU), (unsigned long)((ecr >> 8) & 0x7FU), (unsigned long)g_can_status.rx_count);
    if (o->overflow || o->len + TELEM_TAIL_RESERVE >= TELEM_MAX) {
        svc_reply_err(o, "overflow");
        return;
    }
    avail = TELEM_MAX - TELEM_TAIL_RESERVE - o->len;

    /* Pass 1: which nodes exist, which are offline, and the total size with gps everywhere. */
    for (uint32_t id = first; id < NODES_COUNT; id++) {
        nodes_snapshot(id, &e);
        if (!e.seen) {
            continue;
        }
        seen_mask |= 1UL << id;
        if (!node_is_online(&e)) {
            short_mask |= 1UL << id;
        }
        total += render_node(scratch, id, &e, 1) + 1U;
    }
    if (total <= avail) {
        short_mask = 0;                             /* everything fits with gps; else offline nodes lose theirs */
    }

    /* Pass 2: emit in id order while it fits (entries are re-snapshotted and re-measured). */
    for (uint32_t id = first; id < NODES_COUNT; id++) {
        uint32_t n;
        int with_gps = ((short_mask >> id) & 1U) == 0U;

        if (((seen_mask >> id) & 1U) == 0U) {
            continue;
        }
        nodes_snapshot(id, &e);
        n = render_node(scratch, id, &e, with_gps);
        if (n == 0U || used + n + 1U > avail) {
            next = id;
            break;
        }
        svc_put(o, "%s%s", comma ? "," : "", scratch);
        comma = 1;
        used += n + 1U;
    }
    svc_put(o, "]");
    if (next < NODES_COUNT) {
        svc_put(o, ",\"next\":%lu", (unsigned long)next);
    }
    svc_put(o, "}");
}

/* node <id>: the full table entry of one node. */
static void cmd_node(struct svc_out *o, const char *args)
{
    uint32_t id;
    struct node_entry e;

    if (svc_parse_uint(&args, &id) || *args != '\0' || id >= NODES_COUNT) {
        svc_reply_err(o, "bad command");
        return;
    }
    nodes_snapshot(id, &e);
    if (!e.seen) {
        svc_put(o, "{\"ok\":1,\"id\":%lu,\"seen\":0}", (unsigned long)id);
        return;
    }
    svc_put(o, "{\"ok\":1,\"id\":%lu,\"seen\":1,\"online\":%d,\"age_ms\":%lu,\"uptime_ms\":%lu,\"caps\":%u,"
               "\"ver\":%u,\"hb_seq\":%u,\"hb_count\":%lu,\"frames\":%lu,\"gps_groups\":%lu,\"gps\":",
            (unsigned long)id, node_is_online(&e), (unsigned long)nodes_age_ms(e.last_rx_tick),
            (unsigned long)e.hb_uptime_ms, (unsigned)e.caps, (unsigned)e.ver, (unsigned)e.hb_seq,
            (unsigned long)e.hb_count, (unsigned long)e.frames, (unsigned long)e.gps_groups);
    if (e.gps_seen) {
        put_node_gps(o, &e);
    } else {
        svc_put(o, "null");
    }
    svc_put(o, ",\"imu\":");
    if (e.imu_seen) {
        put_node_imu(o, &e);
    } else {
        svc_put(o, "null");
    }
    svc_put(o, "}");
}

uint32_t ecu_app_service(const uint8_t *req, uint32_t len, char *out, uint32_t size)
{
    char cmd[SVC_CMD_MAX];
    struct svc_out o;

    svc_out_init(&o, out, size);
    if (svc_get_cmd(req, len, cmd, sizeof(cmd)) != 0) {
        svc_reply_err(&o, "bad command");
    } else if (svc_streq(cmd, "status")) {
        reply_status(&o);
    } else if (svc_streq(cmd, "telem")) {
        cmd_telem(&o, "");
    } else if (svc_starts_with(cmd, "telem ")) {
        cmd_telem(&o, cmd + 6);
    } else if (svc_starts_with(cmd, "node ")) {
        cmd_node(&o, cmd + 5);
    } else {
        svc_reply_err(&o, "bad command");
    }
    return svc_finish(&o);
}
