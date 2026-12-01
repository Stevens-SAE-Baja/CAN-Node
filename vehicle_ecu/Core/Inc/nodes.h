/*
 * CAN node table (vehicle ECU): one entry per node id 0..15, filled from the node data frames
 * 0x200..0x2FF (common/Inc/can_proto.h "Node data": heartbeat + GPS POS / VEL / STAT / TIME + IMU
 * ACCEL / LINACC / GYRO / QUAT / STAT). nodes_rx() runs in the
 * CAN thread; the UDP service reads a consistent copy with nodes_snapshot(). Status over SWD: g_nodes
 * (magic 0x40DE0002).
 */
#ifndef NODES_H
#define NODES_H

#include <stdint.h>
#include "can_if.h"

#define NODES_MAGIC       0x40DE0002UL
#define NODES_COUNT       16U
#define NODES_PK_BUCKETS  10U       /* linear-accel peak window: 10 buckets of 100 ms = 1 s */
#define NODES_PK_BUCKET_MS 100U

struct node_entry {
    uint8_t  seen;              /* 1 after the first valid data frame */
    uint8_t  caps;              /* HB capability bits (CAN_CAP_*) */
    uint8_t  ver;               /* HB protocol version */
    uint8_t  hb_seq;            /* HB sequence byte */
    uint8_t  gps_seen;          /* 1 after the first GPS frame */
    uint8_t  fix_valid;
    uint8_t  quality;           /* GGA fix quality 0..7 */
    uint8_t  sats;
    uint8_t  day, month, year;  /* TIME: year is year - 2000; all 0 = no date yet */
    uint8_t  pad[1];
    uint16_t hdop_x100;
    uint16_t spd_cmps;
    uint16_t crs_x100;
    uint16_t pad2;
    uint32_t last_rx_tick;      /* tx_time_get() at the last data frame of any kind */
    uint32_t last_gps_tick;     /* tx_time_get() at the last GPS frame */
    uint32_t hb_uptime_ms;      /* node uptime from the last HB */
    uint32_t hb_count;          /* HB frames */
    uint32_t gps_groups;        /* GPS groups (TIME frames) */
    uint32_t frames;            /* all valid data frames from this node */
    int32_t  lat_e7;
    int32_t  lon_e7;
    int32_t  alt_cm;
    uint32_t fix_age_ms;        /* 0xFFFFFFFF = never */
    uint32_t utc_ms;
    /* IMU (CAN_CAP_IMU nodes); accel in 0.01 m/s^2, gyro in 0.1 deg/s (CAN units) */
    uint8_t  imu_seen;          /* 1 after the first IMU frame (STAT included) */
    uint8_t  state;             /* CAN_IMU_STATE_* from the last IMU_STAT */
    uint8_t  acc_q, lin_q, gyr_q, rv_q;     /* accuracy 0..3 */
    uint8_t  resets, i2c_err, rate_hz;
    uint8_t  pad3;
    uint16_t hdg_acc_x100;      /* heading accuracy, deg x 100 */
    uint16_t lin_pk;            /* snapshot only: peak |linear accel| over the last 1 s, cm/s^2 (saturates) */
    int16_t  acc[3];
    int16_t  lin[3];
    int16_t  gyr[3];
    int16_t  quat[4];           /* i, j, k, real, Q14 */
    uint32_t last_imu_tick;     /* tx_time_get() at the last IMU frame */
    uint32_t imu_frames;
    uint32_t pk_epoch[NODES_PK_BUCKETS];    /* internal: bucket start (tick / ticks per bucket) */
    uint32_t pk_sq[NODES_PK_BUCKETS];       /* internal: max |lin|^2 of the bucket, (cm/s^2)^2 */
};

struct nodes_status {
    uint32_t magic;
    uint32_t rx_frames;         /* valid node data frames */
    uint32_t rx_bad;            /* wrong DLC or unknown type */
    struct node_entry node[NODES_COUNT];
};

extern volatile struct nodes_status g_nodes;

/* CAN thread: one node data frame (DLC 8, can_is_data_id(id)); now_tick = tx_time_get(). */
void nodes_rx(uint32_t id, const uint8_t *data, uint32_t now_tick);

/* CAN thread: a node data ID frame with a DLC other than 8. */
void nodes_count_bad(void);

/* Consistent copy of one entry (id 0..15, else zeroed), taken with interrupts disabled; lin_pk is computed here. */
void nodes_snapshot(uint32_t id, struct node_entry *out);

/* Liveness for the OTA relay: 1 if node id ever sent a data frame; *uptime_ms = uptime of its last heartbeat,
 * *age_ms = time since its last data frame of any kind. */
int nodes_hb(uint32_t id, uint32_t *uptime_ms, uint32_t *age_ms);

/* 1 if node id sent any data frame within CAN_NODE_ONLINE_MS. */
int nodes_online(uint32_t id);

/* Milliseconds since tick (tx_time_get() units), 64-bit safe. */
uint32_t nodes_age_ms(uint32_t tick);

#endif /* NODES_H */
