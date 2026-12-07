/*
 * telemetry_node: the vehicle's GPS and IMU node. It runs the gps and bno086 drivers (user-level code, see drivers)
 * and sends their data on ordinary channels with the well-known names of std_channels.h. The dashboard finds them by
 * name, on any node. Nothing here is special: your own data goes the same way, so to send your sensor next to the GPS
 * and IMU, add a channel 10 (a field table, node_channel() in user_setup(), node_send() in user_loop()).
 * The GPS and IMU driver values are integers in the units of the field tables, so they go out with node_send_raw():
 * exact, and without any float conversion.
 *
 * The app decides WHEN a channel is due:
 *   GPS  gps_pos + gps_vel for each new position (after the first fix), gps_fix + gps_time with it or once a second
 *   IMU  imu_acc, imu_lin, imu_gyro, imu_quat every 1000 / TELEMETRY_IMU_RATE_HZ ms while the sensor runs,
 *        imu_peak every 100 ms while it runs, imu_stat once a second
 * What it sends is set in config.h. The LED shows the GPS fix: 500 ms on / 500 ms off without a fix, 900 / 100 with one.
 */
#include <math.h>

#include "node_api.h"
#include "std_channels.h"
#include "config.h"
#include "gps.h"
#include "bno086.h"

enum {
    CH_GPS_POS, CH_GPS_VEL, CH_GPS_FIX, CH_GPS_TIME,
    CH_IMU_ACC, CH_IMU_LIN, CH_IMU_GYRO, CH_IMU_QUAT, CH_IMU_PEAK, CH_IMU_STAT
};

#define COUNT(table)    (sizeof(table) / sizeof((table)[0]))

#if TELEMETRY_GPS

static const struct node_field gps_pos_fields[] = {
    { "lat", "deg", NODE_I32, 1e-7f },
    { "lon", "deg", NODE_I32, 1e-7f },
};
static const struct node_field gps_vel_fields[] = {
    { "alt",    "m",   NODE_I32, 0.01f },
    { "speed",  "m/s", NODE_U16, 0.01f },
    { "course", "deg", NODE_U16, 0.01f },
};
static const struct node_field gps_fix_fields[] = {
    { "valid",   "",  NODE_U8,  0 },
    { "quality", "",  NODE_U8,  0 },
    { "sats",    "",  NODE_U8,  0 },
    { "hdop",    "",  NODE_U16, 0.01f },
    { "age",     "s", NODE_U16, 0.1f },         /* since the last valid fix; the largest value = never or too long */
};
static const struct node_field gps_time_fields[] = {
    { "utc",   "ms", NODE_U32, 0 },             /* since midnight UTC */
    { "day",   "",   NODE_U8,  0 },
    { "month", "",   NODE_U8,  0 },
    { "year",  "",   NODE_U16, 0 },             /* day, month and year are 0 until the receiver knows the date */
};

static uint32_t gps_last_rmc;                   /* position counter of the last group, a change = a new position */
static uint32_t gps_last_group_ms;

static void gps_send_group(const struct gps_fix_snapshot *g, uint32_t now, bool with_position)
{
    uint32_t hms = g->utc_hhmmss;
    uint32_t utc_ms = (hms / 10000U) * 3600000U + ((hms / 100U) % 100U) * 60000U + (hms % 100U) * 1000U + g->utc_ms;
    uint32_t day = g->date_ddmmyy / 10000U, month = (g->date_ddmmyy / 100U) % 100U, year = 2000U + g->date_ddmmyy % 100U;
    uint32_t age_raw = 65535U;                  /* 0.1 s units; the largest value = never or longer than 6553.5 s */

    if (g->have_fix_ever) {
        uint32_t age_ms = now - g->last_fix_ms;

        age_raw = (age_ms >= 0xFFFFFF00U) ? 65535U : (age_ms + 50U) / 100U;     /* the channel limits it to 65535 */
    }

    if (day < 1U || day > 31U || month < 1U || month > 12U) {
        day = month = year = 0;
    }
    if (with_position) {
        /* The field scales are the driver's units (1e-7 deg, cm, 0.01 deg, 0.01 HDOP): raw, exact, no float math. */
        node_send_raw(CH_GPS_POS, g->lat_e7, g->lon_e7);
        node_send_raw(CH_GPS_VEL, g->alt_cm, (g->speed_mmps + 5) / 10, g->course_x100);    /* speed: mm/s -> 0.01 m/s */
    }
    node_send_raw(CH_GPS_FIX, g->fix_valid, g->fix_quality, g->satellites, g->hdop_x100, age_raw);
    node_send_raw(CH_GPS_TIME, utc_ms, day, month, year);
}

static void gps_step(uint32_t now)
{
    struct gps_fix_snapshot g;

    gps_get_snapshot(&g);
    node_led(g.fix_valid ? (now % 1000U) < 900U : (now % 1000U) < 500U);    /* the base LED pattern, done here */
    bool fresh = (g.rmc_count != gps_last_rmc);

    if (!fresh && (now - gps_last_group_ms) < 1000U) {
        return;
    }
    gps_last_rmc = g.rmc_count;
    gps_last_group_ms = now;
    gps_send_group(&g, now, fresh && g.have_fix_ever);      /* no position before the first fix */
}

#endif /* TELEMETRY_GPS */

#if TELEMETRY_IMU

static const struct node_field imu_acc_fields[] = {
    { "x", "m/s2", NODE_I16, 0.01f }, { "y", "m/s2", NODE_I16, 0.01f }, { "z", "m/s2", NODE_I16, 0.01f },
    { "acc", "", NODE_U8, 0 },                      /* accuracy 0..3, 3 = best */
};
static const struct node_field imu_lin_fields[] = {
    { "x", "m/s2", NODE_I16, 0.01f }, { "y", "m/s2", NODE_I16, 0.01f }, { "z", "m/s2", NODE_I16, 0.01f },
    { "acc", "", NODE_U8, 0 },
};
static const struct node_field imu_gyro_fields[] = {
    { "x", "deg/s", NODE_I16, 0.1f }, { "y", "deg/s", NODE_I16, 0.1f }, { "z", "deg/s", NODE_I16, 0.1f },
    { "acc", "", NODE_U8, 0 },
};
static const struct node_field imu_quat_fields[] = {
    { "i", "", NODE_I16, 1.0f / 16384.0f }, { "j", "", NODE_I16, 1.0f / 16384.0f },
    { "k", "", NODE_I16, 1.0f / 16384.0f }, { "r", "", NODE_I16, 1.0f / 16384.0f },
};
static const struct node_field imu_peak_fields[] = {
    { "lin", "m/s2", NODE_U16, 0.01f },             /* the largest |imu_lin| of the last second */
};
static const struct node_field imu_stat_fields[] = {
    { "state",    "",    NODE_U8,  0 },             /* 0 not found, 1 starting, 2 running, 3 error */
    { "acc",      "",    NODE_U8,  0 },
    { "head_acc", "deg", NODE_U16, 0.01f },
    { "resets",   "",    NODE_U8,  0 },
    { "i2c_err",  "",    NODE_U8,  0 },
    { "rate",     "Hz",  NODE_U8,  0 },
};

#define IMU_PERIOD_MS       (1000U / TELEMETRY_IMU_RATE_HZ)
#define PEAK_SLOT_MS        100U                /* the last second is 10 slots, each keeps its largest value */
#define PEAK_SLOTS          10U

static uint32_t imu_next_sample_ms;
static uint32_t imu_next_stat_ms;
static uint32_t peak_slot;                      /* the slot we are in: node_millis() / PEAK_SLOT_MS */
static uint32_t peak_sq[PEAK_SLOTS];            /* largest |lin|^2 per slot, in (0.01 m/s2)^2 */
static uint32_t last_lin_count;

/* Safe when node_millis() wraps around after 49 days. */
static bool reached(uint32_t now, uint32_t due)
{
    return (int32_t)(now - due) >= 0;
}

/* Start the slot that contains `now` (and empty the ones we skipped). */
static void peak_roll(uint32_t now)
{
    uint32_t slot = now / PEAK_SLOT_MS;

    if (slot - peak_slot > PEAK_SLOTS) {
        for (uint32_t i = 0; i < PEAK_SLOTS; i++) {
            peak_sq[i] = 0;
        }
        peak_slot = slot;
    }
    while (peak_slot != slot) {
        peak_slot++;
        peak_sq[peak_slot % PEAK_SLOTS] = 0;
    }
}

/* Every new linear acceleration sample goes in, at the full sensor rate. */
static void peak_add(const struct imu_snapshot *s)
{
    uint32_t sq = 0;

    for (uint32_t k = 0; k < 3U; k++) {
        sq += (uint32_t)((int32_t)s->lin[k] * s->lin[k]);
    }
    if (sq > peak_sq[peak_slot % PEAK_SLOTS]) {
        peak_sq[peak_slot % PEAK_SLOTS] = sq;
    }
}

static float peak_value(void)
{
    uint32_t max = 0;

    for (uint32_t i = 0; i < PEAK_SLOTS; i++) {
        max = (peak_sq[i] > max) ? peak_sq[i] : max;
    }
    return sqrtf((float)max) * 0.01f;
}

/* Each channel only once its sensor has produced a sample. */
static void imu_send_samples(const struct imu_snapshot *s)
{
    if (s->accel_count != 0U) {
        node_send_raw(CH_IMU_ACC, s->accel[0], s->accel[1], s->accel[2], s->accel_acc);     /* units match the table */
    }
    if (s->lin_count != 0U) {
        node_send_raw(CH_IMU_LIN, s->lin[0], s->lin[1], s->lin[2], s->lin_acc);
    }
    if (s->gyro_count != 0U) {
        node_send_raw(CH_IMU_GYRO, s->gyro[0], s->gyro[1], s->gyro[2], s->gyro_acc);
    }
    if (s->quat_count != 0U) {
        node_send_raw(CH_IMU_QUAT, s->quat[0], s->quat[1], s->quat[2], s->quat[3]);
    }
}

static void imu_step(uint32_t now)
{
    static uint32_t next_peak_ms;
    struct imu_snapshot s;

    bno086_get_snapshot(&s);
    peak_roll(now);
    if (s.state == IMU_STATE_RUNNING && s.lin_count != last_lin_count) {
        peak_add(&s);
    }
    last_lin_count = s.lin_count;
    if (reached(now, imu_next_sample_ms)) {
        imu_next_sample_ms += IMU_PERIOD_MS;
        if (reached(now, imu_next_sample_ms)) {
            imu_next_sample_ms = now + IMU_PERIOD_MS;       /* fell behind: start over instead of catching up */
        }
        if (s.state == IMU_STATE_RUNNING) {
            imu_send_samples(&s);
        }
    }
    if (reached(now, next_peak_ms)) {
        next_peak_ms += PEAK_SLOT_MS;
        if (s.state == IMU_STATE_RUNNING && s.lin_count != 0U) {
            node_send(CH_IMU_PEAK, peak_value());
        }
    }
    if (reached(now, imu_next_stat_ms)) {                   /* also while the sensor is missing: it says so */
        imu_next_stat_ms += 1000U;
        node_send_raw(CH_IMU_STAT, s.state, s.quat_acc, s.heading_acc_x100, s.resets, s.i2c_errors,
                      TELEMETRY_IMU_RATE_HZ);
    }
}

#endif /* TELEMETRY_IMU */

void user_setup(void)
{
#if TELEMETRY_GPS
    struct gps_fix_snapshot g;

    node_channel(CH_GPS_POS, STD_CH_GPS_POS, gps_pos_fields, COUNT(gps_pos_fields));
    node_channel(CH_GPS_VEL, STD_CH_GPS_VEL, gps_vel_fields, COUNT(gps_vel_fields));
    node_channel(CH_GPS_FIX, STD_CH_GPS_FIX, gps_fix_fields, COUNT(gps_fix_fields));
    node_channel(CH_GPS_TIME, STD_CH_GPS_TIME, gps_time_fields, COUNT(gps_time_fields));
    gps_begin();
    gps_get_snapshot(&g);
    gps_last_rmc = g.rmc_count;                             /* a position from before the start is not new */
    gps_last_group_ms = node_millis();
#endif
#if TELEMETRY_IMU
    node_channel(CH_IMU_ACC, STD_CH_IMU_ACC, imu_acc_fields, COUNT(imu_acc_fields));
    node_channel(CH_IMU_LIN, STD_CH_IMU_LIN, imu_lin_fields, COUNT(imu_lin_fields));
    node_channel(CH_IMU_GYRO, STD_CH_IMU_GYRO, imu_gyro_fields, COUNT(imu_gyro_fields));
    node_channel(CH_IMU_QUAT, STD_CH_IMU_QUAT, imu_quat_fields, COUNT(imu_quat_fields));
    node_channel(CH_IMU_PEAK, STD_CH_IMU_PEAK, imu_peak_fields, COUNT(imu_peak_fields));
    node_channel(CH_IMU_STAT, STD_CH_IMU_STAT, imu_stat_fields, COUNT(imu_stat_fields));
    bno086_begin(TELEMETRY_IMU_RATE_HZ);
    imu_next_sample_ms = node_millis();
    imu_next_stat_ms = imu_next_sample_ms + 500U;           /* not in the same millisecond as the GPS channels */
#endif
}

void user_loop(void)
{
#if TELEMETRY_GPS
    gps_poll();
    gps_step(node_millis());
#endif
#if TELEMETRY_IMU
    imu_step(node_millis());
#endif
}
