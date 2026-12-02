/*
 * telemetry_node: the vehicle's GPS and IMU node. It reads the drivers and sends their data as the standard frames of
 * common/Inc/can_proto.h (types 1..9); the base firmware only sends the heartbeat and carries the frames.
 *
 * The app decides WHEN a frame is due, frames.c builds the bytes, node_telemetry_send() hands them over:
 *   GPS  POS + VEL for each new position (after the first fix), STAT + TIME with it or at least once a second
 *   IMU  ACCEL, LINACC, GYRO, QUAT every 1000 / IMU_RATE_HZ ms while the sensor runs, STAT once a second
 * Copy this app if your node should send GPS or IMU frames. Other apps send no such frames on their own.
 */
#include "node_api.h"
#include "node_telemetry.h"
#include "frames.h"

#if CAN_NODE_GPS

static uint32_t gps_last_rmc;           /* position counter of the last group, a change = a new position */
static uint32_t gps_last_group_ms;

static void gps_send_group(const struct gps_fix_snapshot *g, uint32_t now, bool with_position)
{
    uint8_t d[8];

    if (with_position) {
        frame_gps_pos(g, d);
        node_telemetry_send(CAN_DATA_GPS_POS, d);
        frame_gps_vel(g, d);
        node_telemetry_send(CAN_DATA_GPS_VEL, d);
    }
    frame_gps_stat(g, now, d);
    node_telemetry_send(CAN_DATA_GPS_STAT, d);
    frame_gps_time(g, d);
    node_telemetry_send(CAN_DATA_GPS_TIME, d);
}

static void gps_step(uint32_t now)
{
    struct gps_fix_snapshot g;

    gps_get_snapshot(&g);
    bool fresh = (g.rmc_count != gps_last_rmc);

    if (!fresh && (now - gps_last_group_ms) < CAN_DATA_GPS_MAX_GAP_MS) {
        return;
    }
    gps_last_rmc = g.rmc_count;
    gps_last_group_ms = now;
    gps_send_group(&g, now, fresh && g.have_fix_ever);      /* no position before the first fix */
}

#endif /* CAN_NODE_GPS */

#if CAN_NODE_IMU

#define IMU_PERIOD_MS       (1000U / IMU_RATE_HZ)

static uint32_t imu_next_sample_ms;
static uint32_t imu_next_stat_ms;

/* Safe when node_millis() wraps around after 49 days. */
static bool reached(uint32_t now, uint32_t due)
{
    return (int32_t)(now - due) >= 0;
}

/* Each frame only once its sensor has produced a sample. */
static void imu_send_samples(const struct imu_snapshot *s)
{
    uint8_t d[8];

    if (s->accel_count != 0U) {
        frame_imu_vec(s->accel, s->accel_acc, s->accel_count, d);
        node_telemetry_send(CAN_DATA_IMU_ACCEL, d);
    }
    if (s->lin_count != 0U) {
        frame_imu_vec(s->lin, s->lin_acc, s->lin_count, d);
        node_telemetry_send(CAN_DATA_IMU_LINACC, d);
    }
    if (s->gyro_count != 0U) {
        frame_imu_vec(s->gyro, s->gyro_acc, s->gyro_count, d);
        node_telemetry_send(CAN_DATA_IMU_GYRO, d);
    }
    if (s->quat_count != 0U) {
        frame_imu_quat(s, d);
        node_telemetry_send(CAN_DATA_IMU_QUAT, d);
    }
}

static void imu_step(uint32_t now)
{
    bool sample_due = reached(now, imu_next_sample_ms);
    bool stat_due = reached(now, imu_next_stat_ms);
    struct imu_snapshot s;
    uint8_t d[8];

    if (!sample_due && !stat_due) {
        return;
    }
    imu_get_snapshot(&s);
    if (sample_due) {
        imu_next_sample_ms += IMU_PERIOD_MS;
        if (reached(now, imu_next_sample_ms)) {
            imu_next_sample_ms = now + IMU_PERIOD_MS;       /* fell behind: start over instead of catching up */
        }
        if (s.state == IMU_STATE_RUNNING) {
            imu_send_samples(&s);
        }
    }
    if (stat_due) {                                         /* also while the sensor is missing: it says so */
        imu_next_stat_ms += CAN_DATA_IMU_STAT_MS;
        frame_imu_stat(&s, IMU_RATE_HZ, d);
        node_telemetry_send(CAN_DATA_IMU_STAT, d);
    }
}

#endif /* CAN_NODE_IMU */

void user_setup(void)
{
#if CAN_NODE_GPS
    struct gps_fix_snapshot g;

    gps_get_snapshot(&g);
    gps_last_rmc = g.rmc_count;                             /* a position from before the start is not new */
    gps_last_group_ms = node_millis();
#endif
#if CAN_NODE_IMU
    imu_next_sample_ms = imu_next_stat_ms = node_millis();
#endif
}

void user_loop(void)
{
#if CAN_NODE_GPS
    gps_step(node_millis());
#endif
#if CAN_NODE_IMU
    imu_step(node_millis());
#endif
}
