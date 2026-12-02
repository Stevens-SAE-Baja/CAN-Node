/* Byte layouts are in common/Inc/can_proto.h. Values that do not fit their field are cut to the largest one. */
#include "frames.h"
#include "can_proto.h"

static uint32_t sat_u8(uint32_t v)
{
    return (v > 0xFFU) ? 0xFFU : v;
}

static uint32_t sat_u16(uint32_t v)
{
    return (v > 0xFFFFU) ? 0xFFFFU : v;
}

static void clear(uint8_t d[8])
{
    for (uint32_t i = 0; i < CAN_DATA_DLC; i++) {
        d[i] = 0;
    }
}

void frame_gps_pos(const struct gps_fix_snapshot *g, uint8_t d[8])
{
    clear(d);
    can_proto_put_u32le(&d[0], (uint32_t)g->lat_e7);
    can_proto_put_u32le(&d[4], (uint32_t)g->lon_e7);
}

void frame_gps_vel(const struct gps_fix_snapshot *g, uint8_t d[8])
{
    uint32_t cm_per_s = (g->speed_mmps > 0) ? (uint32_t)g->speed_mmps / 10U : 0U;

    clear(d);
    can_proto_put_u32le(&d[0], (uint32_t)g->alt_cm);
    can_proto_put_u16le(&d[4], sat_u16(cm_per_s));
    can_proto_put_u16le(&d[6], sat_u16(g->course_x100));
}

void frame_gps_stat(const struct gps_fix_snapshot *g, uint32_t now_ms, uint8_t d[8])
{
    uint32_t quality = (g->fix_quality > CAN_GPS_STAT_QUAL_MASK) ? CAN_GPS_STAT_QUAL_MASK : g->fix_quality;

    clear(d);
    d[0] = (uint8_t)((g->fix_valid ? CAN_GPS_STAT_FIX_VALID : 0U) | (quality << CAN_GPS_STAT_QUAL_SHIFT));
    d[1] = (uint8_t)sat_u8(g->satellites);
    can_proto_put_u16le(&d[2], sat_u16(g->hdop_x100));
    can_proto_put_u32le(&d[4], g->have_fix_ever ? (uint32_t)(now_ms - g->last_fix_ms) : CAN_GPS_FIX_AGE_NEVER);
}

/* UTC as milliseconds since midnight plus the date; a date the receiver has not set yet is sent as 0.0.0. */
void frame_gps_time(const struct gps_fix_snapshot *g, uint8_t d[8])
{
    uint32_t hms = g->utc_hhmmss;
    uint32_t ms = (hms / 10000U) * 3600000U + ((hms / 100U) % 100U) * 60000U + (hms % 100U) * 1000U + g->utc_ms;
    uint32_t dmy = g->date_ddmmyy;
    uint32_t day = dmy / 10000U, month = (dmy / 100U) % 100U, year = dmy % 100U;

    if (day < 1U || day > 31U || month < 1U || month > 12U) {
        day = month = year = 0;
    }
    clear(d);
    can_proto_put_u32le(&d[0], ms);
    d[4] = (uint8_t)day;
    d[5] = (uint8_t)month;
    d[6] = (uint8_t)year;
}

void frame_imu_vec(const int16_t v[3], uint32_t accuracy, uint32_t count, uint8_t d[8])
{
    clear(d);
    for (uint32_t k = 0; k < 3U; k++) {
        can_proto_put_u16le(&d[2U * k], (uint16_t)v[k]);
    }
    d[6] = (uint8_t)(accuracy & 3U);
    d[7] = (uint8_t)count;              /* wraps: the receiver sees which samples it missed */
}

void frame_imu_quat(const struct imu_snapshot *s, uint8_t d[8])
{
    clear(d);
    for (uint32_t k = 0; k < 4U; k++) {
        can_proto_put_u16le(&d[2U * k], (uint16_t)s->quat[k]);
    }
}

void frame_imu_stat(const struct imu_snapshot *s, uint32_t rate_hz, uint8_t d[8])
{
    clear(d);
    d[0] = (uint8_t)s->state;
    d[1] = (uint8_t)(s->quat_acc & 3U);
    can_proto_put_u16le(&d[2], sat_u16(s->heading_acc_x100));
    d[4] = (uint8_t)sat_u8(s->resets);
    d[5] = (uint8_t)sat_u8(s->i2c_errors);
    d[6] = (uint8_t)rate_hz;
}
