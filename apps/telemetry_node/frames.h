/*
 * The GPS and IMU frames of can_proto.h, one function per type: driver snapshot in, 8 bytes out.
 * Pure functions (no API calls, the time is passed in), so they can be tested on a PC.
 */
#ifndef FRAMES_H
#define FRAMES_H

#include <stdint.h>
#include "gps.h"
#include "bno086.h"

void frame_gps_pos(const struct gps_fix_snapshot *g, uint8_t d[8]);
void frame_gps_vel(const struct gps_fix_snapshot *g, uint8_t d[8]);
void frame_gps_stat(const struct gps_fix_snapshot *g, uint32_t now_ms, uint8_t d[8]);
void frame_gps_time(const struct gps_fix_snapshot *g, uint8_t d[8]);

/* ACCEL, LINACC and GYRO share one layout: x, y, z, accuracy, sample count. */
void frame_imu_vec(const int16_t v[3], uint32_t accuracy, uint32_t count, uint8_t d[8]);
void frame_imu_quat(const struct imu_snapshot *s, uint8_t d[8]);
void frame_imu_stat(const struct imu_snapshot *s, uint32_t rate_hz, uint8_t d[8]);

#endif /* FRAMES_H */
