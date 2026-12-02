/*
 * Well-known channel names. Shared by the CAN-Node and ECU repos; this file must stay identical in both.
 *
 * A channel is found by its NAME and the NAMES of its fields, never by its number or its node. If a node registers a
 * channel with one of these names and these fields, the dashboard draws more than a number for it (map, horizon,
 * charts) and the recorder takes the date from gps_time. Every other channel needs no entry here: it is shown in the
 * Sensors view and recorded like these. Types and scales are a recommendation (they travel in the description), names
 * and units are fixed. A field or a whole channel may be missing: the views then show what there is.
 *
 *   name       fields (unit, recommended type, scale)
 *   gps_pos    lat (deg, I32, 1e-7)  lon (deg, I32, 1e-7)                south and west negative; only after a first fix
 *   gps_vel    alt (m, I32, 0.01)  speed (m/s, U16, 0.01)  course (deg, U16, 0.01)
 *   gps_fix    valid (U8)  quality (U8)  sats (U8)  hdop (U16, 0.01)  age (s, U16, 0.1)
 *              valid: 1 = the receiver has a fix now. quality: NMEA GGA field 6. age: since the last valid fix, the
 *              largest value (6553.5) = longer than that, or never.
 *   gps_time   utc (ms, U32)  day (U8)  month (U8)  year (U16)           ms since midnight UTC; 0 0 0 = no date yet
 *   imu_acc    x y z (m/s2, I16, 0.01)  acc (U8)                         with gravity; acc = accuracy 0..3, 3 = best
 *   imu_lin    x y z (m/s2, I16, 0.01)  acc (U8)                         without gravity
 *   imu_gyro   x y z (deg/s, I16, 0.1)  acc (U8)
 *   imu_quat   i j k r (I16, 1/16384)                                    unit quaternion, sensor frame
 *   imu_peak   lin (m/s2, U16, 0.01)                                     largest |imu_lin| of the last second
 *   imu_stat   state (U8)  acc (U8)  head_acc (deg, U16, 0.01)  resets (U8)  i2c_err (U8)  rate (Hz, U8)
 *              state: 0 = not found, 1 = starting, 2 = running, 3 = error. The motion data is current only in state 2.
 */
#ifndef STD_CHANNELS_H
#define STD_CHANNELS_H

#define STD_CH_GPS_POS      "gps_pos"
#define STD_CH_GPS_VEL      "gps_vel"
#define STD_CH_GPS_FIX      "gps_fix"
#define STD_CH_GPS_TIME     "gps_time"
#define STD_CH_IMU_ACC      "imu_acc"
#define STD_CH_IMU_LIN      "imu_lin"
#define STD_CH_IMU_GYRO     "imu_gyro"
#define STD_CH_IMU_QUAT     "imu_quat"
#define STD_CH_IMU_PEAK     "imu_peak"
#define STD_CH_IMU_STAT     "imu_stat"

#define STD_GPS_AGE_MAX_S   6553.5f

#endif /* STD_CHANNELS_H */
