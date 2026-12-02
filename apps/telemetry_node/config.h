/* What this node sends. Set a switch to 0 and that part does nothing: its channels are not even registered. */
#ifndef CONFIG_H
#define CONFIG_H

#define TELEMETRY_GPS           1       /* the GPS channels (gps_pos, gps_vel, gps_fix, gps_time) and the fix on the LED */
#define TELEMETRY_IMU           1       /* the IMU channels (imu_acc, imu_lin, imu_gyro, imu_quat, imu_peak, imu_stat) */
#ifndef TELEMETRY_IMU_RATE_HZ
#define TELEMETRY_IMU_RATE_HZ   50      /* IMU sample rate, 1..100 (./node check builds it with 100) */
#endif

#endif /* CONFIG_H */
