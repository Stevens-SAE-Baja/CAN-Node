/* What this node sends. Set a switch to 0 and that part does nothing: no GPS frames, or no IMU frames. */
#ifndef CONFIG_H
#define CONFIG_H

#define TELEMETRY_GPS           1       /* send the GPS frames (types 1..4) and show the fix on the LED */
#define TELEMETRY_IMU           1       /* send the IMU frames (types 5..9) */
#define TELEMETRY_IMU_RATE_HZ   50      /* IMU sample rate, 1..100 */

#endif /* CONFIG_H */
