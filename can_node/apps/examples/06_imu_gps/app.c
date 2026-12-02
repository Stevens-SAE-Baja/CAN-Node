/*
 * 06_imu_gps: smooth the IMU, read the GPS, send the peak once a second.
 * It reads the sideways acceleration, filters it, and reports its peak.
 * Channel 0: a = largest sideways acceleration in g over the last second, b = GPS speed in km/h (-1 = no fix).
 * Mount the board with x pointing forward, then y is sideways. The base firmware also sends raw IMU and GPS data.
 */
#include "node_api.h"

#define MS2_PER_G       9.80665f
#define FILTER_ALPHA    0.1f            /* low-pass: smaller = smoother but slower to follow */
#define WINDOW_MS       1000U

static float filtered_g;
static float peak_g;
static uint32_t window_start_ms;

/* One step of a first order low-pass filter (exponential moving average). */
static float low_pass(float old_value, float new_value, float alpha)
{
    return old_value + alpha * (new_value - old_value);
}

static float absolute(float value)
{
    return (value < 0.0f) ? -value : value;
}

static float gps_speed_kmh(void)
{
    struct node_gps gps;

    return node_gps_read(&gps) ? gps.speed_mps * 3.6f : -1.0f;
}

void user_setup(void)
{
}

void user_loop(void)
{
    struct node_imu imu;

    if (node_imu_read(&imu)) {
        filtered_g = low_pass(filtered_g, imu.linear_accel[1] / MS2_PER_G, FILTER_ALPHA);
        if (absolute(filtered_g) > peak_g) {
            peak_g = absolute(filtered_g);
        }
    }
    if (node_millis() - window_start_ms >= WINDOW_MS) {
        window_start_ms += WINDOW_MS;
        float speed_kmh = gps_speed_kmh();
        node_can_send_f32(0, peak_g, speed_kmh);
        node_log("peak %.3f g, speed %.1f km/h", peak_g, speed_kmh);
        peak_g = 0.0f;
    }
}
