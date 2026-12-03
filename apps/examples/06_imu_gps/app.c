/*
 * 06_imu_gps: smooth the IMU, read the GPS, send the peak once a second.
 * It reads the sideways acceleration, filters it, and reports its peak.
 * Channel 0 "peak": the largest sideways acceleration in g over the last second, and the GPS speed in km/h (-1 = no
 * fix). Both go as 16-bit integers with a scale (0.001 g and 0.1 km/h): 4 bytes instead of 8, and plenty accurate.
 * Mount the board with x pointing forward, then y is sideways.
 * The sensor drivers are user-level code: app.cmake lists them (APP_DRIVERS gps bno086), the app starts them
 * with gps_begin() and bno086_begin(), and calls gps_poll() in every loop. The firmware knows no sensors.
 * To send the GPS and IMU on channels with the well-known names the dashboard knows (map, horizon), see
 * apps/telemetry_node.
 */
#include "node_api.h"
#include "gps.h"
#include "bno086.h"

#define MS2_PER_G       9.80665f
#define FILTER_ALPHA    0.1f            /* low-pass: smaller = smoother but slower to follow */
#define WINDOW_MS       1000U

static const struct node_field peak_fields[] = {
    { "side_acc",  "g",    NODE_I16, 0.001f },      /* -32.768 .. 32.767 g */
    { "gps_speed", "km/h", NODE_I16, 0.1f },        /* -3276.8 .. 3276.7 km/h */
};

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
    struct gps_data gps;

    return gps_read(&gps) ? gps.speed_mps * 3.6f : -1.0f;
}

void user_setup(void)
{
    node_channel(0, "peak", peak_fields, 2);
    gps_begin();                        /* serial port on J4: PIN_CS0 and PIN_CS1 */
    bno086_begin(50);                   /* 50 samples per second; uses I2C (J5), PIN_MISO and PIN_MOSI, and a task */
}

void user_loop(void)
{
    struct bno086_data imu;

    gps_poll();                         /* reads the serial bytes that arrived; call it in every loop */
    if (bno086_read(&imu)) {
        filtered_g = low_pass(filtered_g, imu.linear_accel[1] / MS2_PER_G, FILTER_ALPHA);
        if (absolute(filtered_g) > peak_g) {
            peak_g = absolute(filtered_g);
        }
    }
    if (node_millis() - window_start_ms >= WINDOW_MS) {
        window_start_ms += WINDOW_MS;
        float speed_kmh = gps_speed_kmh();
        node_send(0, peak_g, speed_kmh);
        node_log("peak %.3f g, speed %.1f km/h", peak_g, speed_kmh);
        peak_g = 0.0f;
    }
}
