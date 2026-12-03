/*
 * 03_wheel_speed: wheel speed from a hall sensor on PIN_SCK (J4 pin 4).
 * The sensor sees the teeth of a ring on the wheel.
 * The sensor output pulls the pin low for each tooth (open collector: the node's pull-up does the rest).
 * Channel 0 "wheel" gets, 20 times a second: speed in km/h and the pulse frequency in Hz. The channel is described in
 * wheel_channel.h, which 05_two_nodes includes too.
 */
#include "node_api.h"
#include "wheel_channel.h"

#define SENSOR_PIN            PIN_SCK
#define SENSOR_MIN_GAP_US     100U      /* ignore edges closer than this: noise */
#define TEETH_PER_REV         20.0f
#define TIRE_CIRCUMFERENCE_M  1.60f
#define SEND_PERIOD_MS        50U       /* 20 Hz */

static uint32_t last_send_ms;

/* pulses per second -> km/h: revolutions per second * metres per revolution * 3.6 */
static float pulses_hz_to_kmh(float pulses_hz)
{
    float revs_per_s = pulses_hz / TEETH_PER_REV;

    return revs_per_s * TIRE_CIRCUMFERENCE_M * 3.6f;
}

void user_setup(void)
{
    node_channel(WHEEL_CHANNEL, "wheel", wheel_fields, WHEEL_FIELD_COUNT);
    node_counter_begin(SENSOR_PIN, SENSOR_MIN_GAP_US);   /* counts in the background from now on */
}

void user_loop(void)
{
    if (node_millis() - last_send_ms >= SEND_PERIOD_MS) {
        last_send_ms += SEND_PERIOD_MS;
        float pulses_hz = node_counter_hz(SENSOR_PIN);
        node_send(WHEEL_CHANNEL, pulses_hz_to_kmh(pulses_hz), pulses_hz);
    }
}
