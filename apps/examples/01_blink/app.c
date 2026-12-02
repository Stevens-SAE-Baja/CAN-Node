/*
 * 01_blink: blink the LED without ever sleeping.
 *
 * The idea: user_loop() runs every 10 ms. Instead of waiting inside it, remember when you last did something
 * and compare with node_millis(). Your loop stays fast, and you can do many such timers side by side.
 */
#include "node_api.h"

#define BLINK_HALF_PERIOD_MS 500U

static uint32_t last_toggle_ms;
static bool led_is_on;

void user_setup(void)
{
    node_led(false);                    /* take over the LED from the base firmware */
}

void user_loop(void)
{
    /* Unsigned subtraction stays correct when node_millis() wraps around after 49 days. */
    if (node_millis() - last_toggle_ms >= BLINK_HALF_PERIOD_MS) {
        last_toggle_ms += BLINK_HALF_PERIOD_MS;
        led_is_on = !led_is_on;
        node_led(led_is_on);
    }
}
