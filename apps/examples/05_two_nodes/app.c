/*
 * 05_two_nodes: listen to another node and react to its speed.
 * Node 1 (03_wheel_speed) sends the channel "wheel" (speed in km/h and the pulse frequency in Hz).
 * This node lights the LED while the speed is over the limit, and blinks it fast if node 1 goes quiet.
 *
 * Both apps include the same header, which holds the channel number and the field table. That is how two nodes agree
 * on the layout: node_get() reads a value by the table the sender used, so there is no byte layout to copy by hand.
 * In your own project, put such a header where both apps can include it.
 */
#include "node_api.h"
#include "../03_wheel_speed/wheel_channel.h"

#define WHEEL_NODE      1
#define SPEED_LIMIT_KMH 30.0f
#define TIMEOUT_MS      500U

static float speed_kmh;
static uint32_t last_message_ms;
static bool got_message;
static bool lost_logged;

static bool wheel_node_is_alive(uint32_t now_ms)
{
    return got_message && now_ms - last_message_ms < TIMEOUT_MS;
}

void user_setup(void)
{
    node_can_listen(WHEEL_NODE, WHEEL_CHANNEL);     /* without this, user_on_can() never hears node 1 */
}

/* Called from the same thread as user_loop(), one message at a time: plain variables are safe. */
void user_on_can(const struct node_can_msg *msg)
{
    if (msg->from_node == WHEEL_NODE && msg->channel == WHEEL_CHANNEL) {
        speed_kmh = (float)node_get(wheel_fields, WHEEL_FIELD_COUNT, msg->data, WHEEL_SPEED);   /* km/h */
        last_message_ms = node_millis();
        got_message = true;
        lost_logged = false;
    }
}

void user_loop(void)
{
    uint32_t now_ms = node_millis();

    if (wheel_node_is_alive(now_ms)) {
        node_led(speed_kmh > SPEED_LIMIT_KMH);
    } else if (got_message) {
        node_led((now_ms / 100U) % 2U == 0U);       /* timeout: blink fast, 5 Hz */
        if (!lost_logged) {
            lost_logged = true;
            node_log("no message from node %d for %u ms", WHEEL_NODE, (unsigned)TIMEOUT_MS);
        }
    }
}
