/*
 * 05_two_nodes: listen to another node and react to its speed.
 * Node 1 (03_wheel_speed) sends the speed on its channel 0: a = km/h.
 * This node lights the LED while the speed is over the limit, and blinks it fast if node 1 goes quiet.
 */
#include "node_api.h"

#define WHEEL_NODE      1
#define WHEEL_CHANNEL   0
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
        speed_kmh = node_get_f32(msg->data, 0);     /* the layout node 1 packed: two floats */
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
