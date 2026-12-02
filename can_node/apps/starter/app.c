/*
 * Your app. The base firmware calls these three functions; see can_node/GUIDE.md.
 * Try it first:  ./node sim starter
 */
#include "node_api.h"

static uint32_t counter;
static uint32_t last_send_ms;

/* Runs once at power-up. Set up pins, I2C and node_can_listen() here. */
void user_setup(void)
{
    node_log("hello from node %u", (unsigned)node_id());
}

/* Runs every APP_LOOP_MS. Read inputs, decide, send. Return quickly: never wait or loop forever in here. */
void user_loop(void)
{
    if (node_millis() - last_send_ms >= 1000U) {
        last_send_ms += 1000U;
        counter++;
        node_can_send_i32(0, (int32_t)counter, 0);      /* channel 0: two 32-bit integers */
        node_log("sent counter %u", (unsigned)counter);
    }
}

/* Runs for each message you asked for with node_can_listen(). You can delete this function if you listen to nothing. */
void user_on_can(const struct node_can_msg *msg)
{
    (void)msg;
}
