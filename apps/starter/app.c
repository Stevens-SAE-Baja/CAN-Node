/*
 * Your app. The base firmware calls these three functions; see GUIDE.md.
 * Try it first:  ./node sim starter
 */
#include "node_api.h"

/* Describe each channel once: a name and, per value, a name, a unit and a type. The vehicle then shows and records
 * it by itself. The table must be "static const" and the names literals: the node keeps pointers to them. */
static const struct node_field counter_fields[] = {
    { "count", "", NODE_U32, 0 },       /* name, unit, type, scale (0 = 1) */
};

static uint32_t counter;
static uint32_t last_send_ms;

/* Runs once at power-up. Set up pins, I2C, node_channel() and node_can_listen() here. */
void user_setup(void)
{
    node_channel(0, "counter", counter_fields, 1);      /* channel 0 (0..31), its name, the table, how many fields */
    node_log("hello from node %u", (unsigned)node_id());
}

/* Runs every APP_LOOP_MS. Read inputs, decide, send. Return quickly: never wait or loop forever in here. */
void user_loop(void)
{
    if (node_millis() - last_send_ms >= 1000U) {
        last_send_ms += 1000U;
        counter++;
        node_send(0, counter);                          /* channel 0: one value per field */
        node_log("sent counter %u", (unsigned)counter);
    }
}

/* Runs for each message you asked for with node_can_listen(). You can delete this function if you listen to nothing. */
void user_on_can(const struct node_can_msg *msg)
{
    (void)msg;
}
