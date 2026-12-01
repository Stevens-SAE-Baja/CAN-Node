/*
 * Base station application hooks (ecu_app.h): the poller thread, and the poller's view of the local stack's frames.
 * The UDP service is service.c.
 */
#include "ecu_app.h"
#include "base_poll.h"

void ecu_app_create(void)
{
    base_poll_create();
}

void ecu_app_net_input(const uint8_t *frame, uint16_t len)
{
    base_poll_input(frame, len);        /* vehicle ARP / "telem" UDP replies; non-consuming */
}
