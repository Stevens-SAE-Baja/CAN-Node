/*
 * Vehicle ECU application hooks (ecu_app.h): the CAN node link is the only application thread; the UDP service
 * is service.c.
 */
#include "ecu_app.h"
#include "can_if.h"

void ecu_app_create(void)
{
    can_if_create();
}

void ecu_app_net_input(const uint8_t *frame, uint16_t len)
{
    (void)frame;
    (void)len;
}
