/*
 * Board hooks of the OTA relay (ecu_platform/Core/Inc/ota_relay.h): CAN transmit through can_if.c, node liveness from
 * the node table, and the waiting primitives of the OTA thread.
 */
#include "ota_relay.h"
#include "can_if.h"
#include "nodes.h"
#include "tx_api.h"

int ota_relay_port_can_send(uint32_t id, const uint8_t d[8])
{
    return can_if_tx(id, d);
}

void ota_relay_port_can_abort(void)
{
    can_if_tx_abort();
}

void ota_relay_port_sleep(void)
{
    tx_thread_sleep(1);
}

/* The FDCAN TX FIFO holds 3 frames (~0.4 ms of bus time): give the CPU away without sleeping a whole tick. */
void ota_relay_port_tx_wait(void)
{
    tx_thread_relinquish();
}

int ota_relay_port_node_hb(uint32_t node, uint32_t *uptime_ms, uint32_t *age_ms)
{
    return nodes_hb(node, uptime_ms, age_ms);
}
