/*
 * Minimal static-IP ARP + ICMPv4 echo + UDP responder, NOT a general network stack: it answers ARP for our IP, ping,
 * and hands UDP datagrams for ECU_APP_UDP_PORT to the application (ecu_app_service, ecu_app.h). It hangs off the
 * bridge (bridge.h) as the "local" port with the Ethernet MAC. No fragmentation, no IP options, no TCP.
 */
#ifndef NETIF_H
#define NETIF_H

#include <stdint.h>

/* Feed one received Ethernet frame (without FCS). Every frame is first shown to ecu_app_net_input(); anything not
 * ARP / ping / our UDP port for us is otherwise ignored. */
void netif_input(const uint8_t *frame, uint16_t len);

/* Link came up: announce ourselves with a gratuitous ARP. */
void netif_link_up(void);

#endif /* NETIF_H */
