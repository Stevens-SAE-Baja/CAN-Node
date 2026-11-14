/*
 * Bring-up self-test, NOT a network stack: a minimal ARP + ICMPv4 echo responder at a static IP
 * (ECU_IP_ADDR_BYTES) so a PC can ping the board. Placeholder until a real stack (e.g. NetX Duo) goes in.
 */
#ifndef NET_SELFTEST_H
#define NET_SELFTEST_H

#include <stdint.h>

/* Feed one received Ethernet frame (without FCS). Anything not ARP/ping for us is ignored. */
void net_selftest_input(const uint8_t *frame, uint16_t len);

/* Link came up: announce ourselves with a gratuitous ARP. */
void net_selftest_link_up(void);

#endif /* NET_SELFTEST_H */
