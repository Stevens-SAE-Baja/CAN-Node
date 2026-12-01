/*
 * Transparent L2 bridge between the Ethernet port and the HaLow (morselib) link, 
 * The local "stack" (netif: ARP + ICMP echo + UDP) hangs off the bridge as a third port with the Ethernet MAC.
 *
 *   Ethernet RX (eth thread) -> bridge_eth_input()
 *   WLAN RX (morselib context) -> copied into a bounded queue -> "bridge" thread
 *   local stack output -> bridge_local_send()
 *
 * Status over SWD: g_bridge_status (magic 0xB81D0001).
 */
#ifndef BRIDGE_H
#define BRIDGE_H

#include <stdint.h>

#define BRIDGE_STATUS_MAGIC   0xB81D0001UL
#define BRIDGE_FDB_SIZE       32U

#define BRIDGE_PORT_NONE      0U
#define BRIDGE_PORT_ETH       1U
#define BRIDGE_PORT_WLAN      2U

struct bridge_fdb_view {
    uint8_t  mac[6];
    uint8_t  port;              /* BRIDGE_PORT_* (NONE = free) */
    uint8_t  pad;
    uint8_t  sta_ra[6];         /* WLAN entries: transmitter address the frame came from (AP: the STA to send to) */
    uint16_t pad2;
    uint32_t age_ms;            /* time since last seen, refreshed about once a second */
};

struct bridge_status {
    uint32_t magic;
    uint32_t eth_rx;
    uint32_t eth_to_wlan;
    uint32_t eth_to_local;
    uint32_t eth_drop_same_seg;
    uint32_t wlan_rx;
    uint32_t wlan_to_eth;
    uint32_t wlan_to_local;
    uint32_t wlan_drop_loop;
    uint32_t wlan_drop_same_seg;    /* WLAN frame for a host on the same HaLow STA (nothing to forward) */
    uint32_t wlan_tx_fail;
    uint32_t wlan_tx_timeout;
    uint32_t wlan_tx_not_linked;
    uint32_t queue_drops;
    uint32_t flood_copies;          /* extra per-STA copies of an unknown unicast (AP) or STA-to-STA rebroadcasts */
    uint32_t eth_tx_fail;
    uint32_t fdb_count;
    uint32_t fdb_full_evictions;
    uint32_t wlan_link_up;
    uint32_t wlan_station_moves;    /* WLAN frame from a MAC stale on ETH (>LOOP_REFLECT_MS): host moved, relearned */
    /* Throughput counters. All counters in this struct are uint32 and wrap; consumers must handle rollover. */
    uint32_t wlan_tx_ok;            /* frames accepted by mmwlan_tx_pkt, any origin (bridged, flooded copies, local) */
    uint32_t wlan_tx_bytes;         /* bytes of those frames (Ethernet frame length) */
    uint32_t wlan_rx_bytes;         /* bytes of frames counted in wlan_rx */
    struct bridge_fdb_view fdb[BRIDGE_FDB_SIZE];
};

extern volatile struct bridge_status g_bridge_status;

/* tx_application_define: create the bridge thread and queue. */
void bridge_create(void);

/* wifi thread, after mmwlan_boot(): register the WLAN RX callback. */
void bridge_wlan_attach(void);

/* Ethernet RX path (eth thread). */
void bridge_eth_input(const uint8_t *frame, uint16_t len);

/* Ethernet link came up (eth thread): announce on both ports. */
void bridge_eth_link_up(void);

/* Ethernet link went down (eth thread): flush FDB entries learned on the Ethernet port. */
void bridge_eth_link_down(void);

/* HaLow link state changed (any context, non-blocking): sends a gratuitous ARP when it comes up. */
void bridge_wlan_link_changed(int up);

/* Output of the local stack: forwarded per the FDB (WLAN / ETH / flood). */
int bridge_local_send(const uint8_t *frame, uint16_t len);

#endif /* BRIDGE_H */
