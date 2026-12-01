/*
 * Base station poller: every BASE_POLL_MS the base station sends the UDP command "telem" from its IP, port
 * BASE_POLL_PORT, to the vehicle ECU's UDP service port (4210) across the HaLow bridge and caches the vehicle's JSON
 * reply. The `vehicle` command of the base station's own service returns the cache.
 * Statistics in g_base_poll (magic 0xBA5E0001) for SWD / gdb.
 *
 * One request is outstanding at a time. A reply counts if it arrives before the next poll (window = poll period,
 * at most 1000 ms). The request carries no sequence number, so a reply to an expired request that arrives while the
 * next request is outstanding is taken as that request's reply (only possible at a poll period <= 1000 ms with
 * RTT > period); replies arriving while nothing is outstanding after a lost poll are counted as "late".
 */
#ifndef BASE_POLL_H
#define BASE_POLL_H

#include <stdint.h>

#define BASE_POLL_MAGIC       0xBA5E0001UL
#define BASE_POLL_PORT        4212U       /* our UDP source port */
#define BASE_POLL_CACHE_MAX   1200U       /* longest cached vehicle reply (the `telem` reply is <= 1200 bytes) */

struct base_poll_status {
    uint32_t magic;
    uint8_t  vehicle_ip[4];
    uint8_t  vehicle_mac[6];
    uint8_t  mac_resolved;
    uint8_t  pad0;
    uint32_t period_ms;
    uint32_t arp_requests;
    uint32_t polls;
    uint32_t replies;
    uint32_t lost;
    uint32_t late;                  /* reply after its window */
    uint32_t bad_payload;           /* reply failing the JSON-object / printable-ASCII / length check */
    uint32_t consec_lost;
    uint32_t consec_lost_max;
    uint32_t rtt_last_ms;
    uint32_t rtt_min_ms;            /* 0xFFFFFFFF until the first reply */
    uint32_t rtt_max_ms;
    uint32_t rtt_avg_x10_ms;        /* average x 10 over all replies */
    uint32_t last_reply_ms;         /* uptime ms of the last accepted reply (0 = none yet) */
    uint32_t cache_len;             /* 0 = nothing cached yet */
};

extern volatile struct base_poll_status g_base_poll;

void base_poll_create(void);

/* Local-stack input hook (any frame handed to the local stack, via ecu_app_net_input, non-consuming): ARP from the vehicle and its UDP
 * reply (vehicle:4210 -> us:4212). Runs with the bridge's local mutex held. */
void base_poll_input(const uint8_t *frame, uint16_t len);

/* Cached vehicle reply: returns a pointer (not NUL terminated) and its length, or NULL / 0 before the first reply;
 * age_ms = time since arrival, rtt_ms = RTT of that reply. The pointer is only valid while the caller holds the
 * bridge's local mutex (i.e. inside ecu_app_service), which is what serialises it against the writer. */
const char *base_poll_cache_get(uint32_t *len, uint32_t *age_ms, uint32_t *rtt_ms);

#endif /* BASE_POLL_H */
