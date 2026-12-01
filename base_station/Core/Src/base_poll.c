/*
 * Base station poller (see base_poll.h). Frames are sent with bridge_local_send(); the vehicle's ARP and UDP reply
 * reach base_poll_input() through ecu_app_net_input() (the platform netif hook).
 *
 * Locking: the cache payload buffer is written only by base_poll_input() (local_input context, bridge local mutex
 * held) and read only by base_poll_cache_get() callers inside ecu_app_service (the same mutex), so it needs no lock
 * of its own and the poller thread never touches it. Everything the poller thread and base_poll_input() both
 * update (the request state, counters, RTT statistics, MAC) is protected by a short interrupt lock, the
 * sections are a handful of word accesses, whereas taking the (TX_INHERIT) local mutex from the
 * poller would make every poll wait behind a slow local_input / UDP service reply for no gain.
 */
#include "base_poll.h"
#include "bridge.h"
#include "ecu_app.h"
#include "eth_if.h"
#include "main.h"
#include "mm_log.h"
#include "tx_api.h"
#include "wifi.h"
#include <string.h>

#ifndef ECU_IP_ADDR_BYTES
#error "ECU_IP_ADDR_BYTES must be defined"
#endif
#ifndef VEHICLE_IP_BYTES
#error "VEHICLE_IP_BYTES must be defined"
#endif
#ifndef BASE_POLL_MS
#error "BASE_POLL_MS must be defined (BASE_POLL_MS cache variable)"
#endif

#define POLL_THREAD_STACK   2048U
#define POLL_THREAD_PRIO    9U          /* bridge thread is 7 */
#define ETH_HDR_LEN         14U
#define IP_HDR_LEN          20U
#define UDP_HDR_LEN         8U
#define VEHICLE_PORT        ECU_APP_UDP_PORT
#define ARP_RETRY_MS        1000U
#define REARP_AFTER_LOST    5U
#define MAX_WINDOW_MS       1000U
#define TICK_MS             10U

#define MS_TO_TICKS(ms)  ((ULONG)(((ms) * TX_TIMER_TICKS_PER_SECOND) / 1000UL))
#define P g_base_poll

static const char poll_cmd[] = "telem";
#define POLL_CMD_LEN        (sizeof(poll_cmd) - 1U)
#define POLL_FRAME_LEN      (ETH_HDR_LEN + IP_HDR_LEN + UDP_HDR_LEN + POLL_CMD_LEN)

volatile struct base_poll_status g_base_poll = {
    .magic = BASE_POLL_MAGIC,
    .vehicle_ip = { VEHICLE_IP_BYTES },
    .period_ms = BASE_POLL_MS,
    .rtt_min_ms = 0xFFFFFFFFUL,
};

static const uint8_t our_ip[4] = { ECU_IP_ADDR_BYTES };
static const uint8_t bcast_mac[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
static uint8_t frame_buf[POLL_FRAME_LEN > ETH_HDR_LEN + 28U ? POLL_FRAME_LEN : ETH_HDR_LEN + 28U];
static char cache[BASE_POLL_CACHE_MAX];             /* local mutex, see above */
static uint32_t cache_ms, cache_rtt_ms;             /* arrival time / RTT of the cached reply (local mutex) */

/* Request state: interrupt lock. */
static uint8_t  pending;                            /* a request is outstanding */
static uint8_t  last_lost;                          /* the last request expired without a reply */
static uint32_t sent_ms;
static uint32_t rtt_sum_ms;

static TX_THREAD poll_thread;
static ULONG poll_stack[POLL_THREAD_STACK / sizeof(ULONG)];

static uint32_t now_ms(void)
{
    return (uint32_t)(((uint64_t)tx_time_get() * 1000U) / TX_TIMER_TICKS_PER_SECOND);
}

static inline uint32_t lock(void)
{
    uint32_t p = __get_PRIMASK();

    __disable_irq();
    return p;
}

static inline void unlock(uint32_t p)
{
    if (p == 0U) {
        __enable_irq();
    }
}

static uint16_t get16(const uint8_t *p)
{
    return (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
}

static void put16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v >> 8);
    p[1] = (uint8_t)v;
}

static uint16_t inet_checksum(const uint8_t *p, uint32_t n)
{
    uint32_t sum = 0;

    for (; n > 1U; n -= 2U, p += 2) {
        sum += get16(p);
    }
    if (n == 1U) {
        sum += (uint32_t)p[0] << 8;
    }
    while (sum >> 16) {
        sum = (sum & 0xFFFFU) + (sum >> 16);
    }
    return (uint16_t)~sum;
}

static uint32_t window_ms(void)
{
    return (P.period_ms < MAX_WINDOW_MS) ? P.period_ms : MAX_WINDOW_MS;
}

/* ---- receive ---- */

static void handle_arp(const uint8_t *f, uint16_t len)
{
    const uint8_t *a = f + ETH_HDR_LEN;
    uint32_t p;

    if (len < ETH_HDR_LEN + 28U || get16(a) != 1U || get16(a + 2) != 0x0800U || a[4] != 6U || a[5] != 4U) {
        return;
    }
    if (memcmp(a + 14, (const void *)P.vehicle_ip, 4) != 0) {   /* sender protocol address must be the vehicle */
        return;
    }
    p = lock();
    memcpy((void *)P.vehicle_mac, a + 8, 6);
    P.mac_resolved = 1;
    unlock(p);
}

/* Printable ASCII JSON object: '{' ... '}'. */
static int payload_ok(const uint8_t *s, uint32_t n)
{
    if (n < 2U || n > BASE_POLL_CACHE_MAX || s[0] != '{' || s[n - 1U] != '}') {
        return 0;
    }
    for (uint32_t i = 0; i < n; i++) {
        if (s[i] < ' ' || s[i] > '~') {
            return 0;
        }
    }
    return 1;
}

static void handle_udp_reply(const uint8_t *f, uint16_t len)
{
    const uint8_t *ip = f + ETH_HDR_LEN;
    const uint8_t *udp;
    uint32_t ihl, total, ulen, n, now, rtt, p;

    if (len < ETH_HDR_LEN + IP_HDR_LEN || (ip[0] >> 4) != 4U || ip[9] != 17U) {
        return;
    }
    ihl = (uint32_t)(ip[0] & 0x0FU) * 4U;
    total = get16(ip + 2);
    if (ihl < IP_HDR_LEN || total < ihl + UDP_HDR_LEN || ETH_HDR_LEN + total > len ||
        memcmp(ip + 16, our_ip, 4) != 0 || memcmp(ip + 12, (const void *)P.vehicle_ip, 4) != 0) {
        return;
    }
    udp = ip + ihl;
    ulen = get16(udp + 4);
    if (get16(udp) != VEHICLE_PORT || get16(udp + 2) != BASE_POLL_PORT || ulen < UDP_HDR_LEN || ulen > total - ihl) {
        return;
    }
    n = ulen - UDP_HDR_LEN;
    now = now_ms();

    p = lock();
    if (!pending) {
        if (last_lost) {
            P.late++;                       /* answer to an expired request */
            last_lost = 0;
        }
        unlock(p);
        return;
    }
    rtt = now - sent_ms;
    if (rtt > window_ms()) {
        unlock(p);                          /* the poller expires it (counted lost, then late if it was the one) */
        return;
    }
    if (!payload_ok(udp + UDP_HDR_LEN, n)) {
        P.bad_payload++;
        unlock(p);
        return;                             /* stays outstanding: a good reply may still follow, else it is lost */
    }
    pending = 0;
    P.replies++;
    P.consec_lost = 0;
    P.rtt_last_ms = rtt;
    rtt_sum_ms += rtt;
    if (rtt < P.rtt_min_ms) {
        P.rtt_min_ms = rtt;
    }
    if (rtt > P.rtt_max_ms) {
        P.rtt_max_ms = rtt;
    }
    P.rtt_avg_x10_ms = (rtt_sum_ms * 10U) / P.replies;
    P.last_reply_ms = (now != 0U) ? now : 1U;
    unlock(p);

    /* Cache: local mutex held by the caller, the poller never reads it (see the file comment). */
    memcpy(cache, udp + UDP_HDR_LEN, n);
    cache_ms = now;
    cache_rtt_ms = rtt;
    P.cache_len = n;
}

void base_poll_input(const uint8_t *frame, uint16_t len)
{
    if (len < ETH_HDR_LEN) {
        return;
    }
    switch (get16(frame + 12)) {
    case 0x0806: handle_arp(frame, len);       break;
    case 0x0800: handle_udp_reply(frame, len); break;
    default:                                   break;
    }
}

const char *base_poll_cache_get(uint32_t *len, uint32_t *age_ms, uint32_t *rtt_ms)
{
    if (P.cache_len == 0U) {
        *len = 0;
        *age_ms = 0;
        *rtt_ms = 0;
        return NULL;
    }
    *len = P.cache_len;
    *age_ms = now_ms() - cache_ms;
    *rtt_ms = cache_rtt_ms;
    return cache;
}

/* ---- transmit ---- */

static void send_arp_request(void)
{
    uint8_t *a = frame_buf + ETH_HDR_LEN;

    memset(frame_buf, 0, ETH_HDR_LEN + 28U);
    memcpy(frame_buf, bcast_mac, 6);
    memcpy(frame_buf + 6, eth_if_mac(), 6);
    put16(frame_buf + 12, 0x0806);
    put16(a + 0, 1);
    put16(a + 2, 0x0800);
    a[4] = 6;
    a[5] = 4;
    put16(a + 6, 1);
    memcpy(a + 8, eth_if_mac(), 6);
    memcpy(a + 14, our_ip, 4);
    memcpy(a + 24, (const void *)P.vehicle_ip, 4);
    P.arp_requests++;
    (void)bridge_local_send(frame_buf, ETH_HDR_LEN + 28U);
}

static void send_poll(void)
{
    uint8_t *ip = frame_buf + ETH_HDR_LEN;
    uint8_t *udp = ip + IP_HDR_LEN;
    uint32_t p = lock();

    memcpy(frame_buf, (const void *)P.vehicle_mac, 6);
    unlock(p);
    memcpy(frame_buf + 6, eth_if_mac(), 6);
    put16(frame_buf + 12, 0x0800);
    ip[0] = 0x45;
    ip[1] = 0;
    put16(ip + 2, IP_HDR_LEN + UDP_HDR_LEN + POLL_CMD_LEN);
    put16(ip + 4, (uint16_t)P.polls);
    put16(ip + 6, 0);
    ip[8] = 64;
    ip[9] = 17;
    put16(ip + 10, 0);
    memcpy(ip + 12, our_ip, 4);
    memcpy(ip + 16, (const void *)P.vehicle_ip, 4);
    put16(ip + 10, inet_checksum(ip, IP_HDR_LEN));

    put16(udp + 0, BASE_POLL_PORT);
    put16(udp + 2, VEHICLE_PORT);
    put16(udp + 4, UDP_HDR_LEN + POLL_CMD_LEN);
    put16(udp + 6, 0);                      /* UDP checksum 0 = none (IPv4), like netif.c */
    memcpy(udp + UDP_HDR_LEN, poll_cmd, POLL_CMD_LEN);
    (void)bridge_local_send(frame_buf, POLL_FRAME_LEN);
}

/* Expire the outstanding request once its window has passed. */
static void expire_pending(uint32_t now)
{
    uint32_t p = lock();

    if (pending && (now - sent_ms) > window_ms()) {
        pending = 0;
        last_lost = 1;
        P.lost++;
        P.consec_lost++;
        if (P.consec_lost > P.consec_lost_max) {
            P.consec_lost_max = P.consec_lost;
        }
    }
    unlock(p);
}

static void poll_thread_entry(ULONG arg)
{
    uint32_t last_arp_ms = 0, next_poll_ms = 0;
    int link_was_up = 0;

    (void)arg;
    for (;;) {
        uint32_t now;
        int link = (g_wifi_status.link_up != 0U);

        tx_thread_sleep(MS_TO_TICKS(TICK_MS));
        now = now_ms();

        if (link != link_was_up) {
            uint32_t p = lock();

            if (!link) {
                P.mac_resolved = 0;
                pending = 0;
            }
            unlock(p);
            mm_log_printf("base_poll: wlan link %s\n", link ? "up" : "down");
            link_was_up = link;
            last_arp_ms = now - ARP_RETRY_MS;
            next_poll_ms = now;
        }
        if (!link) {
            continue;
        }
        expire_pending(now);

        if (!P.mac_resolved) {
            if ((now - last_arp_ms) >= ARP_RETRY_MS) {
                last_arp_ms = now;
                send_arp_request();
            }
            continue;
        }
        if (P.consec_lost >= REARP_AFTER_LOST && (now - last_arp_ms) >= ARP_RETRY_MS) {
            /* Vehicle silent: re-resolve (keeps polling with the old MAC until the reply updates it). */
            last_arp_ms = now;
            send_arp_request();
        }
        if ((int32_t)(now - next_poll_ms) >= 0) {
            uint32_t p = lock();

            next_poll_ms += P.period_ms;
            if ((int32_t)(now - next_poll_ms) >= 0) {
                next_poll_ms = now + P.period_ms;
            }
            if (pending) {                  /* cannot happen (window <= period); expire defensively */
                pending = 0;
                P.lost++;
                P.consec_lost++;
                if (P.consec_lost > P.consec_lost_max) {
                    P.consec_lost_max = P.consec_lost;
                }
            }
            pending = 1;
            last_lost = 0;
            sent_ms = now;
            P.polls++;
            unlock(p);
            send_poll();
        }
    }
}

void base_poll_create(void)
{
    if (tx_thread_create(&poll_thread, "base_poll", poll_thread_entry, 0, poll_stack, sizeof(poll_stack),
                         POLL_THREAD_PRIO, POLL_THREAD_PRIO, TX_NO_TIME_SLICE, TX_AUTO_START) != TX_SUCCESS) {
        Error_Handler();
    }
}
