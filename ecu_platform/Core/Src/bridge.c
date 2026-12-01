/*
 * Transparent L2 bridge, Ethernet <-> HaLow (see bridge.h).
 *
 * WLAN RX callback ownership: mmwlan_register_rx_pkt_ext_cb hands us the mmpkt. The callback copies the 802.3 frame
 * into a free slot of a bounded queue (or counts a queue drop) and always releases the mmpkt, so it never blocks.
 * The "bridge" thread drains the queue. WLAN TX: mmwlan_alloc_mmpkt_for_tx + mmpkt_append_data + mmwlan_tx_pkt with
 * metadata.ra for frames to a host behind a STA; mmwlan_tx_pkt consumes the mmpkt whether it succeeds or not, and
 * mmwlan_tx_wait_until_ready(<= 10 ms) bounds the wait.
 */
#include "bridge.h"
#include "eth_if.h"
#include "main.h"
#include "mm_log.h"
#include "mmosal.h"
#include "mmwlan.h"
#include "netif.h"
#include "tx_api.h"
#include "wifi.h"
#include <string.h>

#define BRIDGE_THREAD_STACK     4096U
#define BRIDGE_THREAD_PRIORITY  7U
#define RXQ_SLOTS               24U
#define FRAME_MAX               1536U
#define FRAME_MIN               14U
#define AGING_MS                300000U
/* A frame from the WLAN whose source MAC was refreshed on our Ethernet port this recently is a reflection of
 * our own forwarded traffic (loop): drop it. An older ETH entry means the host has since moved to the far
 * side (station move): relearn it on WLAN. */
#define LOOP_REFLECT_MS         2000U
#define HOUSEKEEP_MS            1000U
#define TX_READY_TIMEOUT_MS     10U
#define LOG_EVENTS_MAX          24U

#define MS_TO_TICKS(ms)  ((ULONG)(((ms) * TX_TIMER_TICKS_PER_SECOND) / 1000UL))
#define S g_bridge_status

volatile struct bridge_status g_bridge_status = { .magic = BRIDGE_STATUS_MAGIC };

struct fdb_entry {
    uint8_t  mac[6];
    uint8_t  port;
    uint8_t  sta_ra[6];
    uint32_t last_seen;         /* tx_time_get() ticks */
};

struct rx_slot {
    uint16_t len;
    uint8_t  ta[6];
    uint8_t  data[FRAME_MAX];
};

static struct fdb_entry fdb[BRIDGE_FDB_SIZE];

static struct rx_slot rxq_slots[RXQ_SLOTS];
static uint8_t rxq_fifo[RXQ_SLOTS];
static uint32_t rxq_head, rxq_count;
static uint8_t rxq_free[RXQ_SLOTS];
static uint32_t rxq_free_count;

static TX_THREAD bridge_thread;
static ULONG bridge_stack[BRIDGE_THREAD_STACK / sizeof(ULONG)];
static TX_SEMAPHORE bridge_sem;
static TX_MUTEX local_mutex;        /* serialises the local stack (shared tx buffer) between threads */
static volatile int garp_pending;
static volatile int created;
static uint32_t log_events;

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

static int is_multicast(const uint8_t *mac)
{
    return (mac[0] & 1U) != 0U;
}

static int mac_eq(const uint8_t *a, const uint8_t *b)
{
    return memcmp(a, b, 6) == 0;
}

static void log_event(const char *what, const uint8_t *mac, unsigned port)
{
    if (log_events < LOG_EVENTS_MAX) {
        log_events++;
        mm_log_printf("bridge: %s %02x:%02x:%02x:%02x:%02x:%02x port %u\n", what, mac[0], mac[1], mac[2], mac[3],
                      mac[4], mac[5], port);
    }
}

/* ---- FDB ---- */

static void fdb_count_update(void)
{
    uint32_t n = 0;

    for (uint32_t i = 0; i < BRIDGE_FDB_SIZE; i++) {
        if (fdb[i].port != BRIDGE_PORT_NONE) {
            n++;
        }
    }
    S.fdb_count = n;
}

static void fdb_learn(const uint8_t *mac, uint8_t port, const uint8_t *ra)
{
    uint32_t i, slot = BRIDGE_FDB_SIZE, oldest = 0;
    uint32_t p;
    int is_new = 0, moved = 0;

    if (is_multicast(mac)) {
        return;
    }
    p = lock();
    for (i = 0; i < BRIDGE_FDB_SIZE; i++) {
        if (fdb[i].port != BRIDGE_PORT_NONE && mac_eq(fdb[i].mac, mac)) {
            slot = i;
            break;
        }
    }
    if (slot == BRIDGE_FDB_SIZE) {
        for (i = 0; i < BRIDGE_FDB_SIZE; i++) {
            if (fdb[i].port == BRIDGE_PORT_NONE) {
                slot = i;
                break;
            }
            if ((LONG)(fdb[oldest].last_seen - fdb[i].last_seen) > 0) {
                oldest = i;
            }
        }
        if (slot == BRIDGE_FDB_SIZE) {
            slot = oldest;
            S.fdb_full_evictions++;
        }
        memcpy(fdb[slot].mac, mac, 6);
        is_new = 1;
    } else if (fdb[slot].port != port) {
        moved = 1;
    }
    fdb[slot].port = port;
    if (ra != NULL) {
        memcpy(fdb[slot].sta_ra, ra, 6);
    } else {
        memset(fdb[slot].sta_ra, 0, 6);
    }
    fdb[slot].last_seen = tx_time_get();
    if (is_new) {
        fdb_count_update();
    }
    unlock(p);
    if (is_new || moved) {
        log_event(is_new ? "learn" : "move", mac, port);
    }
}

/* Copy of the entry for mac; returns its port or BRIDGE_PORT_NONE. */
static uint8_t fdb_lookup(const uint8_t *mac, uint8_t *ra_out)
{
    uint8_t port = BRIDGE_PORT_NONE;
    uint32_t p = lock();

    for (uint32_t i = 0; i < BRIDGE_FDB_SIZE; i++) {
        if (fdb[i].port != BRIDGE_PORT_NONE && mac_eq(fdb[i].mac, mac)) {
            port = fdb[i].port;
            if (ra_out != NULL) {
                memcpy(ra_out, fdb[i].sta_ra, 6);
            }
            break;
        }
    }
    unlock(p);
    return port;
}

/* Non-zero if mac is on the Ethernet port and was refreshed within LOOP_REFLECT_MS. */
static int fdb_eth_recent(const uint8_t *mac)
{
    int recent = 0;
    uint32_t now = tx_time_get();
    uint32_t p = lock();

    for (uint32_t i = 0; i < BRIDGE_FDB_SIZE; i++) {
        if (fdb[i].port == BRIDGE_PORT_ETH && mac_eq(fdb[i].mac, mac)) {
            uint32_t age = (uint32_t)(now - fdb[i].last_seen) * (1000U / TX_TIMER_TICKS_PER_SECOND);

            recent = (age < LOOP_REFLECT_MS);
            break;
        }
    }
    unlock(p);
    return recent;
}

static void fdb_housekeeping(void)
{
    uint32_t now = tx_time_get();
    uint32_t p = lock();

    for (uint32_t i = 0; i < BRIDGE_FDB_SIZE; i++) {
        uint32_t age = (uint32_t)(now - fdb[i].last_seen) * (1000U / TX_TIMER_TICKS_PER_SECOND);

        if (fdb[i].port != BRIDGE_PORT_NONE && age >= AGING_MS) {
            fdb[i].port = BRIDGE_PORT_NONE;
        }
        S.fdb[i].port = fdb[i].port;
        memcpy((void *)S.fdb[i].mac, fdb[i].mac, 6);
        memcpy((void *)S.fdb[i].sta_ra, fdb[i].sta_ra, 6);
        S.fdb[i].age_ms = (fdb[i].port != BRIDGE_PORT_NONE) ? age : 0U;
    }
    fdb_count_update();
    unlock(p);
}

/* ---- ports ---- */

static int wlan_linked(void)
{
    return g_wifi_status.link_up != 0U;
}

static int wlan_is_ap(void)
{
    return g_wifi_status.role == WIFI_ROLE_AP;
}

/* One frame onto the HaLow link. ra: receiver address for a host behind a STA (AP) or NULL. 0 on success. */
static int wlan_send(const uint8_t *frame, uint16_t len, const uint8_t *ra)
{
    struct mmwlan_tx_metadata md = MMWLAN_TX_METADATA_INIT;
    struct mmpkt *pkt;
    struct mmpktview *view;
    uint8_t ra_copy[6];
    enum mmwlan_status st;

    /* The VIF cannot be inferred for every frame (AP: "Unable to infer VIF ID"), so always name it. */
    md.vif = wlan_is_ap() ? MMWLAN_VIF_AP : MMWLAN_VIF_STA;

    if (!wlan_linked()) {
        S.wlan_tx_not_linked++;
        return -1;
    }
    if (mmwlan_tx_wait_until_ready(TX_READY_TIMEOUT_MS) != MMWLAN_SUCCESS) {
        S.wlan_tx_timeout++;
        return -1;
    }
    pkt = mmwlan_alloc_mmpkt_for_tx(len, 0);
    if (pkt == NULL) {
        S.wlan_tx_fail++;
        return -1;
    }
    view = mmpkt_open(pkt);
    mmpkt_append_data(view, frame, len);
    mmpkt_close(&view);
    if (ra != NULL) {
        memcpy(ra_copy, ra, 6);
        md.ra = ra_copy;
    }
    st = mmwlan_tx_pkt(pkt, &md);       /* consumes pkt */
    if (st != MMWLAN_SUCCESS) {
        S.wlan_tx_fail++;
        return -1;
    }
    S.wlan_tx_ok++;
    S.wlan_tx_bytes += len;
    return 0;
}

static int eth_send(const uint8_t *frame, uint16_t len)
{
    if (eth_if_send(frame, len) != 0) {
        S.eth_tx_fail++;
        return -1;
    }
    return 0;
}

/* Number of authorized stations (AP). */
static uint32_t ap_authorized_count(void)
{
    uint32_t n = 0;

    for (uint32_t i = 0; i < WIFI_MAX_AP_STAS; i++) {
        if (g_wifi_status.ap_sta[i].used && g_wifi_status.ap_sta[i].state == 3U) {
            n++;
        }
    }
    return n;
}

/*
 * Flood a frame to the HaLow side. Broadcast/multicast: one copy (the AP sends it to the BSS, the STA to the AP).
 * Unknown unicast: STA one copy to the AP; AP one copy per authorized STA with ra set.
 * Returns the number of copies sent.
 */
static uint32_t wlan_flood(const uint8_t *frame, uint16_t len)
{
    uint32_t sent = 0;

    if (!wlan_is_ap() || is_multicast(frame)) {
        return (wlan_send(frame, len, NULL) == 0) ? 1U : 0U;
    }
    for (uint32_t i = 0; i < WIFI_MAX_AP_STAS; i++) {
        uint8_t mac[6];

        if (!(g_wifi_status.ap_sta[i].used && g_wifi_status.ap_sta[i].state == 3U)) {
            continue;
        }
        for (uint32_t k = 0; k < 6U; k++) {
            mac[k] = g_wifi_status.ap_sta[i].mac[k];
        }
        if (wlan_send(frame, len, mac) == 0) {
            if (sent > 0U) {
                S.flood_copies++;
            }
            sent++;
        }
    }
    return sent;
}

/* ---- local stack ---- */

static void local_input(const uint8_t *frame, uint16_t len)
{
    (void)tx_mutex_get(&local_mutex, TX_WAIT_FOREVER);
    netif_input(frame, len);
    (void)tx_mutex_put(&local_mutex);
}

/* Forwarding decision for a frame the local stack originates (source = our Ethernet MAC). */
int bridge_local_send(const uint8_t *frame, uint16_t len)
{
    uint8_t ra[6];
    uint8_t port;
    int rc = -1;

    if (len < FRAME_MIN) {
        return -1;
    }
    port = is_multicast(frame) ? BRIDGE_PORT_NONE : fdb_lookup(frame, ra);
    if (port == BRIDGE_PORT_WLAN) {
        return wlan_send(frame, len, wlan_is_ap() ? ra : NULL);
    }
    if (port == BRIDGE_PORT_ETH) {
        return eth_send(frame, len);
    }
    /* Broadcast / unknown unicast: both ports. */
    if (eth_send(frame, len) == 0) {
        rc = 0;
    }
    if (wlan_linked() && wlan_flood(frame, len) > 0U) {
        rc = 0;
    }
    return rc;
}

static void send_garp(void)
{
    (void)tx_mutex_get(&local_mutex, TX_WAIT_FOREVER);
    netif_link_up();
    (void)tx_mutex_put(&local_mutex);
}

void bridge_eth_link_up(void)
{
    mm_log_printf("bridge: eth link up\n");
    send_garp();
}

void bridge_eth_link_down(void)
{
    uint32_t n = 0;
    uint32_t p = lock();

    for (uint32_t i = 0; i < BRIDGE_FDB_SIZE; i++) {
        if (fdb[i].port == BRIDGE_PORT_ETH) {
            fdb[i].port = BRIDGE_PORT_NONE;
            n++;
        }
    }
    fdb_count_update();
    unlock(p);
    mm_log_printf("bridge: eth down, flushed %u\n", (unsigned)n);
}

void bridge_wlan_link_changed(int up)
{
    S.wlan_link_up = (uint32_t)up;
    mm_log_printf("bridge: wlan link %s\n", up ? "up" : "down");
    if (up && created) {
        garp_pending = 1;
        (void)tx_semaphore_ceiling_put(&bridge_sem, 1);
    }
}

/* ---- Ethernet RX ---- */

void bridge_eth_input(const uint8_t *frame, uint16_t len)
{
    const uint8_t *dst = frame;
    const uint8_t *src = frame + 6;
    uint8_t ra[6];
    uint8_t port;

    S.eth_rx++;
    if (len < FRAME_MIN) {
        return;
    }
    fdb_learn(src, BRIDGE_PORT_ETH, NULL);

    if (mac_eq(dst, eth_if_mac())) {
        S.eth_to_local++;
        local_input(frame, len);
        return;
    }
    if (is_multicast(dst)) {
        S.eth_to_local++;
        local_input(frame, len);
        if (wlan_flood(frame, len) > 0U) {
            S.eth_to_wlan++;
        }
        return;
    }
    port = fdb_lookup(dst, ra);
    if (port == BRIDGE_PORT_ETH) {
        S.eth_drop_same_seg++;
    } else if (port == BRIDGE_PORT_WLAN) {
        if (wlan_send(frame, len, wlan_is_ap() ? ra : NULL) == 0) {
            S.eth_to_wlan++;
        }
    } else if (wlan_flood(frame, len) > 0U) {
        S.eth_to_wlan++;
    }
}

/* ---- WLAN RX ---- */

static void wlan_rx_cb(struct mmpkt *pkt, const struct mmwlan_rx_metadata *md, void *arg)
{
    struct mmpktview *view;
    uint32_t len, p;
    uint8_t *data;
    int slot = -1;

    (void)arg;
    view = mmpkt_open(pkt);
    len = mmpkt_get_data_length(view);
    data = mmpkt_get_data_start(view);
    if (created && len >= FRAME_MIN && len <= FRAME_MAX) {
        p = lock();
        if (rxq_free_count > 0U) {
            slot = rxq_free[--rxq_free_count];
        }
        unlock(p);
    }
    if (slot >= 0) {
        struct rx_slot *s = &rxq_slots[slot];

        s->len = (uint16_t)len;
        memcpy(s->data, data, len);
        if (md != NULL && md->ta != NULL) {
            memcpy(s->ta, md->ta, 6);
        } else {
            memset(s->ta, 0, 6);
        }
        p = lock();
        rxq_fifo[(rxq_head + rxq_count) % RXQ_SLOTS] = (uint8_t)slot;
        rxq_count++;
        unlock(p);
        (void)tx_semaphore_ceiling_put(&bridge_sem, 1);
    } else {
        S.queue_drops++;
    }
    mmpkt_close(&view);
    mmpkt_release(pkt);
}

static void wlan_rx_process(const uint8_t *frame, uint16_t len, const uint8_t *ta)
{
    const uint8_t *dst = frame;
    const uint8_t *src = frame + 6;
    uint8_t ra[6];
    uint8_t port;

    S.wlan_rx++;
    S.wlan_rx_bytes += len;
    /* Loop guard: our own Ethernet MAC is always dropped; a host on the Ethernet side only if it was seen there
     * within LOOP_REFLECT_MS (reflected broadcast). Otherwise it moved: relearn on WLAN below. */
    if (mac_eq(src, eth_if_mac())) {
        S.wlan_drop_loop++;
        return;
    }
    if (fdb_lookup(src, NULL) == BRIDGE_PORT_ETH) {
        if (fdb_eth_recent(src)) {
            S.wlan_drop_loop++;
            return;
        }
        S.wlan_station_moves++;
    }
    fdb_learn(src, BRIDGE_PORT_WLAN, ta);

    if (mac_eq(dst, eth_if_mac())) {
        S.wlan_to_local++;
        local_input(frame, len);
        return;
    }
    if (is_multicast(dst)) {
        S.wlan_to_local++;
        local_input(frame, len);
        if (eth_send(frame, len) == 0) {
            S.wlan_to_eth++;
        }
        /* AP with several STAs: they must see each other's broadcasts too. */
        if (wlan_is_ap() && ap_authorized_count() > 1U && wlan_send(frame, len, NULL) == 0) {
            S.flood_copies++;
        }
        return;
    }
    port = fdb_lookup(dst, ra);
    if (port == BRIDGE_PORT_WLAN) {
        if (wlan_is_ap() && memcmp(ra, ta, 6) != 0) {
            (void)wlan_send(frame, len, ra);        /* STA-to-STA through the AP */
        } else {
            S.wlan_drop_same_seg++;
        }
        return;
    }
    if (eth_send(frame, len) == 0) {
        S.wlan_to_eth++;
    }
}

void bridge_wlan_attach(void)
{
    enum mmwlan_status st = mmwlan_register_rx_pkt_ext_cb(MMWLAN_VIF_UNSPECIFIED, wlan_rx_cb, NULL);

    mm_log_printf("bridge: wlan rx callback registered (%d)\n", (int)st);
}

/* ---- thread ---- */

static void bridge_thread_entry(ULONG arg)
{
    ULONG next_housekeep = tx_time_get();

    (void)arg;
    for (;;) {
        ULONG now = tx_time_get();
        ULONG wait = ((LONG)(next_housekeep - now) > 0) ? (next_housekeep - now) : 0U;

        (void)tx_semaphore_get(&bridge_sem, wait);

        for (;;) {
            struct rx_slot *s;
            uint32_t p = lock();
            int slot = -1;

            if (rxq_count > 0U) {
                slot = rxq_fifo[rxq_head];
                rxq_head = (rxq_head + 1U) % RXQ_SLOTS;
                rxq_count--;
            }
            unlock(p);
            if (slot < 0) {
                break;
            }
            s = &rxq_slots[slot];
            wlan_rx_process(s->data, s->len, s->ta);
            p = lock();
            rxq_free[rxq_free_count++] = (uint8_t)slot;
            unlock(p);
        }
        if (garp_pending) {
            garp_pending = 0;
            send_garp();
        }
        if ((LONG)(tx_time_get() - next_housekeep) >= 0) {
            fdb_housekeeping();
            next_housekeep = tx_time_get() + MS_TO_TICKS(HOUSEKEEP_MS);
        }
    }
}

void bridge_create(void)
{
    for (uint32_t i = 0; i < RXQ_SLOTS; i++) {
        rxq_free[i] = (uint8_t)i;
    }
    rxq_free_count = RXQ_SLOTS;
    if (tx_semaphore_create(&bridge_sem, "bridge", 0) != TX_SUCCESS ||
        tx_mutex_create(&local_mutex, "bridge_local", TX_INHERIT) != TX_SUCCESS ||
        tx_thread_create(&bridge_thread, "bridge", bridge_thread_entry, 0, bridge_stack, sizeof(bridge_stack),
                         BRIDGE_THREAD_PRIORITY, BRIDGE_THREAD_PRIORITY, TX_NO_TIME_SLICE,
                         TX_AUTO_START) != TX_SUCCESS) {
        Error_Handler();
    }
    created = 1;
}
