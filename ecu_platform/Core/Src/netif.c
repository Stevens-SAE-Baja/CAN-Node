/*
 * Minimal static-IP ARP + ICMPv4 echo + UDP responder, not a general network stack (see netif.h). Runs in the bridge's
 * local-input context (bridge local mutex held).
 * All parsing uses explicit big-endian byte helpers; nothing is cast to a packed struct.
 */
#include "netif.h"
#include "bridge.h"
#include "ecu_app.h"
#include "ota.h"
#include "eth_if.h"

/* Output goes through the bridge's forwarding decision. */
#define OUT_SEND(f, l) bridge_local_send((f), (l))

#ifndef ECU_IP_ADDR_BYTES
#error "ECU_IP_ADDR_BYTES must be defined (set ECU_IP_ADDR in the CMake cache)"
#endif

#define ETH_HDR_LEN     14U
#define ARP_LEN         28U
#define IP_HDR_MIN      20U
#define ICMP_HDR_LEN    8U
#define UDP_HDR_LEN     8U
#define FRAME_MAX       1536U

static const uint8_t our_ip[4] = { ECU_IP_ADDR_BYTES };
static const uint8_t bcast_mac[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };

static uint8_t tx_frame[FRAME_MAX];

static uint16_t get16(const uint8_t *p)
{
    return (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
}

static void put16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v >> 8);
    p[1] = (uint8_t)v;
}

static void copy(uint8_t *dst, const uint8_t *src, uint32_t n)
{
    for (uint32_t i = 0; i < n; i++) {
        dst[i] = src[i];
    }
}

static int equal(const uint8_t *a, const uint8_t *b, uint32_t n)
{
    for (uint32_t i = 0; i < n; i++) {
        if (a[i] != b[i]) {
            return 0;
        }
    }
    return 1;
}

/* RFC 1071 Internet checksum over n bytes; returns the value to store (already complemented). */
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

/* Build an ARP packet (reply or gratuitous) into tx_frame and send it. */
static int send_arp(uint16_t oper, const uint8_t *dst_mac, const uint8_t *tha, const uint8_t *tpa)
{
    uint8_t *a = tx_frame + ETH_HDR_LEN;

    copy(tx_frame, dst_mac, 6);
    copy(tx_frame + 6, eth_if_mac(), 6);
    put16(tx_frame + 12, 0x0806);
    put16(a + 0, 1);            /* htype: Ethernet */
    put16(a + 2, 0x0800);       /* ptype: IPv4 */
    a[4] = 6;
    a[5] = 4;
    put16(a + 6, oper);
    copy(a + 8, eth_if_mac(), 6);
    copy(a + 14, our_ip, 4);
    copy(a + 18, tha, 6);
    copy(a + 24, tpa, 4);
    return OUT_SEND(tx_frame, ETH_HDR_LEN + ARP_LEN);
}

static void handle_arp(const uint8_t *f, uint16_t len)
{
    const uint8_t *a = f + ETH_HDR_LEN;

    if (len < ETH_HDR_LEN + ARP_LEN) {
        return;
    }
    if (get16(a) != 1 || get16(a + 2) != 0x0800 || a[4] != 6 || a[5] != 4 || get16(a + 6) != 1) {
        return;
    }
    if (!equal(a + 24, our_ip, 4)) {
        return;
    }
    /* Reply to the sender hardware/protocol address. */
    if (send_arp(2, a + 8, a + 8, a + 14) == 0) {
        g_eth_status.arp_replies++;
    }
}

/* UDP datagram to our IP on the application port: build the reply (swapped MACs/IPs/ports) directly in tx_frame. */
static void handle_udp(const uint8_t *f, const uint8_t *ip, uint32_t ihl, uint32_t total)
{
    const uint8_t *udp = ip + ihl;
    uint32_t ulen = get16(udp + 4);
    uint32_t n;

    uint16_t dport = get16(udp + 2);

    if ((dport != ECU_APP_UDP_PORT && dport != ECU_OTA_UDP_PORT) || ulen < UDP_HDR_LEN || ulen > total - ihl) {
        return;
    }
    uint8_t *r = tx_frame + ETH_HDR_LEN;
    uint8_t *rudp = r + IP_HDR_MIN;
    char *payload = (char *)(rudp + UDP_HDR_LEN);

    if (dport == ECU_OTA_UDP_PORT) {
        /* Binary OTA protocol (ota.h). Anything that is not a well-formed request gets no reply: the base station's
         * poller also receives the vehicle's JSON replies on this port. */
        n = ota_service(udp + UDP_HDR_LEN, ulen - UDP_HDR_LEN, (uint8_t *)payload, OTA_REPLY_MAX);
        if (n > OTA_REPLY_MAX) {
            return;
        }
    } else {
        n = ecu_app_service(udp + UDP_HDR_LEN, ulen - UDP_HDR_LEN, payload, ECU_APP_REPLY_MAX);
        if (n > ECU_APP_REPLY_MAX) {
            return;
        }
    }
    if (n == 0U) {
        return;
    }
    copy(tx_frame, f + 6, 6);
    copy(tx_frame + 6, eth_if_mac(), 6);
    put16(tx_frame + 12, 0x0800);

    r[0] = 0x45;
    r[1] = 0;
    put16(r + 2, (uint16_t)(IP_HDR_MIN + UDP_HDR_LEN + n));
    put16(r + 4, 0);
    put16(r + 6, 0);
    r[8] = 64;
    r[9] = 17;
    put16(r + 10, 0);
    copy(r + 12, our_ip, 4);
    copy(r + 16, ip + 12, 4);
    put16(r + 10, inet_checksum(r, IP_HDR_MIN));

    put16(rudp + 0, dport);
    put16(rudp + 2, get16(udp + 0));
    put16(rudp + 4, (uint16_t)(UDP_HDR_LEN + n));
    put16(rudp + 6, 0);         /* UDP checksum 0 = none (IPv4) */

    (void)OUT_SEND(tx_frame, (uint16_t)(ETH_HDR_LEN + IP_HDR_MIN + UDP_HDR_LEN + n));
}

static void handle_ipv4(const uint8_t *f, uint16_t len)
{
    const uint8_t *ip = f + ETH_HDR_LEN;
    uint32_t ihl, total, icmp_len;

    if (len < ETH_HDR_LEN + IP_HDR_MIN || (ip[0] >> 4) != 4) {
        return;
    }
    ihl = (uint32_t)(ip[0] & 0x0FU) * 4U;
    total = get16(ip + 2);
    if (ihl < IP_HDR_MIN || total < ihl + ICMP_HDR_LEN || ETH_HDR_LEN + total > len) {
        return;
    }
    if (!equal(ip + 16, our_ip, 4)) {
        return;
    }
    if ((get16(ip + 6) & 0x3FFFU) != 0U) {      /* MF set or fragment offset != 0 */
        return;
    }
    if (ip[9] == 17) {                          /* total >= ihl + 8 (checked above) covers the UDP header */
        handle_udp(f, ip, ihl, total);
        return;
    }
    if (ip[9] != 1) {
        return;
    }
    const uint8_t *icmp = ip + ihl;
    if (icmp[0] != 8 || icmp[1] != 0) {
        return;
    }

    icmp_len = total - ihl;
    if (ETH_HDR_LEN + IP_HDR_MIN + icmp_len > FRAME_MAX) {
        return;
    }

    /* Reply: Ethernet, then a fresh 20-byte IP header (options dropped), then the ICMP part. */
    uint8_t *r = tx_frame + ETH_HDR_LEN;
    uint8_t *ricmp = r + IP_HDR_MIN;

    copy(tx_frame, f + 6, 6);
    copy(tx_frame + 6, eth_if_mac(), 6);
    put16(tx_frame + 12, 0x0800);

    r[0] = 0x45;
    r[1] = 0;
    put16(r + 2, (uint16_t)(IP_HDR_MIN + icmp_len));
    put16(r + 4, 0);            /* identification */
    put16(r + 6, 0);            /* flags/fragment */
    r[8] = 64;
    r[9] = 1;
    put16(r + 10, 0);
    copy(r + 12, our_ip, 4);
    copy(r + 16, ip + 12, 4);
    put16(r + 10, inet_checksum(r, IP_HDR_MIN));

    copy(ricmp, icmp, icmp_len);
    ricmp[0] = 0;               /* echo reply */
    put16(ricmp + 2, 0);
    put16(ricmp + 2, inet_checksum(ricmp, icmp_len));

    if (OUT_SEND(tx_frame, (uint16_t)(ETH_HDR_LEN + IP_HDR_MIN + icmp_len)) == 0) {
        g_eth_status.icmp_replies++;
    }
}

void netif_input(const uint8_t *frame, uint16_t len)
{
    if (len < ETH_HDR_LEN) {
        return;
    }
    ecu_app_net_input(frame, len);      /* non-consuming: the application sees every frame first */
    switch (get16(frame + 12)) {
    case 0x0806: handle_arp(frame, len);  break;
    case 0x0800: handle_ipv4(frame, len); break;
    default:                              break;
    }
}

void netif_link_up(void)
{
    /* Gratuitous ARP: broadcast, sender = target = our IP. */
    (void)send_arp(1, bcast_mac, bcast_mac, our_ip);
}
