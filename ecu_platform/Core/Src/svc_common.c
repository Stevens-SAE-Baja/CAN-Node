/*
 * Shared UDP service helpers (see svc_common.h). Integer-only JSON via snprintf, every write bounded.
 */
#include "svc_common.h"
#include "bridge.h"
#include "ecu_app.h"
#include "tx_api.h"
#include "wifi.h"
#include <limits.h>
#include <stdarg.h>
#include <stdio.h>

#ifndef ECU_IP_ADDR_BYTES
#error "ECU_IP_ADDR_BYTES must be defined"
#endif

#define S g_wifi_status

static const uint8_t our_ip[4] = { ECU_IP_ADDR_BYTES };

void svc_out_init(struct svc_out *o, char *buf, uint32_t size)
{
    o->buf = buf;
    o->size = (size < ECU_APP_REPLY_MAX) ? size : ECU_APP_REPLY_MAX;
    o->len = 0;
    o->overflow = 0;
}

void svc_put(struct svc_out *o, const char *fmt, ...)
{
    va_list ap;
    int n;

    if (o->overflow) {
        return;
    }
    va_start(ap, fmt);
    n = vsnprintf(o->buf + o->len, o->size - o->len, fmt, ap);
    va_end(ap);
    if (n < 0 || (uint32_t)n >= o->size - o->len) {
        o->overflow = 1;
        return;
    }
    o->len += (uint32_t)n;
}

uint32_t svc_finish(struct svc_out *o)
{
    if (o->overflow) {
        o->len = 0;
        o->overflow = 0;
        svc_put(o, "{\"ok\":0,\"err\":\"overflow\"}");
    }
    return o->len;
}

void svc_reply_err(struct svc_out *o, const char *msg)
{
    svc_put(o, "{\"ok\":0,\"err\":\"%s\"}", msg);
}

uint32_t svc_uptime_ms(void)
{
    ULONG t = tx_time_get();

    return (uint32_t)(t / TX_TIMER_TICKS_PER_SECOND) * 1000U +
           (uint32_t)(t % TX_TIMER_TICKS_PER_SECOND) * 1000U / TX_TIMER_TICKS_PER_SECOND;
}

int svc_get_cmd(const uint8_t *req, uint32_t len, char *cmd, uint32_t cmd_size)
{
    uint32_t start = 0;

    while (start < len && req[start] <= ' ') {
        start++;
    }
    while (len > start && req[len - 1U] <= ' ') {
        len--;
    }
    len -= start;
    if (len >= cmd_size) {
        return -1;
    }
    for (uint32_t i = 0; i < len; i++) {
        char c = (char)req[start + i];

        cmd[i] = (c < ' ' || c > '~') ? '?' : c;
    }
    cmd[len] = '\0';
    return 0;
}

int svc_streq(const char *a, const char *b)
{
    while (*a != '\0' && *a == *b) {
        a++;
        b++;
    }
    return *a == *b;
}

int svc_starts_with(const char *s, const char *prefix)
{
    while (*prefix != '\0') {
        if (*s++ != *prefix++) {
            return 0;
        }
    }
    return 1;
}

int svc_parse_uint(const char **p, uint32_t *v)
{
    const char *s = *p;
    uint32_t val = 0;
    int digits = 0;

    while (*s == ' ') {
        s++;
    }
    while (*s >= '0' && *s <= '9' && digits < 6) {
        val = val * 10U + (uint32_t)(*s - '0');
        digits++;
        s++;
    }
    if (digits == 0 || (*s != '\0' && *s != ' ')) {
        return -1;
    }
    *v = val;
    *p = s;
    return 0;
}

void svc_put_radio_status(struct svc_out *o)
{
    const uint8_t *b = (S.role == WIFI_ROLE_AP) ? (const uint8_t *)S.ap_bssid : (const uint8_t *)S.sta_bssid;
    int32_t rssi = S.sta_rssi;
    uint32_t n;

    svc_put(o, "\"ok\":1,\"role\":\"%s\",\"ip\":\"%u.%u.%u.%u\",\"uptime_ms\":%lu,\"step\":%lu,\"link_up\":%lu,"
               "\"sta_state\":%lu,",
            (S.role == WIFI_ROLE_AP) ? "AP" : "STA", our_ip[0], our_ip[1], our_ip[2], our_ip[3],
            (unsigned long)svc_uptime_ms(), (unsigned long)S.step, (unsigned long)S.link_up,
            (unsigned long)S.sta_state);
    if (S.role == WIFI_ROLE_AP || rssi == INT32_MIN) {
        svc_put(o, "\"rssi\":null,");
    } else {
        svc_put(o, "\"rssi\":%ld,", (long)rssi);
    }
    svc_put(o, "\"bssid\":\"%02x:%02x:%02x:%02x:%02x:%02x\",\"ap_stas\":%lu,", b[0], b[1], b[2], b[3], b[4], b[5],
            (unsigned long)S.ap_sta_authorized);
    if (S.chan_valid) {
        svc_put(o, "\"chan\":{\"op_class\":%lu,\"s1g\":%lu,\"pri_bw\":%lu,\"pri_idx\":%lu},",
                (unsigned long)S.chan_op_class, (unsigned long)S.chan_s1g, (unsigned long)S.chan_pri_bw_mhz,
                (unsigned long)S.chan_pri_idx);
    } else {
        svc_put(o, "\"chan\":null,");
    }

    svc_put(o, "\"rc\":[");
    n = S.rc_count;
    if (n > WIFI_MAX_RC) {
        n = WIFI_MAX_RC;
    }
    for (uint32_t i = 0; i < n; i++) {
        svc_put(o, "%s{\"bw\":%u,\"mcs\":%u,\"sgi\":%u,\"sent\":%lu,\"ok\":%lu}", i ? "," : "",
                (unsigned)S.rc[i].bw_mhz, (unsigned)S.rc[i].mcs, (unsigned)S.rc[i].sgi, (unsigned long)S.rc[i].sent,
                (unsigned long)S.rc[i].ok);
    }
    svc_put(o, "],");

    svc_put(o, "\"bridge\":{\"wlan_rx\":%lu,\"wlan_tx\":%lu,\"wlan_tx_ok\":%lu,\"wlan_tx_fail\":%lu,"
               "\"eth_rx\":%lu,\"wlan_rx_bytes\":%lu,\"wlan_tx_bytes\":%lu},",
            (unsigned long)g_bridge_status.wlan_rx, (unsigned long)g_bridge_status.eth_to_wlan,
            (unsigned long)g_bridge_status.wlan_tx_ok, (unsigned long)g_bridge_status.wlan_tx_fail,
            (unsigned long)g_bridge_status.eth_rx, (unsigned long)g_bridge_status.wlan_rx_bytes,
            (unsigned long)g_bridge_status.wlan_tx_bytes);
    svc_put(o, "\"heap_free\":%lu,\"fatal\":%lu", (unsigned long)S.heap_free, (unsigned long)S.fatal_count);
}
