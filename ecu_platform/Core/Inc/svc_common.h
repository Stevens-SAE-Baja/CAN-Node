/*
 * Helpers shared by the applications' UDP services (service.c in vehicle_ecu and base_station): a bounded JSON
 * output buffer, request parsing and the radio / link part of the `status` reply.
 */
#ifndef SVC_COMMON_H
#define SVC_COMMON_H

#include <stdint.h>

#define SVC_CMD_MAX   48U       /* longest request line, including the NUL */

struct svc_out {
    char    *buf;
    uint32_t size;
    uint32_t len;
    int      overflow;
};

/* Output buffer limited to min(size, ECU_APP_REPLY_MAX). */
void svc_out_init(struct svc_out *o, char *buf, uint32_t size);

/* Append printf-formatted text; sets overflow (and stops writing) when it does not fit. */
void svc_put(struct svc_out *o, const char *fmt, ...) __attribute__((format(printf, 2, 3)));

/* Final reply length: an overflowed reply is replaced by {"ok":0,"err":"overflow"}. */
uint32_t svc_finish(struct svc_out *o);

/* {"ok":0,"err":"<msg>"} */
void svc_reply_err(struct svc_out *o, const char *msg);

/* Milliseconds since boot. */
uint32_t svc_uptime_ms(void);

/* Trim whitespace and copy the request into cmd (non-printable bytes become '?'). Returns 0, or -1 if too long. */
int svc_get_cmd(const uint8_t *req, uint32_t len, char *cmd, uint32_t cmd_size);

int svc_streq(const char *a, const char *b);
int svc_starts_with(const char *s, const char *prefix);

/* Unsigned decimal (up to 6 digits) at *p after skipping spaces; returns 0 on success and advances *p. */
int svc_parse_uint(const char **p, uint32_t *v);

/* Radio / link members of the `status` object, without braces and without a trailing comma:
 *   "ok":1,"role","ip","uptime_ms","step","link_up","sta_state","rssi","bssid","ap_stas","chan","rc":[...],
 *   "bridge":{wlan_rx,wlan_tx,wlan_tx_ok,wlan_tx_fail,eth_rx,wlan_rx_bytes,wlan_tx_bytes},
 *   "heap_free","fatal"
 * The caller emits "{", this, then its own ",..." members and "}". */
void svc_put_radio_status(struct svc_out *o);

#endif /* SVC_COMMON_H */
