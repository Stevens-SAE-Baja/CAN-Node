/*
 * Base station UDP service on port 4210 (ecu_app_service). One ASCII JSON object per request. Commands:
 *   status    platform radio / link status + "poll":{polls,replies,lost,rtt_last,age_ms} of the vehicle poller
 *   vehicle   the poller's cached `telem` reply of the vehicle ECU, with the poller statistics
 * Runs under the bridge's local mutex (which also serialises the poller's cache); it never calls mmwlan.
 */
#include "ecu_app.h"
#include "base_poll.h"
#include "svc_common.h"
#include <stddef.h>

static void reply_status(struct svc_out *o)
{
    svc_put(o, "{");
    svc_put_radio_status(o);
    svc_put(o, ",\"poll\":{\"polls\":%lu,\"replies\":%lu,\"lost\":%lu,\"rtt_last\":%lu,\"age_ms\":",
            (unsigned long)g_base_poll.polls, (unsigned long)g_base_poll.replies, (unsigned long)g_base_poll.lost,
            (unsigned long)g_base_poll.rtt_last_ms);
    if (g_base_poll.last_reply_ms != 0U) {
        svc_put(o, "%lu}}", (unsigned long)(svc_uptime_ms() - g_base_poll.last_reply_ms));
    } else {
        svc_put(o, "null}}");
    }
}

/* vehicle: the base station poller's cached `telem` reply of the vehicle ECU. */
static void cmd_vehicle(struct svc_out *o)
{
    uint32_t len, age, rtt;
    const char *c = base_poll_cache_get(&len, &age, &rtt);

    svc_put(o, "{\"ok\":1,\"have\":%d,\"age_ms\":%lu,\"rtt_ms\":%lu,\"polls\":%lu,\"replies\":%lu,\"lost\":%lu,"
               "\"consec_lost\":%lu,\"vehicle\":",
            c != NULL, (unsigned long)age, (unsigned long)rtt, (unsigned long)g_base_poll.polls,
            (unsigned long)g_base_poll.replies, (unsigned long)g_base_poll.lost,
            (unsigned long)g_base_poll.consec_lost);
    if (c != NULL) {
        svc_put(o, "%.*s", (int)len, c);
    } else {
        svc_put(o, "null");
    }
    svc_put(o, "}");
}

uint32_t ecu_app_service(const uint8_t *req, uint32_t len, char *out, uint32_t size)
{
    char cmd[SVC_CMD_MAX];
    struct svc_out o;

    svc_out_init(&o, out, size);
    if (svc_get_cmd(req, len, cmd, sizeof(cmd)) != 0) {
        svc_reply_err(&o, "bad command");
    } else if (svc_streq(cmd, "status")) {
        reply_status(&o);
    } else if (svc_streq(cmd, "vehicle")) {
        cmd_vehicle(&o);
    } else {
        svc_reply_err(&o, "bad command");
    }
    return svc_finish(&o);
}
