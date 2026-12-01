/*
 * HaLow Wi-Fi application thread: morselib bring-up, one scan, then STA or AP (see wifi.h).
 *
 * The AP channel defaults (op class 71, S1G channel 44, auto primary bandwidth, primary 1 MHz index 3, MMWLAN default
 * max stations) and the US regulatory domain come from MM-IoT-SDK examples/ap_mode and mm_app_loadconfig.c.
 */
#include "wifi.h"
#include "bridge.h"
#include "main.h"
#include "mm_log.h"
#include "mmhal_core.h"
#include "mmosal.h"
#include "mmosal_threadx.h"
#include "mmregdb.h"
#include "mmutils.h"
#include "mmwlan.h"
#include "tx_api.h"
#include <limits.h>
#include <string.h>

#ifndef MM_SDIO_CLK_HZ
#define MM_SDIO_CLK_HZ 25000000U
#endif
#ifndef ECU_WIFI_ROLE_AP
#define ECU_WIFI_ROLE_AP 0
#endif
#ifndef ECU_WIFI_SECURITY_SAE
#define ECU_WIFI_SECURITY_SAE 1
#endif
#ifndef ECU_WIFI_STA_POWER_SAVE
#define ECU_WIFI_STA_POWER_SAVE 0
#endif
#ifndef ECU_WIFI_SSID
#define ECU_WIFI_SSID "ecu-halow"
#endif
#ifndef ECU_WIFI_PASSPHRASE
#define ECU_WIFI_PASSPHRASE "ecu-halow-pass"
#endif

#define WIFI_COUNTRY            "US"
#define WIFI_THREAD_STACK_BYTES 6144U
#define WIFI_THREAD_PRIORITY    9U
#define SCAN_TIMEOUT_MS         20000U
#define LOOP_PERIOD_MS          250U
#define SLOW_LOOP_DIV           4U      /* heartbeat / channel / rate stats every 4th loop (about 1 s) */

/* AP channel (US 8 MHz channel 44, 924 MHz): must be a channel of the regulatory domain. */
#define AP_OP_CLASS             71U
#define AP_S1G_CHANNEL          44U
#define AP_PRIMARY_BW_MHZ       0U      /* auto */
#define AP_PRIMARY_1MHZ_INDEX   3U
#define AP_MAX_STAS             MMWLAN_DEFAULT_AP_MAX_STAS

/* mmhal_h5.c */
void mmhal_random_init(void);

#define S g_wifi_status

volatile struct wifi_status g_wifi_status = {
    .magic = WIFI_STATUS_MAGIC,
    .role = ECU_WIFI_ROLE_AP ? WIFI_ROLE_AP : WIFI_ROLE_STA,
    .sdio_clk_hz = MM_SDIO_CLK_HZ,
    .st_channel_list = -1, .st_boot = -1, .st_version = -1, .st_bcf = -1, .st_mac = -1,
    .st_scan_request = -1, .st_power_save = -1, .st_enable = -1,
    .scan_complete_state = -1,
    .sta_rssi = INT32_MIN,
};

static TX_THREAD wifi_thread;
static ULONG wifi_thread_stack[WIFI_THREAD_STACK_BYTES / sizeof(ULONG)];
static struct mmosal_semb *scan_done;
static volatile int fatal_seen;

static void set_step(enum wifi_step step)
{
    S.step = (uint32_t)step;
    mm_log_printf("wifi: step %u\n", (unsigned)step);
}

/* Record a failure of `step` detected in this file, then stop the thread's progress (LED goes to fast blink). */
#define WIFI_FAIL(failed_step)                      \
    do {                                            \
        S.fail_file = __FILE__;                     \
        S.fail_line = __LINE__;                     \
        S.fail_step = (uint32_t)(failed_step);      \
        S.step = WIFI_STEP_FAILED;                  \
        mm_log_printf("wifi: FAILED at step %u (%s:%d)\n", (unsigned)(failed_step), __FILE__, __LINE__); \
    } while (0)

static void copy_str(volatile char *dst, size_t size, const char *src)
{
    size_t i;

    for (i = 0; i + 1U < size && src[i] != '\0'; i++) {
        dst[i] = src[i];
    }
    for (; i < size; i++) {
        dst[i] = '\0';
    }
}

static void copy_mac(volatile uint8_t *dst, const uint8_t *src)
{
    for (uint32_t i = 0; i < MMWLAN_MAC_ADDR_LEN; i++) {
        dst[i] = src[i];
    }
}

static int mac_equal(const volatile uint8_t *a, const uint8_t *b)
{
    for (uint32_t i = 0; i < MMWLAN_MAC_ADDR_LEN; i++) {
        if (a[i] != b[i]) {
            return 0;
        }
    }
    return 1;
}

static void update_link(void)
{
    uint32_t up;

    if (S.role == WIFI_ROLE_AP) {
        up = (S.ap_sta_authorized > 0U) ? 1U : 0U;
    } else {
        up = (S.sta_state == (uint32_t)MMWLAN_STA_CONNECTED) ? 1U : 0U;
    }
    if (up != S.link_up) {
        S.link_up = up;
        bridge_wlan_link_changed((int)up);
        return;
    }
    S.link_up = up;
}

/* ---- morselib callbacks (run in morselib threads) ---- */

static void fatal_error_cb(struct mmwlan_fatal_error_args *args)
{
    S.fatal_count++;
    S.fatal_fileid = args->fileid;
    S.fatal_line = args->line;
    fatal_seen = 1;
    mm_log_printf("wifi: morselib fatal error, file %lu line %lu\n", (unsigned long)args->fileid,
                  (unsigned long)args->line);
}

static void scan_rx_cb(const struct mmwlan_scan_result *r, void *arg)
{
    struct mm_s1g_operation op;
    uint32_t idx = WIFI_MAX_SCAN;
    uint32_t weakest = 0;
    uint32_t n;

    (void)arg;
    S.scan_total++;

    /* Same BSSID again: update that entry; otherwise take a free slot, else replace the weakest entry if stronger. */
    for (uint32_t i = 0; i < S.scan_stored; i++) {
        if (mac_equal(S.scan[i].bssid, r->bssid)) {
            idx = i;
            break;
        }
        if (S.scan[i].rssi < S.scan[weakest].rssi) {
            weakest = i;
        }
    }
    if (idx == WIFI_MAX_SCAN) {
        if (S.scan_stored < WIFI_MAX_SCAN) {
            idx = S.scan_stored++;
        } else if (r->rssi > S.scan[weakest].rssi) {
            idx = weakest;
        } else {
            return;
        }
    }
    copy_mac(S.scan[idx].bssid, r->bssid);
    S.scan[idx].rssi = r->rssi;
    n = (r->ssid_len < 32U) ? r->ssid_len : 32U;
    for (uint32_t i = 0; i < 36U; i++) {
        S.scan[idx].ssid[i] = (i < n) ? (char)r->ssid[i] : '\0';
    }
    S.scan[idx].ssid_len = (uint8_t)n;
    S.scan[idx].op_bw_mhz = r->op_bw_mhz;
    if (mm_parse_s1g_operation(r->ies, r->ies_len, &op) == 0) {
        S.scan[idx].channel = op.operating_channel_number;
        S.scan[idx].op_class = op.operating_class;
        S.scan[idx].primary_channel = op.primary_channel_number;
    } else {
        S.scan[idx].channel = 0;
        S.scan[idx].op_class = 0;
        S.scan[idx].primary_channel = 0;
    }
}

static void scan_complete_cb(enum mmwlan_scan_state state, void *arg)
{
    (void)arg;
    S.scan_complete_state = (int32_t)state;
    if (scan_done != NULL) {
        (void)mmosal_semb_give(scan_done);
    }
}

static void sta_status_cb(enum mmwlan_sta_state state)
{
    uint32_t prev = S.sta_state;

    S.sta_state = (uint32_t)state;
    if (state == MMWLAN_STA_CONNECTED && prev != (uint32_t)MMWLAN_STA_CONNECTED) {
        S.sta_connects++;
    } else if (state != MMWLAN_STA_CONNECTED && prev == (uint32_t)MMWLAN_STA_CONNECTED) {
        S.sta_disconnects++;
    }
    update_link();
    mm_log_printf("wifi: sta state %u\n", (unsigned)state);
}

static void ap_sta_status_cb(const struct mmwlan_ap_sta_status *st, void *arg)
{
    uint32_t slot = WIFI_MAX_AP_STAS;
    uint32_t free_slot = WIFI_MAX_AP_STAS;
    uint32_t authorized = 0;

    (void)arg;
    S.ap_sta_events++;
    for (uint32_t i = 0; i < WIFI_MAX_AP_STAS; i++) {
        if (S.ap_sta[i].used) {
            if (mac_equal(S.ap_sta[i].mac, st->mac_addr)) {
                slot = i;
            }
        } else if (free_slot == WIFI_MAX_AP_STAS) {
            free_slot = i;
        }
    }
    if (st->state == MMWLAN_AP_STA_UNKNOWN) {
        if (slot != WIFI_MAX_AP_STAS) {
            S.ap_sta[slot].used = 0;
            S.ap_sta[slot].state = 0;
            S.ap_sta[slot].aid = 0;
        }
    } else {
        if (slot == WIFI_MAX_AP_STAS) {
            slot = free_slot;
        }
        if (slot != WIFI_MAX_AP_STAS) {
            copy_mac(S.ap_sta[slot].mac, st->mac_addr);
            S.ap_sta[slot].aid = st->aid;
            S.ap_sta[slot].state = (uint8_t)st->state;
            S.ap_sta[slot].used = 1;
        }
    }
    for (uint32_t i = 0; i < WIFI_MAX_AP_STAS; i++) {
        if (S.ap_sta[i].used && S.ap_sta[i].state == (uint8_t)MMWLAN_AP_STA_AUTHORIZED) {
            authorized++;
        }
    }
    S.ap_sta_authorized = authorized;
    update_link();
    mm_log_printf("wifi: ap sta " MM_MAC_ADDR_FMT " state %u aid %u\n", MM_MAC_ADDR_VAL(st->mac_addr),
                  (unsigned)st->state, (unsigned)st->aid);
}

/* ---- thread ---- */

static void refresh_system_info(void)
{
    struct mmosal_heap_stats h;

    mmosal_heap_get_stats(&h);
    S.heap_size = h.size;
    S.heap_in_use = h.in_use;
    S.heap_free = h.free_now;
    S.heap_min_free = h.min_free;
    S.heap_alloc_count = h.alloc_count;
    S.heap_fail_count = h.fail_count;

    S.assert_count = g_mmosal_fail.count;
    S.assert_pc = g_mmosal_fail.pc;
    S.assert_lr = g_mmosal_fail.lr;
    S.assert_fileid = g_mmosal_fail.fileid;
    S.assert_line = g_mmosal_fail.line;
    S.heartbeat++;
}

/* ---- snapshots for the status service (wifi thread only calls mmwlan) ---- */

static void snapshot_channel_and_rc(void)
{
    struct mmwlan_vif_channel_info ci;
    struct mmwlan_rc_stats *rc;
    struct wifi_rc_entry top[WIFI_MAX_RC];
    uint32_t n = 0;

    if (!S.link_up) {
        S.chan_valid = 0;
        return;
    }
    memset(&ci, 0, sizeof(ci));
    if (mmwlan_get_vif_channel_info((S.role == WIFI_ROLE_AP) ? MMWLAN_VIF_AP : MMWLAN_VIF_STA, &ci) ==
        MMWLAN_SUCCESS) {
        S.chan_op_class = ci.op_class;
        S.chan_s1g = ci.s1g_chan_num;
        S.chan_pri_bw_mhz = ci.pri_bw_mhz;
        S.chan_pri_idx = ci.pri_1mhz_chan_idx;
        S.chan_valid = 1;
    } else {
        S.chan_valid = 0;
    }

    rc = mmwlan_get_rc_stats();
    if (rc == NULL) {
        return;
    }
    for (uint32_t i = 0; i < rc->n_entries; i++) {
        uint32_t sent = rc->total_sent[i];
        uint32_t info = rc->rate_info[i];
        uint32_t pos;

        if (sent == 0U) {
            continue;
        }
        /* Insertion into the descending top-N list. */
        for (pos = n; pos > 0U && top[pos - 1U].sent < sent; pos--) {
        }
        if (pos >= WIFI_MAX_RC) {
            continue;
        }
        for (uint32_t j = (n < WIFI_MAX_RC ? n : WIFI_MAX_RC - 1U); j > pos; j--) {
            top[j] = top[j - 1U];
        }
        top[pos].bw_mhz = (uint8_t)(1U << ((info >> MMWLAN_RC_STATS_RATE_INFO_BW_OFFSET) & 0xFU));
        top[pos].mcs = (uint8_t)((info >> MMWLAN_RC_STATS_RATE_INFO_RATE_OFFSET) & 0xFU);
        top[pos].sgi = (uint8_t)((info >> MMWLAN_RC_STATS_RATE_INFO_GUARD_OFFSET) & 1U);
        top[pos].pad = 0;
        top[pos].sent = sent;
        top[pos].ok = rc->total_success[i];
        if (n < WIFI_MAX_RC) {
            n++;
        }
    }
    mmwlan_free_rc_stats(rc);
    for (uint32_t i = 0; i < n; i++) {
        S.rc[i].bw_mhz = top[i].bw_mhz;
        S.rc[i].mcs = top[i].mcs;
        S.rc[i].sgi = top[i].sgi;
        S.rc[i].sent = top[i].sent;
        S.rc[i].ok = top[i].ok;
    }
    S.rc_count = n;
}

static int read_info(void)
{
    struct mmwlan_version ver;
    struct mmwlan_bcf_metadata bcf;
    uint8_t mac[MMWLAN_MAC_ADDR_LEN] = { 0 };

    memset(&ver, 0, sizeof(ver));
    memset(&bcf, 0, sizeof(bcf));
    S.st_version = (int32_t)mmwlan_get_version(&ver);
    if (S.st_version == (int32_t)MMWLAN_SUCCESS) {
        copy_str(S.morselib_version, sizeof(S.morselib_version), ver.morselib_version);
        copy_str(S.fw_version, sizeof(S.fw_version), ver.morse_fw_version);
        copy_str(S.chip_id_string, sizeof(S.chip_id_string), ver.morse_chip_id_string);
        S.chip_id = ver.morse_chip_id;
        mm_log_printf("morselib %s, firmware %s, chip %s (0x%lx)\n", ver.morselib_version, ver.morse_fw_version,
                      ver.morse_chip_id_string, (unsigned long)ver.morse_chip_id);
    }
    S.st_bcf = (int32_t)mmwlan_get_bcf_metadata(&bcf);
    if (S.st_bcf == (int32_t)MMWLAN_SUCCESS) {
        S.bcf_major = bcf.version.major;
        S.bcf_minor = bcf.version.minor;
        S.bcf_patch = bcf.version.patch;
        copy_str(S.bcf_board_desc, sizeof(S.bcf_board_desc), bcf.board_desc);
        copy_str(S.bcf_build_version, sizeof(S.bcf_build_version), bcf.build_version);
        mm_log_printf("BCF %u.%u.%u board %s build %s\n", (unsigned)bcf.version.major, (unsigned)bcf.version.minor,
                      (unsigned)bcf.version.patch, bcf.board_desc, bcf.build_version);
    }
    S.st_mac = (int32_t)mmwlan_get_mac_addr(mac);
    if (S.st_mac == (int32_t)MMWLAN_SUCCESS) {
        copy_mac(S.mac, mac);
        mm_log_printf("MAC " MM_MAC_ADDR_FMT "\n", MM_MAC_ADDR_VAL(mac));
    }
    return 0;
}

static void run_scan(void)
{
    struct mmwlan_scan_req req = MMWLAN_SCAN_REQ_INIT;

    scan_done = mmosal_semb_create("scan");
    if (scan_done == NULL) {
        WIFI_FAIL(WIFI_STEP_SCAN);
        return;
    }
    req.scan_rx_cb = scan_rx_cb;
    req.scan_complete_cb = scan_complete_cb;
    S.st_scan_request = (int32_t)mmwlan_scan_request(&req);
    if (S.st_scan_request != (int32_t)MMWLAN_SUCCESS) {
        mm_log_printf("wifi: scan request failed (%ld)\n", (long)S.st_scan_request);
        return;     /* not fatal: continue to enable the role */
    }
    if (!mmosal_semb_wait(scan_done, SCAN_TIMEOUT_MS)) {
        mm_log_printf("wifi: scan timed out\n");
    }
    mm_log_printf("wifi: scan done, %lu results, %lu kept\n", (unsigned long)S.scan_total,
                  (unsigned long)S.scan_stored);
}

static void start_ap(void)
{
    struct mmwlan_ap_args ap = MMWLAN_AP_ARGS_INIT;
    uint8_t bssid[MMWLAN_MAC_ADDR_LEN] = { 0 };

    S.st_power_save = (int32_t)mmwlan_set_power_save_mode(MMWLAN_PS_DISABLED);

    memcpy(ap.ssid, ECU_WIFI_SSID, sizeof(ECU_WIFI_SSID) - 1U);
    ap.ssid_len = (uint16_t)(sizeof(ECU_WIFI_SSID) - 1U);
#if ECU_WIFI_SECURITY_SAE
    ap.security_type = MMWLAN_SAE;
    ap.pmf_mode = MMWLAN_PMF_REQUIRED;
    memcpy(ap.passphrase, ECU_WIFI_PASSPHRASE, sizeof(ECU_WIFI_PASSPHRASE) - 1U);
    ap.passphrase_len = (uint16_t)(sizeof(ECU_WIFI_PASSPHRASE) - 1U);
#else
    ap.security_type = MMWLAN_OPEN;
    ap.pmf_mode = MMWLAN_PMF_DISABLED;
#endif
    ap.op_class = AP_OP_CLASS;
    ap.s1g_chan_num = AP_S1G_CHANNEL;
    ap.pri_bw_mhz = AP_PRIMARY_BW_MHZ;
    ap.pri_1mhz_chan_idx = AP_PRIMARY_1MHZ_INDEX;
    ap.max_stas = AP_MAX_STAS;
    ap.sta_status_cb = ap_sta_status_cb;
    ap.sta_status_cb_arg = NULL;

    mm_log_printf("wifi: starting AP \"%s\"\n", ECU_WIFI_SSID);
    S.st_enable = (int32_t)mmwlan_ap_enable(&ap);
    if (S.st_enable != (int32_t)MMWLAN_SUCCESS) {
        WIFI_FAIL(WIFI_STEP_ENABLE);
        return;
    }
    if (mmwlan_ap_get_bssid(bssid) == MMWLAN_SUCCESS) {
        copy_mac(S.ap_bssid, bssid);
    }
    set_step(WIFI_STEP_ENABLE);
}

static void start_sta(void)
{
    struct mmwlan_sta_args sta = MMWLAN_STA_ARGS_INIT;

    memcpy(sta.ssid, ECU_WIFI_SSID, sizeof(ECU_WIFI_SSID) - 1U);
    sta.ssid_len = (uint16_t)(sizeof(ECU_WIFI_SSID) - 1U);
#if ECU_WIFI_SECURITY_SAE
    sta.security_type = MMWLAN_SAE;
    sta.pmf_mode = MMWLAN_PMF_REQUIRED;
    memcpy(sta.passphrase, ECU_WIFI_PASSPHRASE, sizeof(ECU_WIFI_PASSPHRASE) - 1U);
    sta.passphrase_len = (uint16_t)(sizeof(ECU_WIFI_PASSPHRASE) - 1U);
#else
    sta.security_type = MMWLAN_OPEN;
    sta.pmf_mode = MMWLAN_PMF_DISABLED;
#endif
    sta.use_4addr = MMWLAN_4ADDR_MODE_ENABLED;      /* bridge: frames from hosts behind us carry their own SA */
#if !ECU_WIFI_STA_POWER_SAVE
    /* Bridging needs low latency: no dozing between beacons. Set before sta_enable, as the SDK examples do. */
    S.st_power_save = (int32_t)mmwlan_set_power_save_mode(MMWLAN_PS_DISABLED);
#endif
    mm_log_printf("wifi: joining \"%s\"\n", ECU_WIFI_SSID);
    S.st_enable = (int32_t)mmwlan_sta_enable(&sta, sta_status_cb);
    if (S.st_enable != (int32_t)MMWLAN_SUCCESS) {
        WIFI_FAIL(WIFI_STEP_ENABLE);
        return;
    }
    set_step(WIFI_STEP_ENABLE);
}

static void wifi_thread_entry(ULONG arg)
{
    const struct mmwlan_s1g_channel_list *channel_list;
    struct mmwlan_boot_args boot_args = MMWLAN_BOOT_ARGS_INIT;

    (void)arg;
    set_step(WIFI_STEP_START);
    S.fail_step = 0;
    mmhal_random_init();                    /* RNG (HSI48 + TRNG) up before the first SAE use */

    mmwlan_init();
    mmwlan_register_fatal_error_handler(fatal_error_cb, NULL);
    set_step(WIFI_STEP_MMWLAN_INIT);

    channel_list = mmwlan_lookup_regulatory_domain(get_regulatory_db(), WIFI_COUNTRY);
    if (channel_list == NULL) {
        WIFI_FAIL(WIFI_STEP_CHANNEL_LIST);
        goto idle;
    }
    S.st_channel_list = (int32_t)mmwlan_set_channel_list(channel_list);
    if (S.st_channel_list != (int32_t)MMWLAN_SUCCESS) {
        WIFI_FAIL(WIFI_STEP_CHANNEL_LIST);
        goto idle;
    }
    set_step(WIFI_STEP_CHANNEL_LIST);

    S.st_boot = (int32_t)mmwlan_boot(&boot_args);
    if (S.st_boot != (int32_t)MMWLAN_SUCCESS) {
        WIFI_FAIL(WIFI_STEP_BOOT);
        goto idle;
    }
    set_step(WIFI_STEP_BOOT);
    bridge_wlan_attach();

    (void)read_info();
    set_step(WIFI_STEP_INFO);

    run_scan();
    if (S.step == WIFI_STEP_FAILED) {
        goto idle;
    }
    set_step(WIFI_STEP_SCAN);

    if (S.role == WIFI_ROLE_AP) {
        start_ap();
    } else {
        start_sta();
    }
    if (S.step == WIFI_STEP_FAILED) {
        goto idle;
    }
    set_step(WIFI_STEP_RUNNING);

idle:
    for (uint32_t loop = 0;; loop++) {
        if (S.role == WIFI_ROLE_STA && S.step == WIFI_STEP_RUNNING) {
            S.sta_state = (uint32_t)mmwlan_get_sta_state();
            if (S.sta_state == (uint32_t)MMWLAN_STA_CONNECTED) {
                uint8_t bssid[MMWLAN_MAC_ADDR_LEN];

                S.sta_rssi = mmwlan_get_rssi();
                if (mmwlan_get_bssid(bssid) == MMWLAN_SUCCESS) {
                    copy_mac(S.sta_bssid, bssid);
                }
            } else {
                S.sta_rssi = INT32_MIN;
            }
            update_link();
        }
        if ((loop % SLOW_LOOP_DIV) == 0U) {
            if (S.step == WIFI_STEP_RUNNING) {
                snapshot_channel_and_rc();
            }
            refresh_system_info();
        }
        mmosal_task_sleep(LOOP_PERIOD_MS);
    }
}

void wifi_create(void)
{
    mmosal_threadx_init();
    if (tx_thread_create(&wifi_thread, "wifi", wifi_thread_entry, 0, wifi_thread_stack, sizeof(wifi_thread_stack),
                         WIFI_THREAD_PRIORITY, WIFI_THREAD_PRIORITY, TX_NO_TIME_SLICE, TX_AUTO_START) != TX_SUCCESS) {
        Error_Handler();
    }
}

enum wifi_led_state wifi_led_state(void)
{
    if (S.step == WIFI_STEP_FAILED || fatal_seen) {
        return WIFI_LED_FATAL;
    }
    return S.link_up ? WIFI_LED_LINKED : WIFI_LED_NOT_LINKED;
}
