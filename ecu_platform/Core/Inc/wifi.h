/*
 * HaLow Wi-Fi application thread (MORSELIB radio stack): boots the MM6108 through morselib, scans once, then runs
 * as station (ECU_ROLE_STA, vehicle_ecu) or access point (ECU_ROLE_AP, base_station).
 *
 * Status over SWD: g_wifi_status (first word magic 0x3F1F0001). Log text: g_mm_log (mm_log.h).
 */
#ifndef WIFI_H
#define WIFI_H

#include <stdint.h>

#define WIFI_STATUS_MAGIC    0x3F1F0001UL
#define WIFI_MAX_SCAN        8U
#define WIFI_MAX_AP_STAS     8U

#define WIFI_ROLE_STA        0U
#define WIFI_ROLE_AP         1U

/* g_wifi_status.step: last milestone reached (on failure fail_step holds the step that failed). */
enum wifi_step {
    WIFI_STEP_NONE = 0,
    WIFI_STEP_START,
    WIFI_STEP_MMWLAN_INIT,
    WIFI_STEP_CHANNEL_LIST,
    WIFI_STEP_BOOT,
    WIFI_STEP_INFO,
    WIFI_STEP_SCAN,
    WIFI_STEP_ENABLE,       /* mmwlan_sta_enable / mmwlan_ap_enable returned */
    WIFI_STEP_RUNNING,
    WIFI_STEP_FAILED = 0xFF,
};

/* Station state, same values as enum mmwlan_sta_state: 0 disabled, 1 connecting, 2 connected. */
/* AP station state, same values as enum mmwlan_ap_sta_state: 0 unknown, 1 authenticated, 2 associated, 3 authorized. */

struct wifi_scan_entry {
    uint8_t  bssid[6];
    int16_t  rssi;
    uint8_t  ssid_len;
    uint8_t  op_bw_mhz;
    uint8_t  channel;           /* S1G operating channel number (0 if no S1G Operation IE) */
    uint8_t  op_class;
    uint8_t  primary_channel;
    uint8_t  pad;
    char     ssid[36];          /* NUL terminated, max 32 characters */
};

struct wifi_ap_sta {
    uint8_t  mac[6];
    uint16_t aid;
    uint8_t  state;             /* enum mmwlan_ap_sta_state */
    uint8_t  used;
    uint8_t  pad[2];
};

#define WIFI_MAX_RC          10U

struct wifi_rc_entry {
    uint8_t  bw_mhz;            /* 1, 2, 4 */
    uint8_t  mcs;
    uint8_t  sgi;
    uint8_t  pad;
    uint32_t sent;
    uint32_t ok;
};

struct wifi_status {
    uint32_t magic;             /* WIFI_STATUS_MAGIC */
    uint32_t role;              /* WIFI_ROLE_STA / WIFI_ROLE_AP */
    uint32_t step;              /* enum wifi_step */
    uint32_t fail_step;
    uint32_t heartbeat;         /* increments about once per second (every 4th 250 ms loop) while the wifi thread runs */
    uint32_t link_up;           /* 1: STA connected, or AP has >= 1 authorized station */
    uint32_t sdio_clk_hz;       /* configured SDIO run clock */
    uint32_t pad0;

    /* Last status code of each mmwlan call (enum mmwlan_status, -1 = not called yet). */
    int32_t  st_channel_list;
    int32_t  st_boot;
    int32_t  st_version;
    int32_t  st_bcf;
    int32_t  st_mac;
    int32_t  st_scan_request;
    int32_t  st_power_save;
    int32_t  st_enable;
    int32_t  scan_complete_state;   /* enum mmwlan_scan_state, -1 = scan did not complete */

    char     morselib_version[32];
    char     fw_version[32];
    uint32_t chip_id;
    char     chip_id_string[32];
    uint16_t bcf_major;
    uint8_t  bcf_minor;
    uint8_t  bcf_patch;
    char     bcf_board_desc[32];
    char     bcf_build_version[32];
    uint8_t  mac[6];
    uint8_t  pad1[2];

    uint32_t scan_total;        /* scan results received */
    uint32_t scan_stored;       /* valid entries in scan[] */
    struct wifi_scan_entry scan[WIFI_MAX_SCAN];

    /* AP role */
    uint8_t  ap_bssid[6];
    uint8_t  pad2[2];
    uint32_t ap_sta_authorized;
    uint32_t ap_sta_events;
    struct wifi_ap_sta ap_sta[WIFI_MAX_AP_STAS];

    /* STA role */
    uint32_t sta_state;
    int32_t  sta_rssi;          /* dBm, INT32_MIN if unknown */
    uint32_t sta_connects;
    uint32_t sta_disconnects;
    uint8_t  sta_bssid[6];
    uint8_t  pad3[2];

    /* mmosal heap (bytes) */
    uint32_t heap_size;
    uint32_t heap_in_use;
    uint32_t heap_free;
    uint32_t heap_min_free;
    uint32_t heap_alloc_count;
    uint32_t heap_fail_count;

    /* morselib fatal error handler and mmosal assert records */
    uint32_t fatal_count;
    uint32_t fatal_fileid;
    uint32_t fatal_line;
    uint32_t assert_count;
    uint32_t assert_pc;
    uint32_t assert_lr;
    uint32_t assert_fileid;
    uint32_t assert_line;
    const char *fail_file;      /* __FILE__ of a failure detected in wifi.c */
    uint32_t fail_line;

    /* ---- telemetry additions (appended at the end so earlier offsets are unchanged) ---- */

    /* Channel of the active VIF, snapshotted by the wifi thread while the link is up. */
    uint32_t chan_valid;
    uint32_t chan_op_class;
    uint32_t chan_s1g;
    uint32_t chan_pri_bw_mhz;
    uint32_t chan_pri_idx;

    /* Rate control statistics snapshot (cumulative), highest total_sent first, sent > 0 only. */
    uint32_t rc_count;
    struct wifi_rc_entry rc[WIFI_MAX_RC];
};

extern volatile struct wifi_status g_wifi_status;

enum wifi_led_state {
    WIFI_LED_NOT_LINKED = 0,
    WIFI_LED_LINKED,
    WIFI_LED_FATAL,
};

/* Create the wifi thread (call from tx_application_define). */
void wifi_create(void);

/* Link / failure state for the status LED. */
enum wifi_led_state wifi_led_state(void);

#endif /* WIFI_H */
