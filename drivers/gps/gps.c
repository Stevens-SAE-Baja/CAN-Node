/*
 * GPS receiver on the node UART (see gps.h). Plain app code: node_api.h and the standard library only.
 * 9600 8N1. Everything runs in the app thread inside gps_poll(), so nothing needs locking. The two PMTK configuration
 * messages are written a few bytes per gps_poll(), so no call waits more than about 4 ms.
 */
#include "gps.h"

#define GPS_BAUD                9600U
#define LINE_MAX_LEN            96U
#define MAX_FIELDS              24U
#define BOOT_DELAY_MS           1250U
#define SILENT_MS               5000U
#define CFG_RESEND_MS           30000U
#define READ_CHUNK              64U
#define CFG_BYTES_PER_POLL      4U          /* about 4 ms at 9600 baud */
#define CFG_BUF_LEN             96U

struct gps_status g_gps;

static bool begun;
static bool cfg_sent;                       /* the first configuration after the boot delay */
static uint32_t begin_ms;
static uint32_t last_cfg_ms;
static char line[LINE_MAX_LEN];
static uint32_t line_len;
static bool in_line;
static uint8_t cfg_buf[CFG_BUF_LEN];        /* the configuration sentences still to be written */
static uint32_t cfg_len;
static uint32_t cfg_pos;

bool gps_begin(void)
{
    if (!node_uart_begin(GPS_BAUD)) {
        return false;
    }
    begun = true;
    cfg_sent = false;
    cfg_len = cfg_pos = 0;
    begin_ms = node_millis();
    in_line = false;
    return true;
}

/* ---- configuration ---- */

/* Add "$<body>*XX\r\n" to the text that is waiting to be written. */
static void add_pmtk(const char *body)
{
    static const char hex[] = "0123456789ABCDEF";
    uint8_t cs = 0;

    cfg_buf[cfg_len++] = '$';
    while (*body != '\0' && cfg_len < CFG_BUF_LEN - 6U) {
        cs ^= (uint8_t)*body;
        cfg_buf[cfg_len++] = (uint8_t)*body++;
    }
    cfg_buf[cfg_len++] = '*';
    cfg_buf[cfg_len++] = (uint8_t)hex[cs >> 4];
    cfg_buf[cfg_len++] = (uint8_t)hex[cs & 0xFU];
    cfg_buf[cfg_len++] = '\r';
    cfg_buf[cfg_len++] = '\n';
}

static void send_config(void)
{
    cfg_len = 0;
    cfg_pos = 0;
    /* GLL 0, RMC 1, VTG 0, GGA 1, GSA 0, GSV 0, rest 0 */
    add_pmtk("PMTK314,0,1,0,1,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0");
    add_pmtk("PMTK220,1000");
    g_gps.config_sent++;
}

/* Write the next few bytes of the pending configuration. */
static void write_config(void)
{
    uint32_t n = cfg_len - cfg_pos;

    if (n > CFG_BYTES_PER_POLL) {
        n = CFG_BYTES_PER_POLL;
    }
    if (n != 0U) {
        (void)node_uart_write(&cfg_buf[cfg_pos], n);
        cfg_pos += n;
    }
}

/* ---- NMEA parsing (integer only) ---- */

/* "[-]ddd[.fff]" -> value * 10^scale_digits (extra fraction digits truncated). 0 on empty / invalid. */
static int parse_fixed(const char *s, uint32_t scale_digits, int32_t *out)
{
    int64_t v = 0;
    uint32_t frac = 0;
    int neg = 0, digits = 0;

    if (*s == '-') {
        neg = 1;
        s++;
    }
    while (*s >= '0' && *s <= '9') {
        v = v * 10 + (*s++ - '0');
        digits++;
        if (v > 0x7FFFFFFFLL) {
            return 0;
        }
    }
    if (*s == '.') {
        s++;
        while (*s >= '0' && *s <= '9') {
            if (frac < scale_digits) {
                v = v * 10 + (*s - '0');
                frac++;
            }
            s++;
            digits++;
        }
    }
    if (digits == 0 || *s != '\0') {
        return 0;
    }
    for (; frac < scale_digits; frac++) {
        v *= 10;
    }
    if (v > 0x7FFFFFFFLL) {
        return 0;
    }
    *out = neg ? -(int32_t)v : (int32_t)v;
    return 1;
}

/* "dddmm.mmmm" (deg_digits = 2 or 3) + hemisphere letter -> degrees * 1e7. 0 on empty / invalid. */
static int parse_coord(const char *s, uint32_t deg_digits, char hemi, int32_t *out)
{
    int64_t whole = 0, frac = 0, minutes_e7, deg, e7;
    uint32_t nint = 0, nfrac = 0;

    while (*s >= '0' && *s <= '9') {
        whole = whole * 10 + (*s++ - '0');
        nint++;
    }
    if (nint != deg_digits + 2U) {
        return 0;
    }
    if (*s == '.') {
        s++;
        while (*s >= '0' && *s <= '9') {
            if (nfrac < 7U) {                   /* 1e-7 minute resolution is far below GPS accuracy */
                frac = frac * 10 + (*s - '0');
                nfrac++;
            }
            s++;
        }
    }
    if (*s != '\0') {
        return 0;
    }
    for (; nfrac < 7U; nfrac++) {
        frac *= 10;
    }
    deg = whole / 100;
    minutes_e7 = (whole % 100) * 10000000LL + frac;
    if (minutes_e7 >= 600000000LL || deg > ((deg_digits == 2U) ? 90 : 180)) {
        return 0;
    }
    e7 = deg * 10000000LL + minutes_e7 / 60;
    if (hemi == 'S' || hemi == 'W') {
        e7 = -e7;
    } else if (hemi != 'N' && hemi != 'E') {
        return 0;
    }
    *out = (int32_t)e7;
    return 1;
}

static int hex_val(char c)
{
    if (c >= '0' && c <= '9') {
        return c - '0';
    }
    if (c >= 'A' && c <= 'F') {
        return c - 'A' + 10;
    }
    if (c >= 'a' && c <= 'f') {
        return c - 'a' + 10;
    }
    return -1;
}

static void handle_rmc(char *const *f, uint32_t nf, uint32_t now)
{
    int32_t t = 0, lat = 0, lon = 0, spd = 0, crs = 0, date = 0;
    int have_t, have_pos, have_spd, have_crs, have_date, active;

    if (nf < 10U) {
        return;
    }
    active = (f[2][0] == 'A');
    have_t = parse_fixed(f[1], 3, &t);
    have_pos = parse_coord(f[3], 2, f[4][0], &lat) && parse_coord(f[5], 3, f[6][0], &lon);
    have_spd = parse_fixed(f[7], 3, &spd);          /* knots * 1000 */
    have_crs = parse_fixed(f[8], 2, &crs);
    have_date = parse_fixed(f[9], 0, &date);

    g_gps.rmc_count++;
    g_gps.last_rx_ms = now;
    g_gps.fix_valid = active ? 1U : 0U;
    if (have_t) {
        g_gps.utc_hhmmss = (uint32_t)(t / 1000);
        g_gps.utc_ms = (uint32_t)(t % 1000);
    }
    if (have_date) {
        g_gps.date_ddmmyy = (uint32_t)date;
    }
    if (active) {
        if (have_pos) {
            g_gps.lat_e7 = lat;
            g_gps.lon_e7 = lon;
        }
        if (have_spd) {                             /* 1 knot = 514.444 mm/s */
            g_gps.speed_mmps = (int32_t)(((int64_t)spd * 514444LL) / 1000000LL);
        }
        if (have_crs) {
            g_gps.course_x100 = (uint32_t)crs;
        }
        g_gps.fix_updates++;
        g_gps.last_fix_ms = now;
        g_gps.have_fix_ever = 1U;
    }
}

void gps_get_snapshot(struct gps_fix_snapshot *s)
{
    s->fix_valid = g_gps.fix_valid;
    s->fix_quality = g_gps.fix_quality;
    s->satellites = g_gps.satellites;
    s->hdop_x100 = g_gps.hdop_x100;
    s->lat_e7 = g_gps.lat_e7;
    s->lon_e7 = g_gps.lon_e7;
    s->alt_cm = g_gps.alt_cm;
    s->speed_mmps = g_gps.speed_mmps;
    s->course_x100 = g_gps.course_x100;
    s->utc_hhmmss = g_gps.utc_hhmmss;
    s->utc_ms = g_gps.utc_ms;
    s->date_ddmmyy = g_gps.date_ddmmyy;
    s->fix_updates = g_gps.fix_updates;
    s->rmc_count = g_gps.rmc_count;
    s->last_fix_ms = g_gps.last_fix_ms;
    s->have_fix_ever = g_gps.have_fix_ever;
}

/* Degrees from 1e-7 degrees as a float, without double math: whole degrees and the fraction apart, so that only the
 * final rounding to a float (about 0.5 m) is lost. */
static float e7_to_deg(int32_t e7)
{
    return (float)(e7 / 10000000) + (float)(e7 % 10000000) / 1e7f;
}

bool gps_read(struct gps_data *out)
{
    struct gps_fix_snapshot s;

    gps_get_snapshot(&s);
    if (!s.fix_valid || !s.have_fix_ever || (uint32_t)(node_millis() - s.last_fix_ms) >= 3000U) {
        return false;
    }
    out->lat_deg = e7_to_deg(s.lat_e7);
    out->lon_deg = e7_to_deg(s.lon_e7);
    out->altitude_m = (float)s.alt_cm / 100.0f;
    out->speed_mps = (float)s.speed_mmps / 1000.0f;
    out->course_deg = (float)s.course_x100 / 100.0f;
    out->satellites = s.satellites;
    return true;
}

static void handle_gga(char *const *f, uint32_t nf, uint32_t now)
{
    int32_t t = 0, lat = 0, lon = 0, q = 0, sats = 0, hdop = 0, alt = 0;
    int have_t, have_pos, have_q, have_sats, have_hdop, have_alt;

    if (nf < 10U) {
        return;
    }
    have_t = parse_fixed(f[1], 3, &t);
    have_pos = parse_coord(f[2], 2, f[3][0], &lat) && parse_coord(f[4], 3, f[5][0], &lon);
    have_q = parse_fixed(f[6], 0, &q);
    have_sats = parse_fixed(f[7], 0, &sats);
    have_hdop = parse_fixed(f[8], 2, &hdop);
    have_alt = parse_fixed(f[9], 2, &alt);

    g_gps.gga_count++;
    g_gps.last_rx_ms = now;
    g_gps.fix_quality = have_q ? (uint32_t)q : 0U;
    g_gps.satellites = have_sats ? (uint32_t)sats : 0U;
    if (have_hdop) {
        g_gps.hdop_x100 = (uint32_t)hdop;
    }
    if (have_t) {
        g_gps.utc_hhmmss = (uint32_t)(t / 1000);
        g_gps.utc_ms = (uint32_t)(t % 1000);
    }
    if (have_q && q > 0) {
        if (have_pos) {
            g_gps.lat_e7 = lat;
            g_gps.lon_e7 = lon;
        }
        if (have_alt) {
            g_gps.alt_cm = alt;
        }
    }
}

/* line[0] = '$', NUL terminated, len = strlen. Validates the checksum and dispatches. */
static void process_line(char *line, uint32_t len)
{
    char *fields[MAX_FIELDS];
    uint32_t nf = 0, star = 0, i;
    uint8_t cs = 0;
    int h1, h2;
    uint32_t now = node_millis();

    for (i = 1; i < len && line[i] != '*'; i++) {
        cs ^= (uint8_t)line[i];
    }
    star = i;
    if (star + 3U != len || (h1 = hex_val(line[star + 1U])) < 0 || (h2 = hex_val(line[star + 2U])) < 0 ||
        cs != (uint8_t)((h1 << 4) | h2)) {
        g_gps.checksum_bad++;
        return;
    }
    line[star] = '\0';
    g_gps.sentences_ok++;

    /* split on ',' in place, keeping empty fields */
    fields[nf++] = &line[1];
    for (i = 1; i < star && nf < MAX_FIELDS; i++) {
        if (line[i] == ',') {
            line[i] = '\0';
            fields[nf++] = &line[i + 1U];
        }
    }

    /* fields[0] = talker (2 chars) + type (3 chars) */
    if (fields[0][0] == '\0' || fields[0][1] == '\0' || fields[0][2] == '\0' || fields[0][3] == '\0' ||
        fields[0][4] == '\0' || fields[0][5] != '\0') {
        g_gps.last_rx_ms = now;
        return;
    }
    if (fields[0][2] == 'R' && fields[0][3] == 'M' && fields[0][4] == 'C') {
        handle_rmc(fields, nf, now);
    } else if (fields[0][2] == 'G' && fields[0][3] == 'G' && fields[0][4] == 'A') {
        handle_gga(fields, nf, now);
    } else {
        g_gps.last_rx_ms = now;
    }
}

/* ---- polling ---- */

/* One received byte: assemble "$...\r\n" lines. */
static void feed(char c)
{
    if (c == '$') {
        line[0] = '$';
        line_len = 1;
        in_line = true;
    } else if (!in_line) {
        return;
    } else if (c == '\n' || c == '\r') {
        in_line = false;
        if (line_len > 1U) {
            line[line_len] = '\0';
            process_line(line, line_len);
        }
    } else if (line_len >= LINE_MAX_LEN - 1U) {
        g_gps.line_overflow++;
        in_line = false;
    } else {
        line[line_len++] = c;
    }
}

void gps_poll(void)
{
    uint8_t buf[READ_CHUNK];
    size_t n;
    uint32_t now;

    if (!begun) {
        return;
    }
    do {
        n = node_uart_read(buf, sizeof(buf));
        for (size_t i = 0; i < n; i++) {
            feed((char)buf[i]);
        }
    } while (n == sizeof(buf));

    now = node_millis();
    if (!cfg_sent) {
        if ((uint32_t)(now - begin_ms) >= BOOT_DELAY_MS) {      /* the module needs a moment after power-up */
            send_config();
            cfg_sent = true;
            last_cfg_ms = now;
        }
    } else if ((uint32_t)(now - g_gps.last_rx_ms) >= SILENT_MS && (uint32_t)(now - last_cfg_ms) >= CFG_RESEND_MS) {
        send_config();                          /* nothing valid for a while: the GPS may have started late */
        last_cfg_ms = now;
    }
    write_config();
}
