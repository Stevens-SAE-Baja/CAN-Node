/*
 * Simulator only: an MTK3339 GPS receiver on the UART (never built into the firmware).
 * It boots with a short banner and, like the real chip, sends its default sentences until it is configured (GGA
 * comes before RMC, as on the real chip). After PMTK314 it sends only the sentences that were asked for, after PMTK220
 * at that rate. No fix for the first 2 s, then
 * a slow circle (5 m/s, 100 m radius). The clock starts at 12:00:00 UTC on 1 Dec 2026.
 * SIM_GPS=absent: nobody is on the UART (the driver keeps sending its configuration).
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "sim.h"

#define OUT_SIZE        2048U
#define LINE_SIZE       128U
#define FIX_AFTER_MS    2000U
#define RADIUS_M        100.0
#define SPEED_MPS       5.0
#define LAT0_DEG        40.0
#define LON0_DEG        (-86.0)
#define ALT_M           180.0
#define SATELLITES      9
#define UTC_START_S     (12U * 3600U)
#define DATE_DDMMYY     "011226"
#define M_PER_DEG       111320.0
#define KNOTS_PER_MPS   1.943844
#define PERIOD_MIN_MS   100U
#define PERIOD_MAX_MS   10000U

static uint8_t out[OUT_SIZE];
static uint32_t out_head, out_tail;
static uint32_t now_ms;
static uint32_t period_ms = 1000U;
static uint32_t next_ms = 1000U;
static bool configured, want_rmc, want_gga;

static void put_line(const char *body)
{
    char line[LINE_SIZE];
    uint8_t sum = 0;

    for (const char *p = body; *p != '\0'; p++) {
        sum ^= (uint8_t)*p;
    }
    int n = snprintf(line, sizeof(line), "$%s*%02X\r\n", body, sum);

    for (int i = 0; i < n && out_head - out_tail < OUT_SIZE; i++) {
        out[out_head++ % OUT_SIZE] = (uint8_t)line[i];
    }
}

/* ddmm.mmmm (or dddmm.mmmm) from degrees, in integer arithmetic so it never prints 60.0000 minutes. */
static void format_angle(double deg, bool is_lat, char *dst, size_t size, char *hemisphere)
{
    double a = fabs(deg);
    long ten_thousandths = lround(a * 60.0 * 10000.0);
    long d = ten_thousandths / 600000L;
    long rest = ten_thousandths % 600000L;

    snprintf(dst, size, is_lat ? "%02ld%02ld.%04ld" : "%03ld%02ld.%04ld", d, rest / 10000L, rest % 10000L);
    *hemisphere = is_lat ? (deg < 0.0 ? 'S' : 'N') : (deg < 0.0 ? 'W' : 'E');
}

static void send_position(bool rmc)
{
    double theta = SPEED_MPS / RADIUS_M * (double)now_ms / 1000.0;      /* radians travelled */
    double east_m = RADIUS_M * sin(theta);
    double north_m = RADIUS_M * (1.0 - cos(theta));
    double lat = LAT0_DEG + north_m / M_PER_DEG;
    double lon = LON0_DEG + east_m / (M_PER_DEG * cos(LAT0_DEG * M_PI / 180.0));
    double course = fmod(90.0 - theta * 180.0 / M_PI + 3600.0 * 1000.0, 360.0);
    uint32_t t = (UTC_START_S + now_ms / 1000U) % 86400U;
    bool fix = now_ms >= FIX_AFTER_MS;
    char la[16], lo[16], ns, ew, body[LINE_SIZE];
    char hms[16];

    snprintf(hms, sizeof(hms), "%02u%02u%02u.%03u", (unsigned)(t / 3600U), (unsigned)(t / 60U % 60U),
             (unsigned)(t % 60U), (unsigned)(now_ms % 1000U));
    format_angle(lat, true, la, sizeof(la), &ns);
    format_angle(lon, false, lo, sizeof(lo), &ew);
    if (rmc && fix) {
        snprintf(body, sizeof(body), "GPRMC,%s,A,%s,%c,%s,%c,%.2f,%.2f,%s,,,A", hms, la, ns, lo, ew,
                 SPEED_MPS * KNOTS_PER_MPS, course, DATE_DDMMYY);
    } else if (rmc) {
        snprintf(body, sizeof(body), "GPRMC,%s,V,,,,,,,%s,,,N", hms, DATE_DDMMYY);
    } else if (fix) {
        snprintf(body, sizeof(body), "GPGGA,%s,%s,%c,%s,%c,1,%02d,0.90,%.1f,M,-34.0,M,,", hms, la, ns, lo, ew,
                 SATELLITES, ALT_M);
    } else {
        snprintf(body, sizeof(body), "GPGGA,%s,,,,,0,00,99.99,,,,,,", hms);
    }
    put_line(body);
}

static void on_tick(uint32_t ms)
{
    now_ms = ms;
    if (ms < next_ms) {
        return;
    }
    next_ms += period_ms;
    if (!configured) {                  /* factory defaults: more sentences than the driver wants */
        send_position(false);
        put_line("GPGSA,A,1,,,,,,,,,,,,,99.99,99.99,99.99");
        send_position(true);
        put_line("GPVTG,,T,,M,0.00,N,0.00,K,N");
    } else {
        if (want_gga) {                 /* the real chip sends GGA before RMC */
            send_position(false);
        }
        if (want_rmc) {
            send_position(true);
        }
    }
}

/* One command from the app: "PMTK314,<GLL>,<RMC>,<VTG>,<GGA>,..." or "PMTK220,<period ms>"; answered with PMTK001. */
static void on_command(const char *body)
{
    unsigned type = 0;
    char ack[32];

    if (sscanf(body, "PMTK%u", &type) != 1) {
        return;
    }
    if (type == 314U) {
        int f[19] = {0};

        sscanf(body, "PMTK314,%d,%d,%d,%d", &f[0], &f[1], &f[2], &f[3]);
        want_rmc = f[1] != 0;
        want_gga = f[3] != 0;
        configured = true;
    } else if (type == 220U) {
        unsigned p = 0;

        if (sscanf(body, "PMTK220,%u", &p) == 1 && p >= PERIOD_MIN_MS && p <= PERIOD_MAX_MS) {
            period_ms = p;
            next_ms = (now_ms / p + 1U) * p;    /* the real chip sends on the UTC second */
        }
    }
    snprintf(ack, sizeof(ack), "PMTK001,%u,3", type);
    put_line(ack);
}

static void on_uart_tx(const uint8_t *data, size_t len)
{
    static char line[LINE_SIZE];
    static size_t n;

    for (size_t i = 0; i < len; i++) {
        if (data[i] == '$') {
            n = 0;
        } else if (data[i] == '*' || data[i] == '\r' || data[i] == '\n') {
            if (n > 0U) {
                line[n] = '\0';
                on_command(line);
                n = 0;
            }
        } else if (n + 1U < sizeof(line)) {
            line[n++] = (char)data[i];
        }
    }
}

static size_t on_uart(uint8_t *dst, size_t max)
{
    size_t n = 0;

    while (n < max && out_tail != out_head) {
        dst[n++] = out[out_tail++ % OUT_SIZE];
    }
    return n;
}

static const struct sim_device mtk3339 = {
    .name = "gps",
    .tick = on_tick,
    .uart = on_uart,
    .uart_tx = on_uart_tx,
};

static void __attribute__((constructor)) register_device(void)
{
    const char *mode = getenv("SIM_GPS");

    if (mode != NULL && strcmp(mode, "absent") == 0) {      /* nobody on the UART */
        return;
    }
    sim_device_add(&mtk3339);
    put_line("PMTK011,MTKGPS");         /* the banner a real module prints at power-up */
    put_line("PMTK010,001");
}
