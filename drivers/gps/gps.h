/*
 * GPS driver: Adafruit Ultimate GPS (MTK3339 / PA1616) on the node UART (PIN_CS0 = TX, PIN_CS1 = RX), 9600 8N1.
 * Plain app code: it uses only node_api.h and runs in your app thread. List it in app.cmake: set(APP_DRIVERS gps).
 *
 *     void user_setup(void) { gps_begin(); }
 *     void user_loop(void)  { gps_poll(); struct gps_data g; if (gps_read(&g)) { ... } }
 *
 * gps_poll() reads the bytes that have arrived, assembles NMEA lines, checks the checksum and decodes RMC and GGA
 * (any talker) with integer code. 1.25 s after gps_begin() it sends PMTK314 (RMC + GGA only) and PMTK220 (1 Hz),
 * a few bytes per gps_poll() call; the configuration is sent again every 30 s while nothing valid arrives (the GPS may
 * power up after the MCU).
 * Call gps_poll() at least every 100 ms (the UART buffers 512 bytes, about 500 ms of NMEA at 9600 baud).
 */
#ifndef GPS_H
#define GPS_H

#include "node_api.h"

/* Statistics and the last fix, readable over SWD (uint32_t / int32_t). */
struct gps_status {
    uint32_t sentences_ok;      /* sentences with a good checksum */
    uint32_t checksum_bad;      /* missing or wrong checksum */
    uint32_t line_overflow;     /* line longer than the assembly buffer */
    uint32_t rmc_count;
    uint32_t gga_count;
    uint32_t config_sent;       /* times the PMTK configuration was sent */
    uint32_t last_rx_ms;        /* node_millis() of the last valid sentence */
    uint32_t last_fix_ms;       /* node_millis() of the last RMC with a valid fix */
    uint32_t have_fix_ever;     /* 1 once any RMC had a valid fix */
    uint32_t fix_valid;         /* RMC status 'A' -> 1, else 0 */
    uint32_t fix_quality;       /* GGA field 6 */
    uint32_t satellites;        /* GGA field 7 */
    uint32_t hdop_x100;
    uint32_t utc_hhmmss;        /* e.g. 134502 */
    uint32_t utc_ms;            /* fractional seconds in ms */
    uint32_t date_ddmmyy;       /* 0 = no date yet */
    int32_t  lat_e7;            /* degrees * 1e7, negative = south */
    int32_t  lon_e7;            /* degrees * 1e7, negative = west */
    int32_t  alt_cm;            /* GGA altitude above mean sea level */
    int32_t  speed_mmps;        /* RMC speed over ground */
    uint32_t course_x100;       /* degrees * 100 */
    uint32_t fix_updates;       /* RMC sentences with a valid fix applied */
};

extern struct gps_status g_gps;

/* Copy of the decoded fix in integer units. */
struct gps_fix_snapshot {
    uint32_t fix_valid;         /* RMC status 'A' -> 1 */
    uint32_t fix_quality;       /* GGA field 6 */
    uint32_t satellites;
    uint32_t hdop_x100;
    int32_t  lat_e7;
    int32_t  lon_e7;
    int32_t  alt_cm;
    int32_t  speed_mmps;
    uint32_t course_x100;
    uint32_t utc_hhmmss;
    uint32_t utc_ms;
    uint32_t date_ddmmyy;       /* 0 = no date yet */
    uint32_t fix_updates;
    uint32_t rmc_count;
    uint32_t last_fix_ms;       /* node_millis() of the last RMC with a valid fix (0 = never) */
    uint32_t have_fix_ever;     /* 1 once any RMC had a valid fix */
};

/* Friendly units. */
struct gps_data {
    double   lat_deg;           /* negative = south */
    double   lon_deg;           /* negative = west */
    float    altitude_m;        /* above mean sea level */
    float    speed_mps;         /* over ground */
    float    course_deg;        /* 0..360, true north */
    uint32_t satellites;
};

bool gps_begin(void);                                   /* opens the UART at 9600 baud; false: see the log */
void gps_poll(void);                                    /* call in every user_loop(); never waits more than about 4 ms */
void gps_get_snapshot(struct gps_fix_snapshot *s);
bool gps_read(struct gps_data *out);                    /* false = no fix in the last 3 s (out is not touched) */

#endif /* GPS_H */
