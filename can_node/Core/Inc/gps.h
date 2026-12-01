/*
 * GPS receiver driver: Adafruit Ultimate GPS (MTK3339 / PA1616) on USART1 (PB6 TX, PB7 RX, see board.h), 9600 8N1.
 * RX is interrupt driven (USART1_IRQn, no HAL receive API): bytes go through a ring to the "gps" ThreadX thread,
 * which assembles NMEA lines, checks the checksum and decodes RMC and GGA (talker agnostic) with integer-only
 * code into g_gps. After a 1 s module boot delay the thread sends PMTK314 (RMC + GGA only) and PMTK220 (1 Hz);
 * the config is resent every 30 s while no valid sentence arrived for 5 s (GPS powered up after the MCU).
 * gps_get_snapshot() gives other threads (the CAN thread) a consistent copy of the fix.
 */
#ifndef GPS_H
#define GPS_H

#include "main.h"

#define GPS_STATUS_MAGIC       0x6705A001UL

/* init_result values */
#define GPS_INIT_OK            0U
#define GPS_INIT_ERR_CLOCK     1U   /* USART1 kernel clock selection failed */
#define GPS_INIT_ERR_HAL       2U   /* HAL_UART_Init / FIFO mode setup failed */

/* Diagnostics and last fix, readable over SWD (all fields uint32_t / int32_t). */
struct gps_status {
    uint32_t magic;
    uint32_t init_result;
    uint32_t rx_bytes;          /* bytes received (ISR) */
    uint32_t ring_drops;        /* ISR -> thread ring full */
    uint32_t ore_errors;        /* UART overrun */
    uint32_t fe_errors;         /* UART framing error */
    uint32_t ne_errors;         /* UART noise error */
    uint32_t sentences_ok;      /* sentences with a good checksum */
    uint32_t checksum_bad;      /* missing / wrong checksum */
    uint32_t line_overflow;     /* line longer than the assembly buffer */
    uint32_t rmc_count;
    uint32_t gga_count;
    uint32_t last_rx_ms;        /* uptime ms of the last valid sentence */
    uint32_t fix_valid;         /* RMC status 'A' -> 1, else 0 */
    uint32_t fix_quality;       /* GGA field 6 */
    uint32_t satellites;        /* GGA field 7 */
    uint32_t hdop_x100;
    uint32_t utc_hhmmss;        /* e.g. 134502 */
    uint32_t utc_ms;            /* fractional seconds in ms */
    uint32_t date_ddmmyy;
    int32_t  lat_e7;            /* degrees * 1e7, negative = south */
    int32_t  lon_e7;            /* degrees * 1e7, negative = west */
    int32_t  alt_cm;            /* GGA MSL altitude */
    int32_t  speed_mmps;        /* RMC speed over ground */
    uint32_t course_x100;       /* degrees * 100 */
    uint32_t fix_updates;       /* RMC sentences with a valid fix applied */
};

extern volatile struct gps_status g_gps;

/* Consistent copy of the decoded fix (taken inside a TX_DISABLE section), for other threads. */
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
    uint32_t last_fix_ms;       /* uptime ms of the last RMC with a valid fix (0 = never) */
    uint32_t have_fix_ever;     /* 1 once any RMC had a valid fix */
};

void gps_get_snapshot(struct gps_fix_snapshot *s);

/* Call from tx_application_define(). */
void gps_create(void);

#endif /* GPS_H */
