/**
 * @file
 * GPS driver: Adafruit Ultimate GPS (MTK3339 / PA1616) on the node UART.
 *
 * It uses PIN_CS0 (TX) and PIN_CS1 (RX), 9600 8N1. Plain app code: it uses only node_api.h and runs in your app
 * thread. List it in app.cmake: set(APP_DRIVERS gps).
 */
#ifndef GPS_H
#define GPS_H

#include "node_api.h"

/**
 * @defgroup gps GPS (Adafruit Ultimate GPS, UART)
 * Position, speed and course from a GPS receiver. Call gps_begin() in user_setup(), gps_poll() in every user_loop(),
 * and gps_read() when you want the position.
 *
 * gps_poll() reads the bytes that have arrived, assembles NMEA lines, checks the checksum and decodes RMC and GGA
 * (any talker) with integer code. 1.25 s after gps_begin() it sends PMTK314 (RMC + GGA only) and PMTK220 (1 Hz),
 * a few bytes per gps_poll() call; the configuration is sent again every 30 s while nothing valid arrives (the GPS may
 * power up after the MCU).
 * Call gps_poll() at least every 100 ms (the UART buffers 512 bytes, about 500 ms of NMEA at 9600 baud).
 *
 * The driver uses the UART, so PIN_CS0 and PIN_CS1 are not free for other use.
 *
 * @code
 * void user_setup(void) { gps_begin(); }
 * void user_loop(void)
 * {
 *     struct gps_data g;
 *     gps_poll();
 *     if (gps_read(&g)) {
 *         node_log("%.5f %.5f, %.1f m/s", (double)g.lat_deg, (double)g.lon_deg, (double)g.speed_mps);
 *     }
 * }
 * @endcode
 * @{
 */

/**
 * Statistics and the last fix, in integer units. Apps normally do not need it: use gps_read().
 *
 * It is the driver's own state (the variable `g_gps`), readable over SWD with a debugger.
 */
struct gps_status {
    uint32_t sentences_ok;      /**< Sentences with a good checksum. */
    uint32_t checksum_bad;      /**< Sentences with a missing or wrong checksum. */
    uint32_t line_overflow;     /**< Lines longer than the assembly buffer. */
    uint32_t rmc_count;         /**< RMC sentences decoded. */
    uint32_t gga_count;         /**< GGA sentences decoded. */
    uint32_t config_sent;       /**< Times the PMTK configuration was sent. */
    uint32_t last_rx_ms;        /**< node_millis() of the last valid sentence. */
    uint32_t last_fix_ms;       /**< node_millis() of the last RMC with a valid fix. */
    uint32_t have_fix_ever;     /**< 1 once any RMC had a valid fix. */
    uint32_t fix_valid;         /**< RMC status 'A' -> 1, else 0. */
    uint32_t fix_quality;       /**< GGA field 6. */
    uint32_t satellites;        /**< GGA field 7. */
    uint32_t hdop_x100;         /**< Horizontal dilution of precision times 100. */
    uint32_t utc_hhmmss;        /**< UTC time, for example 134502. */
    uint32_t utc_ms;            /**< Fractional seconds in ms. */
    uint32_t date_ddmmyy;       /**< Date, 0 = no date yet. */
    int32_t  lat_e7;            /**< Degrees * 1e7, negative = south. */
    int32_t  lon_e7;            /**< Degrees * 1e7, negative = west. */
    int32_t  alt_cm;            /**< GGA altitude above mean sea level, cm. */
    int32_t  speed_mmps;        /**< RMC speed over ground, mm/s. */
    uint32_t course_x100;       /**< Degrees * 100. */
    uint32_t fix_updates;       /**< RMC sentences with a valid fix applied. */
};

/** The driver's state: see struct gps_status. Apps normally do not need it. */
extern struct gps_status g_gps;

/**
 * Copy of the decoded fix in integer units. Apps normally do not need it: use gps_read().
 *
 * Same meaning as the members of struct gps_status with the same name.
 */
struct gps_fix_snapshot {
    uint32_t fix_valid;         /**< RMC status 'A' -> 1. */
    uint32_t fix_quality;       /**< GGA field 6. */
    uint32_t satellites;        /**< GGA field 7. */
    uint32_t hdop_x100;         /**< HDOP times 100. */
    int32_t  lat_e7;            /**< Degrees * 1e7, negative = south. */
    int32_t  lon_e7;            /**< Degrees * 1e7, negative = west. */
    int32_t  alt_cm;            /**< Altitude above mean sea level, cm. */
    int32_t  speed_mmps;        /**< Speed over ground, mm/s. */
    uint32_t course_x100;       /**< Degrees * 100. */
    uint32_t utc_hhmmss;        /**< UTC time, for example 134502. */
    uint32_t utc_ms;            /**< Fractional seconds in ms. */
    uint32_t date_ddmmyy;       /**< Date, 0 = no date yet. */
    uint32_t fix_updates;       /**< RMC sentences with a valid fix applied. */
    uint32_t rmc_count;         /**< RMC sentences decoded. */
    uint32_t last_fix_ms;       /**< node_millis() of the last RMC with a valid fix (0 = never). */
    uint32_t have_fix_ever;     /**< 1 once any RMC had a valid fix. */
};

/**
 * A fix in friendly units, filled by gps_read().
 *
 * Everything is a float, so the position has about 0.5 m resolution (7 digits). The exact position is in the raw
 * struct of gps_get_snapshot() (`lat_e7`, `lon_e7`: whole 1e-7 degrees, 1 cm); send it with node_send_raw().
 *
 * @code
 * struct gps_data g;
 * if (gps_read(&g) && g.satellites >= 4) {
 *     node_log("speed %.1f km/h", (double)(g.speed_mps * 3.6f));
 * }
 * @endcode
 */
struct gps_data {
    float    lat_deg;           /**< Latitude in degrees, negative = south. A float: about 0.5 m resolution. */
    float    lon_deg;           /**< Longitude in degrees, negative = west. A float: about 0.5 m resolution. */
    float    altitude_m;        /**< Altitude above mean sea level, m. */
    float    speed_mps;         /**< Speed over ground, m/s. */
    float    course_deg;        /**< Course over ground, 0..360, true north. */
    uint32_t satellites;        /**< Number of satellites used. */
};

/**
 * Start the GPS driver: open the UART at 9600 baud.
 *
 * Call it once in user_setup(). It takes PIN_CS0 and PIN_CS1 (see node_uart_begin()). It does not wait: the GPS is
 * configured later, from gps_poll(). Calling it again starts the configuration timing again.
 *
 * @return true if the UART runs; false if it could not start (PIN_CS0 or PIN_CS1 is used for something else; the log
 *         says what). Without the UART there is no GPS: use other pins.
 * @code
 * void user_setup(void)
 * {
 *     if (!gps_begin()) {
 *         node_log("no GPS");
 *     }
 * }
 * @endcode
 * @see gps_poll, gps_read
 */
bool gps_begin(void);

/**
 * Process the bytes the GPS has sent. Call it in every user_loop().
 *
 * It reads the bytes that have arrived (it never waits for more), decodes the sentences and sends the configuration
 * to the GPS when due. Sending the configuration takes a few bytes per call, so a call never waits more than about
 * 4 ms. Call it at least every 100 ms: the UART buffers 512 bytes, about 500 ms of data at 9600 baud, and bytes that
 * do not fit are lost. It does nothing before gps_begin().
 *
 * @code
 * void user_loop(void)
 * {
 *     gps_poll();
 * }
 * @endcode
 * @see gps_begin, gps_read
 */
void gps_poll(void);

/**
 * Copy the decoded fix in integer units.
 *
 * It is for code that wants the raw integer values (for example to send them on a channel without a float). Most apps
 * use gps_read(). Call it from the same thread as gps_poll() (normally the app thread).
 *
 * @param[out] s  Filled with the copy.
 * @code
 * struct gps_fix_snapshot s;
 * gps_get_snapshot(&s);
 * node_log("lat %d (1e-7 degrees)", (int)s.lat_e7);
 * @endcode
 * @see gps_read
 */
void gps_get_snapshot(struct gps_fix_snapshot *s);

/**
 * Get the position, speed and course in friendly units.
 *
 * Only a recent, valid fix is given: the GPS reports a valid fix, and the last valid position is not older than 3 s.
 * Never blocks.
 *
 * @param[out] out  Filled when the result is true. Not touched when false.
 * @return true if there is a fix; false if the GPS has no fix, never had one, or has sent no valid position for 3 s
 *         (antenna, sky view, wiring). Try again in the next loop. Check that gps_poll() is called, the wiring
 *         (GPS TX to PIN_CS1) and the log of gps_begin().
 * @code
 * struct gps_data g;
 * if (gps_read(&g)) {
 *     node_log("%.6f %.6f", g.lat_deg, g.lon_deg);
 * } else {
 *     node_log("no fix");
 * }
 * @endcode
 * @see gps_poll, gps_get_snapshot
 */
bool gps_read(struct gps_data *out);

/** @} */

#endif /* GPS_H */
