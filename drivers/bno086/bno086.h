/**
 * @file
 * IMU driver: BNO086 (CEVA SH-2 over SHTP) on the node I2C bus.
 *
 * The sensor is on header J5, with RST on PIN_MISO and INT on PIN_MOSI. Plain app code: it uses only node_api.h.
 * List it in app.cmake: set(APP_DRIVERS bno086).
 */
#ifndef BNO086_H
#define BNO086_H

#include "node_api.h"

/**
 * @defgroup bno086 BNO086 IMU (I2C)
 * Acceleration and rotation rate from a BNO086 sensor. Call bno086_begin() in user_setup() and bno086_read() in
 * user_loop().
 *
 * bno086_begin() starts the background task "imu". It hardware-resets the sensor (RST = PIN_MISO, output), waits for
 * INT (PIN_MOSI, input with pull-up, low = data waiting), finds it at 0x4A or 0x4B, reads the product ID and enables
 * Accelerometer, Calibrated Gyroscope, Linear Acceleration and Rotation Vector at rate_hz. Packets are read only while
 * INT is low and decoded with integer code. No input report for 1000 ms (or repeated I2C errors) resets the sensor and
 * starts again. The task uses 1 of the NODE_TASKS_MAX tasks and the I2C bus at 400 kHz (other I2C devices may share
 * it; their calls and the task's wait for each other). INT is polled once per ms.
 *
 * Because the driver uses I2C, PIN_MISO and PIN_MOSI, those pins are not free for SPI or other use. The driver also
 * switches off the "no answer" log lines of node_i2c_log_errors(): the sensor does not answer while it is busy.
 *
 * @code
 * void user_setup(void) { bno086_begin(50); }
 * void user_loop(void)
 * {
 *     struct bno086_data d;
 *     if (bno086_read(&d)) {
 *         node_log("az %.2f m/s2", (double)d.accel[2]);
 *     }
 * }
 * @endcode
 * @{
 */

/** State of the sensor, in imu_snapshot.state. */
#define IMU_STATE_ABSENT       0U       /**< The sensor never answered on the bus (retried every 500 ms). */
#define IMU_STATE_INIT         1U       /**< Starting up. */
#define IMU_STATE_RUNNING      2U       /**< Delivering data. */
#define IMU_STATE_ERROR        3U       /**< It was found, and is now lost or re-initializing. */

/**
 * Statistics and last values, in integer units. Apps normally do not need it: use bno086_read().
 *
 * It is the driver's own state (the variable `g_imu`), readable over SWD with a debugger.
 */
struct imu_status {
    uint32_t state;             /**< IMU_STATE_*. */
    uint32_t addr;              /**< 7-bit address that answered (0x4A / 0x4B), 0 = never found. */
    uint32_t sw_major;          /**< Product ID response (0xF8): software version major. */
    uint32_t sw_minor;          /**< Software version minor. */
    uint32_t part_number;       /**< Part number. */
    uint32_t sw_build;          /**< Software build number. */
    uint32_t i2c_errors;        /**< Failed transfers after the sensor was found. */
    uint32_t last_i2c_error;    /**< enum node_i2c_error of the last failed transfer. */
    uint32_t nacks;             /**< Address / data NACKs (sensor busy: normal, not in i2c_errors). */
    uint32_t resets;            /**< Sensor resets seen while running (reset-complete / advertisement). */
    uint32_t reinits;           /**< Driver re-initializations (hardware reset + start over). */
    uint32_t hw_resets;         /**< Hardware resets of the sensor through RST. */
    uint32_t packets;           /**< SHTP packets read. */
    uint32_t parse_errors;      /**< Bad SHTP header / unknown report id. */
    uint32_t cont_packets;      /**< Continuation packets discarded. */
    uint32_t hdr_mismatch;      /**< First full read returned a header that differs from the header-only read. */
    uint32_t probe_fail;        /**< Failed probe reads while looking for the sensor. */
    uint32_t int_timeouts;      /**< Waits for INT that timed out (safety-net wake-ups). */
    uint32_t accel_count;       /**< Accelerometer samples. */
    uint32_t gyro_count;        /**< Gyroscope samples. */
    uint32_t lin_count;         /**< Linear acceleration samples. */
    uint32_t quat_count;        /**< Rotation vector samples. */
    uint32_t last_report_ms;    /**< node_millis() of the last input report. */
};

/** The driver's state: see struct imu_status. Apps normally do not need it. */
extern struct imu_status g_imu;

/** Debug: set it to 1 over SWD to make the driver hardware-reset the sensor. */
extern volatile uint32_t g_imu_debug_reset;

/**
 * Copy of the latest samples in integer units. Apps normally do not need it: use bno086_read().
 *
 * Filled by bno086_get_snapshot().
 */
struct imu_snapshot {
    uint32_t state;             /**< IMU_STATE_*. */
    int16_t  accel[3];          /**< Acceleration x, y, z, 0.01 m/s^2, with gravity. */
    int16_t  lin[3];            /**< Linear acceleration x, y, z, 0.01 m/s^2, without gravity. */
    int16_t  gyro[3];           /**< Rotation rate x, y, z, 0.1 deg/s. */
    int16_t  quat[4];           /**< Rotation vector i, j, k, real, Q14 (16384 = 1.0). */
    uint32_t accel_acc;         /**< Accuracy of the acceleration, 0..3. */
    uint32_t lin_acc;           /**< Accuracy of the linear acceleration, 0..3. */
    uint32_t gyro_acc;          /**< Accuracy of the rotation rate, 0..3. */
    uint32_t quat_acc;          /**< Accuracy of the rotation vector, 0..3. */
    uint32_t heading_acc_x100;  /**< Rotation vector accuracy estimate, deg * 100. */
    uint32_t accel_count;       /**< Samples so far (0 = none yet since the last init). */
    uint32_t lin_count;         /**< Linear acceleration samples so far. */
    uint32_t gyro_count;        /**< Gyroscope samples so far. */
    uint32_t quat_count;        /**< Rotation vector samples so far. */
    uint32_t resets;            /**< Sensor resets seen. */
    uint32_t i2c_errors;        /**< Failed I2C transfers. */
};

/**
 * Acceleration and rotation rate in friendly units, filled by bno086_read().
 *
 * @code
 * struct bno086_data d;
 * if (bno086_read(&d)) {
 *     node_log("gyro z %.1f deg/s", (double)d.gyro[2]);
 * }
 * @endcode
 */
struct bno086_data {
    float accel[3];             /**< x, y, z in m/s^2, with gravity. */
    float linear_accel[3];      /**< x, y, z in m/s^2, without gravity. */
    float gyro[3];              /**< x, y, z in degrees per second. */
};

/**
 * Start the IMU driver and its background task.
 *
 * Call it once in user_setup(). It starts I2C at 400 kHz (node_i2c_begin()), makes PIN_MISO (RST) an output and
 * PIN_MOSI (INT) an input with pull-up, and starts the task "imu". It does not wait for the sensor: the task starts it,
 * so bno086_read() gives false for the first moments.
 *
 * @param rate_hz  Samples per second, 1..100.
 * @return true if the driver is started; false if `rate_hz` is not 1..100, it was already started, I2C did not
 *         start, the pins are used for something else, or no task is free (the log says which; the driver needs 1
 *         of the 2 tasks).
 * @code
 * void user_setup(void)
 * {
 *     if (!bno086_begin(100)) {
 *         node_log("IMU did not start");
 *     }
 * }
 * @endcode
 * @see bno086_read
 */
bool bno086_begin(uint32_t rate_hz);

/**
 * Copy the latest samples in integer units.
 *
 * Safe to call from the app thread while the task runs: it takes node_lock() for the copy. Most apps use
 * bno086_read().
 *
 * @param[out] s  Filled with the copy.
 * @code
 * struct imu_snapshot s;
 * bno086_get_snapshot(&s);
 * if (s.state == IMU_STATE_RUNNING) {
 *     node_log("accel z %d (0.01 m/s^2)", (int)s.accel[2]);
 * }
 * @endcode
 * @see bno086_read
 */
void bno086_get_snapshot(struct imu_snapshot *s);

/**
 * Get acceleration and rotation rate in friendly units.
 *
 * Never waits for the sensor: it gives the latest values the task has read.
 *
 * @param[out] out  Filled when the result is true. Not touched when false.
 * @return true if the sensor is running and has delivered a sample; false if it is not running yet (starting, not
 *         found, lost and restarting). Try again in the next loop. If it stays false, check the wiring (I2C address
 *         0x4A or 0x4B, RST, INT) and the log.
 * @code
 * struct bno086_data d;
 * if (bno086_read(&d)) {
 *     node_log("%.2f %.2f %.2f", (double)d.accel[0], (double)d.accel[1], (double)d.accel[2]);
 * }
 * @endcode
 * @see bno086_begin, bno086_get_snapshot
 */
bool bno086_read(struct bno086_data *out);

/** @} */

#endif /* BNO086_H */
