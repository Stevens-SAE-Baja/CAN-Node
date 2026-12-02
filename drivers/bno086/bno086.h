/*
 * IMU driver: BNO086 (CEVA SH-2 over SHTP) on the node I2C bus (header J5) with RST and INT on PIN_MISO and PIN_MOSI.
 * Plain app code: it uses only node_api.h. List it in app.cmake: set(APP_DRIVERS bno086).
 *
 *     void user_setup(void) { bno086_begin(50); }
 *     void user_loop(void)  { struct bno086_data d; if (bno086_read(&d)) { ... } }
 *
 * bno086_begin() starts the background task "imu". It hardware-resets the sensor (RST = PIN_MISO, output), waits for
 * INT (PIN_MOSI, input with pull-up, low = data waiting), finds it at 0x4A or 0x4B, reads the product ID and enables
 * Accelerometer, Calibrated Gyroscope, Linear Acceleration and Rotation Vector at rate_hz. Packets are read only while
 * INT is low and decoded with integer code. No input report for 1000 ms (or repeated I2C errors) resets the sensor and
 * starts again. The task uses 1 of the NODE_TASKS_MAX tasks and the I2C bus at 400 kHz (other I2C devices may share
 * it; their calls and the task's wait for each other). INT is polled once per ms.
 */
#ifndef BNO086_H
#define BNO086_H

#include "node_api.h"

/* State of the sensor (imu_snapshot.state). */
#define IMU_STATE_ABSENT       0U       /* never answered on the bus (retried every 500 ms) */
#define IMU_STATE_INIT         1U
#define IMU_STATE_RUNNING      2U
#define IMU_STATE_ERROR        3U       /* was found, now lost or re-initializing */

/* Statistics and last values, readable over SWD (uint32_t / int32_t). */
struct imu_status {
    uint32_t state;             /* IMU_STATE_* */
    uint32_t addr;              /* 7-bit address that answered (0x4A / 0x4B), 0 = never found */
    uint32_t sw_major;          /* Product ID response (0xF8) */
    uint32_t sw_minor;
    uint32_t part_number;
    uint32_t sw_build;
    uint32_t i2c_errors;        /* failed transfers after the sensor was found */
    uint32_t last_i2c_error;    /* enum node_i2c_error of the last failed transfer */
    uint32_t nacks;             /* address / data NACKs (sensor busy: normal, not in i2c_errors) */
    uint32_t resets;            /* sensor resets seen while running (reset-complete / advertisement) */
    uint32_t reinits;           /* driver re-initializations (hardware reset + start over) */
    uint32_t hw_resets;         /* hardware resets of the sensor through RST */
    uint32_t packets;           /* SHTP packets read */
    uint32_t parse_errors;      /* bad SHTP header / unknown report id */
    uint32_t cont_packets;      /* continuation packets discarded */
    uint32_t hdr_mismatch;      /* first full read returned a header that differs from the header-only read */
    uint32_t probe_fail;        /* failed probe reads while looking for the sensor */
    uint32_t int_timeouts;      /* waits for INT that timed out (safety-net wake-ups) */
    uint32_t accel_count;       /* samples per report */
    uint32_t gyro_count;
    uint32_t lin_count;
    uint32_t quat_count;
    uint32_t last_report_ms;    /* node_millis() of the last input report */
};

extern struct imu_status g_imu;

/* Debug: set to 1 over SWD to make the driver hardware-reset the sensor. */
extern volatile uint32_t g_imu_debug_reset;

/* Copy of the latest samples in integer units. */
struct imu_snapshot {
    uint32_t state;             /* IMU_STATE_* */
    int16_t  accel[3];          /* 0.01 m/s^2 */
    int16_t  lin[3];            /* 0.01 m/s^2 */
    int16_t  gyro[3];           /* 0.1 deg/s */
    int16_t  quat[4];           /* i, j, k, real, Q14 */
    uint32_t accel_acc;         /* accuracy 0..3 */
    uint32_t lin_acc;
    uint32_t gyro_acc;
    uint32_t quat_acc;
    uint32_t heading_acc_x100;  /* rotation vector accuracy estimate, deg * 100 */
    uint32_t accel_count;       /* samples so far (0 = none yet since the last init) */
    uint32_t lin_count;
    uint32_t gyro_count;
    uint32_t quat_count;
    uint32_t resets;
    uint32_t i2c_errors;
};

/* Friendly units. */
struct bno086_data {
    float accel[3];             /* m/s^2, with gravity */
    float linear_accel[3];      /* m/s^2, without gravity */
    float gyro[3];              /* degrees per second */
};

/* rate_hz 1..100. Call from user_setup(). false = bad rate, I2C or pins unavailable, no free task (see log). */
bool bno086_begin(uint32_t rate_hz);
void bno086_get_snapshot(struct imu_snapshot *s);       /* safe to call from the app thread while the task runs */
bool bno086_read(struct bno086_data *out);              /* false = sensor not running yet (out is not touched) */

#endif /* BNO086_H */
