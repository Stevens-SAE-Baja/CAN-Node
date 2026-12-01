/*
 * IMU driver: BNO086 (CEVA SH-2 over SHTP) on I2C2 (PB13 SDA, PB10 SCL) with RST (PB4) and INT (PB5), see board.h.
 * The "imu" ThreadX thread hardware-resets the sensor, waits for INT (power-up advertisement + reset-complete),
 * finds it at 0x4A (or 0x4B), reads the product ID and enables Accelerometer (0x01), Calibrated Gyroscope (0x02),
 * Linear Acceleration (0x04) and Rotation Vector (0x05) at IMU_RATE_HZ. INT (EXTI5, falling edge) wakes the thread
 * through a semaphore; packets are read only while INT is asserted and decoded with integer-only code into
 * g_imu (raw status) and an internal snapshot already converted to the CAN units of common/Inc/can_proto.h.
 * A reset of the sensor re-enables the features; 1000 ms without an input report (or repeated I2C errors)
 * hardware-resets the sensor and recovers the bus (clock-out recovery while the sensor is held in reset). imu_get_snapshot() gives the CAN thread a consistent
 * copy.
 */
#ifndef IMU_H
#define IMU_H

#include "main.h"
#include "can_proto.h"

#ifndef CAN_NODE_IMU
#define CAN_NODE_IMU           1        /* set by CMake NODE_IMU; 0 = IMU driver not built */
#endif
#ifndef IMU_RATE_HZ
#define IMU_RATE_HZ            50U      /* set by CMake IMU_RATE_HZ (1..100) */
#endif
#if IMU_RATE_HZ < 1 || IMU_RATE_HZ > 100
#error "IMU_RATE_HZ must be 1..100"
#endif

#define IMU_STATUS_MAGIC       0x1B0E0002UL

/* g_imu.state / snapshot state (same values as CAN_IMU_STATE_*) */
#define IMU_STATE_ABSENT       CAN_IMU_STATE_ABSENT     /* never answered on the bus (retried every 500 ms) */
#define IMU_STATE_INIT         CAN_IMU_STATE_INIT
#define IMU_STATE_RUNNING      CAN_IMU_STATE_RUNNING
#define IMU_STATE_ERROR        CAN_IMU_STATE_ERROR      /* was found, now lost / re-initializing */

/* init_result values */
#define IMU_INIT_OK            0U
#define IMU_INIT_ERR_CLOCK     1U   /* I2C2 kernel clock selection failed */
#define IMU_INIT_ERR_HAL       2U   /* HAL_I2C_Init / filter setup failed (retried by the thread) */

/* Diagnostics and last values, readable over SWD (all fields uint32_t / int32_t). */
struct imu_status {
    uint32_t magic;
    uint32_t init_result;
    uint32_t state;             /* IMU_STATE_* */
    uint32_t addr;              /* 7-bit address that answered (0x4A / 0x4B), 0 = never found */
    uint32_t sw_major;          /* Product ID response (0xF8) */
    uint32_t sw_minor;
    uint32_t part_number;
    uint32_t sw_build;
    uint32_t i2c_errors;        /* failed transfers after the sensor was found */
    uint32_t last_hal_error;    /* HAL_I2C_GetError() of the last failed transfer */
    uint32_t resets;            /* sensor resets seen while running (reset-complete / advertisement) */
    uint32_t reinits;           /* driver re-initializations (hardware reset + bus recovery) */
    uint32_t packets;           /* SHTP packets read */
    uint32_t parse_errors;      /* bad SHTP header / unknown report id */
    uint32_t accel_count;       /* samples per report */
    uint32_t gyro_count;
    uint32_t lin_count;
    uint32_t quat_count;
    uint32_t last_report_ms;    /* uptime ms of the last input report */
    int32_t  accel[3];          /* last values in CAN units (0.01 m/s^2) */
    int32_t  lin[3];            /* 0.01 m/s^2 */
    int32_t  gyro[3];           /* 0.1 deg/s */
    int32_t  quat[4];           /* i, j, k, real, Q14 */
    uint32_t accel_acc;         /* accuracy 0..3 per report */
    uint32_t lin_acc;
    uint32_t gyro_acc;
    uint32_t quat_acc;
    uint32_t heading_acc_x100;  /* rotation vector accuracy estimate, deg * 100 */
    /* appended diagnostics (magic 0x1B0E0002) */
    uint32_t nacks;             /* address / data NACKs (sensor busy: normal, not in i2c_errors) */
    uint32_t cont_packets;      /* continuation packets discarded */
    uint32_t hdr_mismatch;      /* first full read returned a header that differs from the header-only read */
    uint32_t ch_packets[6];     /* packets per SHTP channel */
    uint32_t ch_hdr[6];         /* last 4 header bytes seen per channel (LE word) */
    uint32_t ch1_first;         /* first 4 cargo bytes of the last ch 1 packet (LE word) */
    uint32_t ch2_first;         /* first 4 cargo bytes of the last ch 2 packet */
    uint32_t last_big_len;      /* length of the last packet that needed more than one read */
    uint32_t big_reads;         /* number of reads of the last multi-read packet */
    uint32_t probe_fail;        /* failed probe reads (NACK / timeout while looking for the sensor) */
    uint32_t busy_resets;       /* I2C2 peripheral reset through RCC because ISR.BUSY stayed set after re-init */
    uint32_t big_hdr[4];        /* first 4 header bytes of each read of the last multi-read packet (LE word) */
    uint32_t int_count;         /* INT falling edges seen by the EXTI5 ISR */
    uint32_t hw_resets;         /* hardware resets of the sensor through RST */
    uint32_t int_timeouts;      /* waits for INT that timed out (safety-net wake-ups) */
};

/* Debug: set to 1 over SWD to make the driver hardware-reset the sensor. */
extern volatile uint32_t g_imu_debug_reset;

extern volatile struct imu_status g_imu;

/* Consistent copy of the latest samples in CAN units (taken inside a TX_DISABLE section), for other threads. */
struct imu_snapshot {
    uint32_t state;             /* IMU_STATE_* */
    int16_t  accel[3];          /* 0.01 m/s^2 */
    int16_t  lin[3];            /* 0.01 m/s^2 */
    int16_t  gyro[3];           /* 0.1 deg/s */
    int16_t  quat[4];           /* i, j, k, real, Q14 */
    uint32_t accel_acc;         /* 0..3 */
    uint32_t lin_acc;
    uint32_t gyro_acc;
    uint32_t quat_acc;
    uint32_t heading_acc_x100;
    uint32_t accel_count;       /* samples so far (0 = none yet since the last init) */
    uint32_t lin_count;
    uint32_t gyro_count;
    uint32_t quat_count;
    uint32_t resets;
    uint32_t i2c_errors;
};

void imu_get_snapshot(struct imu_snapshot *s);

/* Call from tx_application_define(). */
void imu_create(void);

#endif /* IMU_H */
