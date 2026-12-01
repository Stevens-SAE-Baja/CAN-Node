/*
 * BNO086 IMU on I2C2 (see imu.h). PB13 = SDA, PB10 = SCL (AF4, open drain, 4.7 k external pull-ups), PB4 = RST
 * (push-pull, idle high), PB5 = INT (input, pull-up, EXTI5 falling edge -> semaphore). Packets are read only while
 * INT is asserted (low); the sensor keeps INT low until its FIFO is empty.
 *
 * I2C timing. Kernel clock = PCLK1 = 250 MHz (tI2CCLK = 4 ns). PRESC = 9: tPRESC = 10 / 250 MHz = 40 ns.
 *   Fast mode 400 kHz (IMU_I2C_TIMING_FM = 0x90961324):
 *     SCLL  = 0x24 = 36: tLOW  = (36 + 1) * 40 ns = 1.48 us  (>= 1.3 us)
 *     SCLH  = 0x13 = 19: tHIGH = (19 + 1) * 40 ns = 0.80 us  (>= 0.6 us)
 *     SCL period = 2.28 us + rise / fall (about 0.3 us with 4.7 k) + 2..3 tI2CCLK sync + analog filter
 *                = about 2.7 us, i.e. about 370 kHz (never above 400 kHz)
 *     SCLDEL = 9: tSU;DAT = (9 + 1) * 40 ns = 400 ns  (>= tr(max 300 ns) + 100 ns data setup, ST AN4235 formula)
 *     SDADEL = 6: 6 * 40 ns = 240 ns, so tHD;DAT >= tf(max 300 ns) - tAF(min 50 ns) - 3 * 4 ns holds, and
 *                 tVD;DAT = 240 + tAF(max 260) + 4 * 4 = about 0.52 us (<= 0.9 us)
 *   Standard mode 100 kHz fallback (IMU_I2C_TIMING_SM = 0x90F6687C, same PRESC 9, define IMU_I2C_TIMING):
 *     SCLL = 0x7C: tLOW = 125 * 40 ns = 5.0 us (>= 4.7); SCLH = 0x68: tHIGH = 105 * 40 ns = 4.2 us (>= 4.0);
 *     SCLDEL = 15 (640 ns; tr is 0.2 us with 4.7 k), SDADEL = 6. Period = about 9.7 us.
 * Analog filter on, digital filter off, clock stretching on (NOSTRETCH off): the BNO08x stretches SCL.
 *
 * SHTP / SH-2: packets are a 4 byte header (length LE16, bit 15 = continuation; channel; sequence) plus cargo.
 * The sensor is read the SparkFun / Adafruit way: read a 4 byte header, if the length is 0 nothing is pending,
 * else read the cargo in chunks of IMU_CHUNK bytes (each read returns a fresh 4 byte header first, which is
 * discarded). Only the first IMU_PKT_MAX cargo bytes are kept, the rest is read and thrown away (advertisement
 * packets on channel 0 are about 280 bytes). Continuation packets are discarded (no input report is that big).
 */
#include "imu.h"
#include "tx_api.h"

#define IMU_THREAD_STACK_SIZE   2048U
#define IMU_THREAD_PRIORITY     11U

#define IMU_I2C_TIMING_FM       0x90961324UL
#define IMU_I2C_TIMING_SM       0x90F6687CUL
#ifndef IMU_I2C_TIMING
#define IMU_I2C_TIMING          IMU_I2C_TIMING_FM
#endif

#define IMU_ADDR_A              0x4AU
#define IMU_ADDR_B              0x4BU
#define IMU_PKT_MAX             128U    /* cargo bytes kept per packet */
#define IMU_RD_MAX              132U    /* bytes per I2C read, header included */
#ifndef IMU_HDR_TIMEOUT_MS
#define IMU_HDR_TIMEOUT_MS      100U    /* the BNO08x can stretch SCL for tens of ms: never abort early */
#endif
#ifndef IMU_RD_TIMEOUT_MS
#define IMU_RD_TIMEOUT_MS       150U
#endif
#ifndef IMU_WR_TIMEOUT_MS
#define IMU_WR_TIMEOUT_MS       150U
#endif
#ifndef IMU_HDR_GAP_MS
#define IMU_HDR_GAP_MS          2U      /* delay between the 4 byte header read and the full read (see read_packet) */
#endif
#define IMU_RST_LOW_MS          10U     /* RST low time (CEVA minimum is 10 ns) */
#define IMU_BOOT_INT_MS         600U    /* max wait for INT after RST release (boot is about 90..200 ms) */
#define IMU_INT_TIMEOUT_MS      30U     /* safety-net wake-up when no INT edge arrives */
#define IMU_DRAIN_QUIET_MS      120U    /* drain ends after this long without INT */
#define IMU_SCL_RELEASE_MS      200U    /* max wait for a stretching sensor to release SCL before recovery */
#define IMU_RECOVER_PULSES      16U
#define IMU_WR_TRIES            10U
#define IMU_MAX_PKTS_PER_POLL   8U
#define IMU_ABSENT_RETRY_MS     500U
#define IMU_DRAIN_MS            1000U   /* max drain time after a reset */
#define IMU_INT_PRIORITY        6U
#define IMU_PRODUCT_WAIT_MS     500U
#define IMU_PRODUCT_RESEND_MS   150U
#define IMU_SILENT_MS           1000U
#define IMU_ERR_STREAK_MAX      5U
#define IMU_REPORT_INTERVAL_US  (1000000UL / IMU_RATE_HZ)

/* SHTP channels */
#define CH_COMMAND              0U      /* advertisement */
#define CH_EXECUTABLE           1U      /* host: 1 = reset; sensor: 1 = reset complete */
#define CH_CONTROL              2U      /* SH-2 commands */
#define CH_REPORTS              3U      /* input sensor reports */
#define CH_COUNT                6U

/* SH-2 control report IDs (channel 2) */
#define SH2_GET_FEATURE_RESP    0xFCU
#define SH2_SET_FEATURE         0xFDU
#define SH2_PRODUCT_ID_RESP     0xF8U
#define SH2_PRODUCT_ID_REQ      0xF9U
#define SH2_COMMAND_RESP        0xF1U

/* SH-2 input report IDs */
#define SH2_ACCELEROMETER       0x01U
#define SH2_GYROSCOPE           0x02U
#define SH2_LINEAR_ACCEL        0x04U
#define SH2_ROTATION_VECTOR     0x05U
#define SH2_TIMESTAMP_REBASE    0xFAU
#define SH2_BASE_TIMESTAMP      0xFBU

#define MS_TO_TICKS(ms)  ((ULONG)(((ms) * TX_TIMER_TICKS_PER_SECOND) / 1000UL))

volatile struct imu_status g_imu = { .magic = IMU_STATUS_MAGIC };

static I2C_HandleTypeDef hi2c;
static uint8_t  addr7;                      /* 0 until the sensor answered */
static uint8_t  tx_seq[CH_COUNT];
static uint8_t  pkt[IMU_PKT_MAX];
static uint8_t  rdbuf[IMU_RD_MAX];
static uint32_t err_streak;
static uint32_t reset_seen;                 /* set by the packet handler: reset-complete / advertisement */
static uint32_t reset_complete_seen;        /* ch 1 reset-complete since cleared */
static uint32_t product_seen;
volatile uint32_t g_imu_debug_reset;
static TX_SEMAPHORE imu_int_sem;            /* put by EXTI5_IRQHandler (ceiling 1) */
static struct imu_snapshot cur;             /* written by the thread in TX_DISABLE, read by imu_get_snapshot() */

static TX_THREAD imu_thread;
static ULONG imu_thread_stack[IMU_THREAD_STACK_SIZE / sizeof(ULONG)];

void HAL_I2C_MspInit(I2C_HandleTypeDef *h)
{
    if (h->Instance == I2C2) {
        GPIO_InitTypeDef gpio = {0};

        __HAL_RCC_I2C2_CLK_ENABLE();
        IMU_I2C_GPIO_CLK_ENABLE();

        gpio.Pin = IMU_I2C_SCL_PIN | IMU_I2C_SDA_PIN;
        gpio.Mode = GPIO_MODE_AF_OD;
        gpio.Pull = GPIO_NOPULL;            /* external 4.7 k pull-ups */
        gpio.Speed = GPIO_SPEED_FREQ_LOW;
        gpio.Alternate = IMU_I2C_AF;
        HAL_GPIO_Init(IMU_I2C_PORT, &gpio);
    }
}

void HAL_I2C_MspDeInit(I2C_HandleTypeDef *h)
{
    if (h->Instance == I2C2) {
        __HAL_RCC_I2C2_FORCE_RESET();
        __HAL_RCC_I2C2_RELEASE_RESET();
        __HAL_RCC_I2C2_CLK_DISABLE();
        HAL_GPIO_DeInit(IMU_I2C_PORT, IMU_I2C_SCL_PIN | IMU_I2C_SDA_PIN);
    }
}

/* ---- RST / INT ---- */

void EXTI5_IRQHandler(void)
{
    if ((EXTI->FPR1 & (1UL << 5)) != 0U) {
        EXTI->FPR1 = (1UL << 5);
        g_imu.int_count++;
        (void)tx_semaphore_ceiling_put(&imu_int_sem, 1);
    }
}

static void rst_int_init(void)
{
    GPIO_InitTypeDef gpio = {0};

    IMU_I2C_GPIO_CLK_ENABLE();
    HAL_GPIO_WritePin(IMU_RST_PORT, IMU_RST_PIN, GPIO_PIN_SET);     /* idle high before the pin becomes an output */
    gpio.Pin = IMU_RST_PIN;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(IMU_RST_PORT, &gpio);

    gpio.Pin = IMU_INT_PIN;
    gpio.Mode = GPIO_MODE_IT_FALLING;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(IMU_INT_PORT, &gpio);
    EXTI->FPR1 = (1UL << 5);
    HAL_NVIC_SetPriority(IMU_INT_IRQn, IMU_INT_PRIORITY, 0);
    HAL_NVIC_EnableIRQ(IMU_INT_IRQn);
}

static int int_asserted(void)
{
    return HAL_GPIO_ReadPin(IMU_INT_PORT, IMU_INT_PIN) == GPIO_PIN_RESET;
}

/* Wait up to ms for the sensor to assert INT. 1 = INT is low (data pending). */
static int int_wait(uint32_t ms)
{
    if (int_asserted()) {
        return 1;
    }
    if (tx_semaphore_get(&imu_int_sem, MS_TO_TICKS(ms)) == TX_SUCCESS) {
        return 1;
    }
    g_imu.int_timeouts++;
    return int_asserted();
}

static uint32_t uptime_ms(void)
{
    ULONG t = tx_time_get();

    return (uint32_t)(t / TX_TIMER_TICKS_PER_SECOND) * 1000U +
           (uint32_t)(t % TX_TIMER_TICKS_PER_SECOND) * 1000U / TX_TIMER_TICKS_PER_SECOND;
}

static void sleep_ms(uint32_t ms)
{
    tx_thread_sleep(MS_TO_TICKS(ms));
}

/* ~5 us at 250 MHz (rough; only has to be slower than the sensor's minimum, never faster than 100 kHz). */
static void delay_5us(void)
{
    for (volatile uint32_t i = 0; i < 250U; i++) {
    }
}

/* ---- I2C bring-up and bus recovery ---- */

static uint32_t i2c_setup(void)
{
    RCC_PeriphCLKInitTypeDef pclk = {0};

    pclk.PeriphClockSelection = RCC_PERIPHCLK_I2C2;
    pclk.I2c2ClockSelection = RCC_I2C2CLKSOURCE_PCLK1;
    if (HAL_RCCEx_PeriphCLKConfig(&pclk) != HAL_OK) {
        return IMU_INIT_ERR_CLOCK;
    }

    hi2c.Instance = I2C2;
    hi2c.Init.Timing = IMU_I2C_TIMING;
    hi2c.Init.OwnAddress1 = 0;
    hi2c.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    hi2c.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c.Init.OwnAddress2 = 0;
    hi2c.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
    hi2c.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;    /* the BNO08x stretches SCL */
    if (HAL_I2C_Init(&hi2c) != HAL_OK ||
        HAL_I2CEx_ConfigAnalogFilter(&hi2c, I2C_ANALOGFILTER_ENABLE) != HAL_OK ||
        HAL_I2CEx_ConfigDigitalFilter(&hi2c, 0) != HAL_OK) {
        return IMU_INIT_ERR_HAL;
    }
    return IMU_INIT_OK;
}

static GPIO_PinState scl_read(void)
{
    return HAL_GPIO_ReadPin(IMU_I2C_PORT, IMU_I2C_SCL_PIN);
}

/* Wait (thread context) until SCL reads high (sensor finished stretching). */
static uint32_t wait_scl_high(uint32_t ms)
{
    uint32_t t0 = uptime_ms();

    while (scl_read() != GPIO_PIN_SET) {
        if ((uptime_ms() - t0) >= ms) {
            return 0;
        }
        sleep_ms(1U);
    }
    return 1;
}

/* SCL high with the sensor allowed to stretch it (bit-banged, bounded). */
static void scl_release(void)
{
    HAL_GPIO_WritePin(IMU_I2C_PORT, IMU_I2C_SCL_PIN, GPIO_PIN_SET);
    for (uint32_t i = 0; i < 2000U && scl_read() != GPIO_PIN_SET; i++) {
        delay_5us();
    }
}

/*
 * Release a stuck bus. First let a clock-stretching sensor finish (SCL high, up to IMU_SCL_RELEASE_MS), then
 * peripheral off, SCL / SDA as open-drain GPIO, clock SCL until SDA is high (max IMU_RECOVER_PULSES), a proper STOP,
 * peripheral back on; if the peripheral still shows BUSY it is reset through RCC and set up again.
 */
static uint32_t bus_recover(void)
{
    GPIO_InitTypeDef gpio = {0};
    uint32_t r;

    (void)wait_scl_high(IMU_SCL_RELEASE_MS);
    (void)HAL_I2C_DeInit(&hi2c);
    IMU_I2C_GPIO_CLK_ENABLE();
    HAL_GPIO_WritePin(IMU_I2C_PORT, IMU_I2C_SCL_PIN | IMU_I2C_SDA_PIN, GPIO_PIN_SET);
    gpio.Pin = IMU_I2C_SCL_PIN | IMU_I2C_SDA_PIN;
    gpio.Mode = GPIO_MODE_OUTPUT_OD;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(IMU_I2C_PORT, &gpio);
    delay_5us();

    for (uint32_t i = 0; i < IMU_RECOVER_PULSES; i++) {
        if (HAL_GPIO_ReadPin(IMU_I2C_PORT, IMU_I2C_SDA_PIN) == GPIO_PIN_SET && i > 0U) {
            break;
        }
        HAL_GPIO_WritePin(IMU_I2C_PORT, IMU_I2C_SCL_PIN, GPIO_PIN_RESET);
        delay_5us();
        scl_release();
        delay_5us();                        /* a full high period before sampling SDA */
        if (HAL_GPIO_ReadPin(IMU_I2C_PORT, IMU_I2C_SDA_PIN) == GPIO_PIN_SET) {
            break;
        }
    }
    /* STOP: SCL low, SDA low, SCL high, SDA high */
    HAL_GPIO_WritePin(IMU_I2C_PORT, IMU_I2C_SCL_PIN, GPIO_PIN_RESET);
    delay_5us();
    HAL_GPIO_WritePin(IMU_I2C_PORT, IMU_I2C_SDA_PIN, GPIO_PIN_RESET);
    delay_5us();
    scl_release();
    delay_5us();
    HAL_GPIO_WritePin(IMU_I2C_PORT, IMU_I2C_SDA_PIN, GPIO_PIN_SET);
    delay_5us();

    r = i2c_setup();                        /* MspInit puts the pins back on AF4 */
    if (r == IMU_INIT_OK && (I2C2->ISR & I2C_ISR_BUSY) != 0U) {
        g_imu.busy_resets++;
        (void)HAL_I2C_DeInit(&hi2c);
        __HAL_RCC_I2C2_FORCE_RESET();
        __HAL_RCC_I2C2_RELEASE_RESET();
        r = i2c_setup();
    }
    return r;
}

/* A transfer failed. A NACK is counted separately (returns 0); anything else is an error and the bus is
   recovered (returns 1). */
static int i2c_failed(void)
{
    uint32_t e = HAL_I2C_GetError(&hi2c);

    if (e == HAL_I2C_ERROR_AF) {            /* sensor busy: normal */
        g_imu.nacks++;
        return 0;
    }
    g_imu.last_hal_error = e;
    if (addr7 != 0U) {
        g_imu.i2c_errors++;
    }
    err_streak++;
    (void)bus_recover();
    return 1;
}

/* ---- SHTP transport ---- */

/* Send one SHTP packet on a channel (thread context only). 0 = ok. */
static int shtp_write(uint32_t channel, const uint8_t *payload, uint32_t n)
{
    uint8_t buf[4U + 20U];
    uint32_t len = n + 4U;

    if (n > 20U) {
        return -1;
    }
    buf[0] = (uint8_t)len;
    buf[1] = (uint8_t)(len >> 8);
    buf[2] = (uint8_t)channel;
    buf[3] = tx_seq[channel]++;
    for (uint32_t i = 0; i < n; i++) {
        buf[4U + i] = payload[i];
    }
    for (uint32_t t = 0; t < IMU_WR_TRIES; t++) {
        if (HAL_I2C_Master_Transmit(&hi2c, (uint16_t)(addr7 << 1), buf, (uint16_t)len, IMU_WR_TIMEOUT_MS) ==
            HAL_OK) {
            err_streak = 0;
            return 0;
        }
        (void)i2c_failed();
        sleep_ms(5U);
    }
    return -1;
}

static int16_t get_i16(const uint8_t *p)
{
    return (int16_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8));
}

/* Length in bytes (id included) of a standard SH-2 input report, 0 = unknown (the rest of the packet is dropped). */
static uint32_t report_len(uint32_t id)
{
    switch (id) {
    case SH2_BASE_TIMESTAMP:
    case SH2_TIMESTAMP_REBASE:  return 5;
    case 0x01: case 0x02: case 0x03: case 0x04:     /* accel, gyro, mag, linear accel */
    case 0x06:                  return 10;          /* gravity */
    case 0x05: case 0x09:       return 14;          /* rotation vector, geomagnetic rotation vector */
    case 0x08:                  return 12;          /* game rotation vector */
    case 0x07: case 0x0F:       return 16;          /* uncalibrated gyro / mag */
    case 0x0A: case 0x0B:       return 8;           /* pressure, ambient light */
    case 0x0C: case 0x0D: case 0x0E: return 6;      /* humidity, proximity, temperature */
    case 0x10:                  return 5;           /* tap detector */
    case 0x11:                  return 12;          /* step counter */
    case 0x12: case 0x13:       return 6;           /* significant motion, stability classifier */
    case 0x14: case 0x15: case 0x16: return 16;     /* raw accel / gyro / mag */
    case 0x18:                  return 8;           /* step detector */
    case 0x19: case 0x1A:       return 6;           /* shake, flip detector */
    case 0x1B:                  return 8;           /* pickup detector */
    case 0x1C:                  return 6;           /* stability detector */
    case 0x1E:                  return 16;          /* personal activity classifier */
    case 0x1F: case 0x20: case 0x21: case 0x22: return 6;   /* sleep, tilt, pocket, circle detector */
    case 0x28:                  return 14;          /* ARVR stabilized rotation vector */
    case 0x29:                  return 12;          /* ARVR stabilized game rotation vector */
    case 0x2A:                  return 14;          /* gyro integrated rotation vector */
    default:                    return 0;
    }
}

/* ---- unit conversion ---- */

static int16_t sat16(int32_t v)
{
    return (v > 32767) ? 32767 : ((v < -32767) ? -32767 : (int16_t)v);
}

/* Q8 m/s^2 -> 0.01 m/s^2: raw * 100 / 256 = raw * 25 / 64 */
static int16_t conv_accel(int16_t raw)
{
    return sat16(((int32_t)raw * 25 + 32) >> 6);
}

/* Q9 rad/s -> 0.1 deg/s: raw * 1800 / (pi * 512) = raw * 1173418 / 2^20 */
static int16_t conv_gyro(int16_t raw)
{
    return sat16((int32_t)((((int64_t)raw * 1173418LL) + (1LL << 19)) >> 20));
}

/* Q12 rad -> deg * 100: raw * 18000 / (pi * 4096) = raw * 91673 / 2^16 */
static uint32_t conv_heading(int16_t raw)
{
    uint32_t v = (raw > 0) ? (uint32_t)raw : 0U;
    uint32_t d = (v * 91673UL) >> 16;

    return (d > 0xFFFFU) ? 0xFFFFU : d;
}

/* ---- input report decoding (thread context) ---- */

static void decode_report(uint32_t id, const uint8_t *r)
{
    TX_INTERRUPT_SAVE_AREA
    int16_t v[4];
    uint32_t acc = (uint32_t)r[2] & 3U;
    uint32_t heading = 0;

    switch (id) {
    case SH2_ACCELEROMETER:
        for (uint32_t k = 0; k < 3U; k++) {
            v[k] = conv_accel(get_i16(&r[4U + 2U * k]));
        }
        TX_DISABLE
        for (uint32_t k = 0; k < 3U; k++) {
            cur.accel[k] = v[k];
            g_imu.accel[k] = v[k];
        }
        cur.accel_acc = g_imu.accel_acc = acc;
        cur.accel_count++;
        g_imu.accel_count++;
        TX_RESTORE
        break;
    case SH2_LINEAR_ACCEL:
        for (uint32_t k = 0; k < 3U; k++) {
            v[k] = conv_accel(get_i16(&r[4U + 2U * k]));
        }
        TX_DISABLE
        for (uint32_t k = 0; k < 3U; k++) {
            cur.lin[k] = v[k];
            g_imu.lin[k] = v[k];
        }
        cur.lin_acc = g_imu.lin_acc = acc;
        cur.lin_count++;
        g_imu.lin_count++;
        TX_RESTORE
        break;
    case SH2_GYROSCOPE:
        for (uint32_t k = 0; k < 3U; k++) {
            v[k] = conv_gyro(get_i16(&r[4U + 2U * k]));
        }
        TX_DISABLE
        for (uint32_t k = 0; k < 3U; k++) {
            cur.gyro[k] = v[k];
            g_imu.gyro[k] = v[k];
        }
        cur.gyro_acc = g_imu.gyro_acc = acc;
        cur.gyro_count++;
        g_imu.gyro_count++;
        TX_RESTORE
        break;
    case SH2_ROTATION_VECTOR:
        for (uint32_t k = 0; k < 4U; k++) {
            v[k] = get_i16(&r[4U + 2U * k]);        /* i, j, k, real (Q14) */
        }
        heading = conv_heading(get_i16(&r[12]));    /* accuracy estimate Q12 rad */
        TX_DISABLE
        for (uint32_t k = 0; k < 4U; k++) {
            cur.quat[k] = v[k];
            g_imu.quat[k] = v[k];
        }
        cur.quat_acc = g_imu.quat_acc = acc;
        cur.heading_acc_x100 = g_imu.heading_acc_x100 = heading;
        cur.quat_count++;
        g_imu.quat_count++;
        TX_RESTORE
        break;
    default:
        return;
    }
    g_imu.last_report_ms = uptime_ms();
}

/* Channel 3 cargo: base timestamp (0xFB) then one or more reports; a report that is cut off ends the packet. */
static void parse_reports(const uint8_t *p, uint32_t n)
{
    uint32_t i = 0;

    while (i < n) {
        uint32_t len = report_len(p[i]);

        if (len == 0U) {
            g_imu.parse_errors++;
            return;
        }
        if (i + len > n) {
            return;
        }
        decode_report(p[i], &p[i]);
        i += len;
    }
}

static void handle_packet(uint32_t channel, const uint8_t *p, uint32_t n)
{
    if (n == 0U) {
        return;
    }
    switch (channel) {
    case CH_COMMAND:
        reset_seen = 1;                             /* advertisement: the sensor (re)booted */
        break;
    case CH_EXECUTABLE:
        if (p[0] == 0x01U) {                        /* reset complete */
            reset_seen = 1;
            reset_complete_seen = 1;
        }
        break;
    case CH_CONTROL:
        if (p[0] == SH2_COMMAND_RESP && n >= 3U && (p[2] & 0x7FU) == 4U) {   /* initialization complete */
            reset_seen = 1;
        }
        if (p[0] == SH2_PRODUCT_ID_RESP && n >= 12U) {
            g_imu.sw_major = p[2];
            g_imu.sw_minor = p[3];
            g_imu.part_number = can_proto_get_u32le(&p[4]);
            g_imu.sw_build = can_proto_get_u32le(&p[8]);
            product_seen = 1;
        }
        break;
    case CH_REPORTS:
        parse_reports(p, n);
        break;
    default:
        break;
    }
}

static uint32_t le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

/*
 * Read at most one SHTP packet: a 4 byte header-only read (does not consume the packet), then the whole packet in
 * reads of up to IMU_RD_MAX bytes: the first starts at the packet header, each later one begins with a fresh 4 byte
 * (continuation) header followed by the next cargo. Only IMU_PKT_MAX cargo bytes are kept.
 * 1 = packet handled, 0 = nothing pending (or sensor busy / NACK), -1 = I2C error.
 */
static int read_packet(void)
{
    uint8_t hdr[4];
    uint16_t a = (uint16_t)(addr7 << 1);
    uint32_t len, channel, cont, left, stored = 0, reads = 0;

    if (HAL_I2C_Master_Receive(&hi2c, a, hdr, 4, IMU_HDR_TIMEOUT_MS) != HAL_OK) {
        return i2c_failed() ? -1 : 0;
    }
    err_streak = 0;
    len = (uint32_t)hdr[0] | ((uint32_t)hdr[1] << 8);
    channel = hdr[2];
    cont = len & 0x8000U;
    len &= 0x7FFFU;
    if (len == 0U || (hdr[0] == 0xFFU && hdr[1] == 0xFFU)) {
        return 0;
    }
    if (len < 4U || channel >= CH_COUNT) {
        g_imu.parse_errors++;
        return 0;
    }

#if IMU_HDR_GAP_MS > 0U
    sleep_ms(IMU_HDR_GAP_MS);                   /* the sensor needs a moment after the header peek: an immediate
                                                   full read returns all zeros (verified on hardware) */
#endif
    left = len - 4U;
    while (reads == 0U || left > 0U) {
        /* first read: whole packet from its header; later reads: 4 byte continuation header + next cargo */
        uint32_t n = (reads == 0U) ? len : (left + 4U);
        uint32_t take;

        if (n > IMU_RD_MAX) {
            n = IMU_RD_MAX;
        }
        if (HAL_I2C_Master_Receive(&hi2c, a, rdbuf, (uint16_t)n, IMU_RD_TIMEOUT_MS) != HAL_OK) {
            return i2c_failed() ? -1 : 0;
        }
        if (reads < 4U) {
            g_imu.big_hdr[reads] = le32(rdbuf);
        }
        if (reads == 0U && (((uint32_t)rdbuf[0] | ((uint32_t)rdbuf[1] << 8)) & 0x7FFFU) != len) {
            g_imu.hdr_mismatch++;
        }
        reads++;
        take = n - 4U;
        for (uint32_t i = 0; i < take; i++) {
            if (stored < IMU_PKT_MAX) {
                pkt[stored++] = rdbuf[4U + i];
            }
        }
        left -= take;
        if (reads > 64U) {
            break;
        }
    }
    if (reads > 1U) {
        g_imu.last_big_len = len;
        g_imu.big_reads = reads;
    }
    g_imu.packets++;
    g_imu.ch_packets[channel]++;
    g_imu.ch_hdr[channel] = le32(hdr);
    if (channel == CH_EXECUTABLE && stored >= 4U) {
        g_imu.ch1_first = le32(pkt);
    } else if (channel == CH_CONTROL && stored >= 4U) {
        g_imu.ch2_first = le32(pkt);
    }
    if (cont != 0U) {
        g_imu.cont_packets++;
    } else {
        handle_packet(channel, pkt, stored);
    }
    return 1;
}

/* Wait up to ms for INT, then read packets while INT stays asserted. Returns the number of packets read. */
static uint32_t service(uint32_t ms)
{
    uint32_t n = 0;

    if (!int_wait(ms)) {
        return 0;
    }
    while (int_asserted() && n < IMU_MAX_PKTS_PER_POLL && err_streak < IMU_ERR_STREAK_MAX) {
        if (read_packet() != 1) {
            sleep_ms(1U);                       /* INT low but nothing readable (NACK / empty): do not spin */
            break;
        }
        n++;
    }
    return n;
}

/* Process packets after a reset until INT has been quiet for IMU_DRAIN_QUIET_MS (or ms in total). */
static void drain(uint32_t ms)
{
    uint32_t t0 = uptime_ms();
    uint32_t last = t0;

    while ((uptime_ms() - t0) < ms && (uptime_ms() - last) < IMU_DRAIN_QUIET_MS && err_streak < IMU_ERR_STREAK_MAX) {
        if (service(10U) > 0U) {
            last = uptime_ms();
        }
    }
}

/* ---- sensor start-up ---- */

static int set_feature(uint32_t id)
{
    uint8_t m[17] = {0};

    m[0] = SH2_SET_FEATURE;
    m[1] = (uint8_t)id;
    can_proto_put_u32le(&m[5], IMU_REPORT_INTERVAL_US);
    return shtp_write(CH_CONTROL, m, sizeof(m));
}

static int enable_features(void)
{
    return (set_feature(SH2_ACCELEROMETER) == 0 && set_feature(SH2_GYROSCOPE) == 0 &&
            set_feature(SH2_LINEAR_ACCEL) == 0 && set_feature(SH2_ROTATION_VECTOR) == 0) ? 0 : -1;
}

static void cur_clear(uint32_t state)
{
    TX_INTERRUPT_SAVE_AREA

    TX_DISABLE
    cur = (struct imu_snapshot){0};
    cur.state = state;
    g_imu.state = state;
    TX_RESTORE
}

static void set_state(uint32_t state)
{
    TX_INTERRUPT_SAVE_AREA

    TX_DISABLE
    cur.state = state;
    g_imu.state = state;
    TX_RESTORE
}

/* Find the sensor at 0x4A, else 0x4B: a 4 byte header read that completes (any content) means present. */
static int probe(void)
{
    static const uint8_t addrs[2] = { IMU_ADDR_A, IMU_ADDR_B };
    uint8_t hdr[4];

    for (uint32_t i = 0; i < 2U; i++) {
        if (HAL_I2C_Master_Receive(&hi2c, (uint16_t)(addrs[i] << 1), hdr, 4, IMU_HDR_TIMEOUT_MS) == HAL_OK) {
            addr7 = addrs[i];
            g_imu.addr = addrs[i];
            return 0;
        }
        g_imu.probe_fail++;
        g_imu.last_hal_error = HAL_I2C_GetError(&hi2c);
        if (g_imu.last_hal_error != HAL_I2C_ERROR_AF) {
            (void)bus_recover();            /* timeout / bus error: free the bus before the next try */
        }
    }
    return -1;
}

/*
 * Hardware reset: RST low for IMU_RST_LOW_MS, bus recovery while the sensor is held in reset (it cannot be
 * confused by the clock-out), release RST, wait for INT (advertisement after boot). 0 = INT seen.
 */
static int hw_reset(void)
{
    g_imu.hw_resets++;
    HAL_GPIO_WritePin(IMU_RST_PORT, IMU_RST_PIN, GPIO_PIN_RESET);
    sleep_ms(IMU_RST_LOW_MS);
    (void)bus_recover();
    (void)tx_semaphore_get(&imu_int_sem, TX_NO_WAIT);   /* forget edges from before the reset */
    HAL_GPIO_WritePin(IMU_RST_PORT, IMU_RST_PIN, GPIO_PIN_SET);
    sleep_ms(2U);                                       /* INT may still be low from the old session: let it release */
    return int_wait(IMU_BOOT_INT_MS) ? 0 : -1;
}

/* Hardware reset, probe, drain, product ID, enable features. 0 = running. */
static int imu_start(void)
{
    uint8_t req[2] = { SH2_PRODUCT_ID_REQ, 0 };
    uint32_t t0;

    cur_clear((g_imu.addr != 0U) ? IMU_STATE_ERROR : IMU_STATE_ABSENT);
    err_streak = 0;
    addr7 = 0;
    (void)hw_reset();
    if (probe() != 0) {
        return -1;
    }
    for (uint32_t i = 0; i < CH_COUNT; i++) {
        tx_seq[i] = 0;
    }
    set_state(IMU_STATE_INIT);

    /* power-up burst: advertisement, reset complete */
    reset_seen = reset_complete_seen = 0;
    drain(IMU_DRAIN_MS);
    if (!reset_seen || err_streak >= IMU_ERR_STREAK_MAX) {
        return -1;
    }

    /* product ID (also proves the control channel works) */
    product_seen = 0;
    t0 = uptime_ms();
    while (!product_seen && (uptime_ms() - t0) < IMU_PRODUCT_WAIT_MS && err_streak < IMU_ERR_STREAK_MAX) {
        uint32_t t1 = uptime_ms();

        (void)shtp_write(CH_CONTROL, req, sizeof(req));
        while (!product_seen && (uptime_ms() - t1) < IMU_PRODUCT_RESEND_MS && err_streak < IMU_ERR_STREAK_MAX) {
            (void)service(10U);
        }
    }
    if (!product_seen) {
        return -1;
    }

    if (enable_features() != 0) {
        return -1;
    }
    reset_seen = 0;
    g_imu.last_report_ms = uptime_ms();
    set_state(IMU_STATE_RUNNING);
    return 0;
}

/* INT-driven loop; returns when the sensor must be hardware-reset and re-initialized. */
static void imu_run(void)
{
    for (;;) {
        (void)service(IMU_INT_TIMEOUT_MS);
        if (err_streak >= IMU_ERR_STREAK_MAX) {
            return;
        }
        if (g_imu_debug_reset != 0U) {
            g_imu_debug_reset = 0;
            return;
        }
        if (reset_seen) {
            g_imu.resets++;
            cur.resets = g_imu.resets;
            drain(IMU_DRAIN_MS);                    /* let the advertisement / reset-complete burst pass */
            reset_seen = 0;
            if (enable_features() != 0) {
                return;
            }
            g_imu.last_report_ms = uptime_ms();
        }
        if ((uptime_ms() - g_imu.last_report_ms) >= IMU_SILENT_MS) {
            return;
        }
        cur.i2c_errors = g_imu.i2c_errors;
    }
}

void imu_get_snapshot(struct imu_snapshot *s)
{
    TX_INTERRUPT_SAVE_AREA

    TX_DISABLE
    *s = cur;
    s->resets = g_imu.resets;
    s->i2c_errors = g_imu.i2c_errors;
    TX_RESTORE
}

static void imu_thread_entry(ULONG arg)
{
    (void)arg;
    cur.state = IMU_STATE_ABSENT;
    for (;;) {
        g_imu.init_result = i2c_setup();
        if (g_imu.init_result == IMU_INIT_OK) {
            break;
        }
        sleep_ms(IMU_ABSENT_RETRY_MS);
    }

    rst_int_init();
    for (;;) {
        if (imu_start() == 0) {
            imu_run();
            g_imu.reinits++;                        /* lost the sensor: hardware reset and start over */
            cur_clear(IMU_STATE_ERROR);
        } else {
            if (g_imu.addr != 0U) {                 /* found before: count the retry, else still ABSENT */
                g_imu.reinits++;
                set_state(IMU_STATE_ERROR);
            } else {
                set_state(IMU_STATE_ABSENT);
            }
            sleep_ms(IMU_ABSENT_RETRY_MS);
        }
    }
}

void imu_create(void)
{
    if (tx_semaphore_create(&imu_int_sem, "imu_int", 0) != TX_SUCCESS) {
        Error_Handler();
    }
    if (tx_thread_create(&imu_thread, "imu", imu_thread_entry, 0,
                         imu_thread_stack, sizeof(imu_thread_stack),
                         IMU_THREAD_PRIORITY, IMU_THREAD_PRIORITY,
                         TX_NO_TIME_SLICE, TX_AUTO_START) != TX_SUCCESS) {
        Error_Handler();
    }
}
