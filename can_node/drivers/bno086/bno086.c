/*
 * BNO086 IMU driver (see bno086.h). Plain app code: node_api.h and the standard library only. It started as the
 * firmware's own IMU thread, tuned on a real sensor; the control flow below is that code, only the platform calls
 * changed (node_i2c_*, node_pin_*, node_sleep_ms, node_lock, one background task).
 *
 * Wiring: I2C on header J5 at 400 kHz, PIN_MISO = RST (output, idle high), PIN_MOSI = INT (input with pull-up, low =
 * data waiting; the sensor keeps INT low until its FIFO is empty, so polling the level loses nothing).
 *
 * SHTP / SH-2: packets are a 4 byte header (length LE16, bit 15 = continuation; channel; sequence) plus cargo.
 * The sensor is read the SparkFun / Adafruit way: read a 4 byte header, if the length is 0 nothing is pending,
 * else read the cargo in chunks of IMU_RD_MAX bytes (each read returns a fresh 4 byte header first, which is
 * discarded). Only the first IMU_PKT_MAX cargo bytes are kept, the rest is read and thrown away (advertisement
 * packets on channel 0 are about 280 bytes). Continuation packets are discarded (no input report is that big).
 *
 * The task writes `cur` between node_lock() and node_unlock(); bno086_get_snapshot() copies it the same way.
 */
#include "bno086.h"

#define IMU_I2C_HZ              400000U
#define IMU_ADDR_A              0x4AU
#define IMU_ADDR_B              0x4BU
#define PIN_RST                 PIN_MISO
#define PIN_INT                 PIN_MOSI
#define IMU_PKT_MAX             128U    /* cargo bytes kept per packet */
#define IMU_RD_MAX              132U    /* bytes per I2C read, header included */
#define IMU_HDR_GAP_MS          2U      /* delay between the 4 byte header read and the full read (see read_packet) */
#define IMU_RST_LOW_MS          10U     /* RST low time (CEVA minimum is 10 ns) */
#define IMU_BOOT_INT_MS         600U    /* max wait for INT after RST release (boot is about 90..200 ms) */
#define IMU_INT_TIMEOUT_MS      30U     /* safety-net wake-up when no INT edge arrives */
#define IMU_DRAIN_QUIET_MS      120U    /* drain ends after this long without INT */
#define IMU_WR_TRIES            10U
#define IMU_MAX_PKTS_PER_POLL   8U
#define IMU_ABSENT_RETRY_MS     500U
#define IMU_DRAIN_MS            1000U   /* max drain time after a reset */
#define IMU_PRODUCT_WAIT_MS     500U
#define IMU_PRODUCT_RESEND_MS   150U
#define IMU_SILENT_MS           1000U
#define IMU_ERR_STREAK_MAX      5U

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

struct imu_status g_imu;
volatile uint32_t g_imu_debug_reset;

static bool started;
static uint32_t report_interval_us;
static uint8_t  addr7;                      /* 0 until the sensor answered */
static uint8_t  tx_seq[CH_COUNT];
static uint8_t  pkt[IMU_PKT_MAX];
static uint8_t  rdbuf[IMU_RD_MAX];
static uint32_t err_streak;
static uint32_t reset_seen;                 /* set by the packet handler: reset-complete / advertisement */
static uint32_t product_seen;
static struct imu_snapshot cur;             /* written by the task between node_lock() and node_unlock() */

/* ---- INT ---- */

static int int_asserted(void)
{
    return !node_pin_read(PIN_INT);
}

/* Wait up to ms for the sensor to assert INT. 1 = INT is low (data pending). */
static int int_wait(uint32_t ms)
{
    if (int_asserted()) {
        return 1;
    }
    if (node_pin_wait(PIN_INT, false, ms)) {
        return 1;
    }
    g_imu.int_timeouts++;
    return int_asserted();
}

/* A transfer failed. "No answer" is counted separately (returns 0); anything else is an error (returns 1). The
   firmware has already reset the bus after an error. */
static int i2c_failed(void)
{
    enum node_i2c_error e = node_i2c_last_error();

    if (e == NODE_I2C_NO_ANSWER) {          /* sensor busy: normal */
        g_imu.nacks++;
        return 0;
    }
    g_imu.last_i2c_error = (uint32_t)e;
    if (addr7 != 0U) {
        g_imu.i2c_errors++;
    }
    err_streak++;
    return 1;
}

static uint32_t le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void put_le32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16);
    p[3] = (uint8_t)(v >> 24);
}

/* ---- SHTP transport ---- */

/* Send one SHTP packet on a channel. 0 = ok. */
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
        if (node_i2c_write(addr7, buf, len)) {
            err_streak = 0;
            return 0;
        }
        (void)i2c_failed();
        node_sleep_ms(5U);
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
    int16_t v[4];
    uint32_t acc = (uint32_t)r[2] & 3U;
    uint32_t heading = 0;

    switch (id) {
    case SH2_ACCELEROMETER:
        for (uint32_t k = 0; k < 3U; k++) {
            v[k] = conv_accel(get_i16(&r[4U + 2U * k]));
        }
        node_lock();
        for (uint32_t k = 0; k < 3U; k++) {
            cur.accel[k] = v[k];
        }
        cur.accel_acc = acc;
        cur.accel_count++;
        g_imu.accel_count++;
        node_unlock();
        break;
    case SH2_LINEAR_ACCEL:
        for (uint32_t k = 0; k < 3U; k++) {
            v[k] = conv_accel(get_i16(&r[4U + 2U * k]));
        }
        node_lock();
        for (uint32_t k = 0; k < 3U; k++) {
            cur.lin[k] = v[k];
        }
        cur.lin_acc = acc;
        cur.lin_count++;
        g_imu.lin_count++;
        node_unlock();
        break;
    case SH2_GYROSCOPE:
        for (uint32_t k = 0; k < 3U; k++) {
            v[k] = conv_gyro(get_i16(&r[4U + 2U * k]));
        }
        node_lock();
        for (uint32_t k = 0; k < 3U; k++) {
            cur.gyro[k] = v[k];
        }
        cur.gyro_acc = acc;
        cur.gyro_count++;
        g_imu.gyro_count++;
        node_unlock();
        break;
    case SH2_ROTATION_VECTOR:
        for (uint32_t k = 0; k < 4U; k++) {
            v[k] = get_i16(&r[4U + 2U * k]);        /* i, j, k, real (Q14) */
        }
        heading = conv_heading(get_i16(&r[12]));    /* accuracy estimate Q12 rad */
        node_lock();
        for (uint32_t k = 0; k < 4U; k++) {
            cur.quat[k] = v[k];
        }
        cur.quat_acc = acc;
        cur.heading_acc_x100 = heading;
        cur.quat_count++;
        g_imu.quat_count++;
        node_unlock();
        break;
    default:
        return;
    }
    g_imu.last_report_ms = node_millis();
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
        }
        break;
    case CH_CONTROL:
        if (p[0] == SH2_COMMAND_RESP && n >= 3U && (p[2] & 0x7FU) == 4U) {   /* initialization complete */
            reset_seen = 1;
        }
        if (p[0] == SH2_PRODUCT_ID_RESP && n >= 12U) {
            g_imu.sw_major = p[2];
            g_imu.sw_minor = p[3];
            g_imu.part_number = le32(&p[4]);
            g_imu.sw_build = le32(&p[8]);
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

/*
 * Read at most one SHTP packet: a 4 byte header-only read (does not consume the packet), then the whole packet in
 * reads of up to IMU_RD_MAX bytes: the first starts at the packet header, each later one begins with a fresh 4 byte
 * (continuation) header followed by the next cargo. Only IMU_PKT_MAX cargo bytes are kept.
 * 1 = packet handled, 0 = nothing pending (or sensor busy / NACK), -1 = I2C error.
 */
static int read_packet(void)
{
    uint8_t hdr[4];
    uint32_t len, channel, cont, left, stored = 0, reads = 0;

    if (!node_i2c_read(addr7, hdr, 4)) {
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

    node_sleep_ms(IMU_HDR_GAP_MS);              /* the sensor needs a moment after the header peek: an immediate
                                                   full read returns all zeros (verified on hardware) */
    left = len - 4U;
    while (reads == 0U || left > 0U) {
        /* first read: whole packet from its header; later reads: 4 byte continuation header + next cargo */
        uint32_t n = (reads == 0U) ? len : (left + 4U);
        uint32_t take;

        if (n > IMU_RD_MAX) {
            n = IMU_RD_MAX;
        }
        if (!node_i2c_read(addr7, rdbuf, n)) {
            return i2c_failed() ? -1 : 0;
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
    g_imu.packets++;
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
            node_sleep_ms(1U);                     /* INT low but nothing readable (NACK / empty): do not spin */
            break;
        }
        n++;
    }
    return n;
}

/* Process packets after a reset until INT has been quiet for IMU_DRAIN_QUIET_MS (or ms in total). */
static void drain(uint32_t ms)
{
    uint32_t t0 = node_millis();
    uint32_t last = t0;

    while ((uint32_t)(node_millis() - t0) < ms && (uint32_t)(node_millis() - last) < IMU_DRAIN_QUIET_MS &&
           err_streak < IMU_ERR_STREAK_MAX) {
        if (service(10U) > 0U) {
            last = node_millis();
        }
    }
}

/* ---- sensor start-up ---- */

static int set_feature(uint32_t id)
{
    uint8_t m[17] = {0};

    m[0] = SH2_SET_FEATURE;
    m[1] = (uint8_t)id;
    put_le32(&m[5], report_interval_us);
    return shtp_write(CH_CONTROL, m, sizeof(m));
}

static int enable_features(void)
{
    return (set_feature(SH2_ACCELEROMETER) == 0 && set_feature(SH2_GYROSCOPE) == 0 &&
            set_feature(SH2_LINEAR_ACCEL) == 0 && set_feature(SH2_ROTATION_VECTOR) == 0) ? 0 : -1;
}

static void cur_clear(uint32_t state)
{
    node_lock();
    cur = (struct imu_snapshot){0};
    cur.state = state;
    g_imu.state = state;
    node_unlock();
}

static void set_state(uint32_t state)
{
    node_lock();
    cur.state = state;
    g_imu.state = state;
    node_unlock();
}

/* Find the sensor at 0x4A, else 0x4B: a 4 byte header read that completes (any content) means present. */
static int probe(void)
{
    static const uint8_t addrs[2] = { IMU_ADDR_A, IMU_ADDR_B };
    uint8_t hdr[4];

    for (uint32_t i = 0; i < 2U; i++) {
        if (node_i2c_read(addrs[i], hdr, 4)) {
            addr7 = addrs[i];
            g_imu.addr = addrs[i];
            return 0;
        }
        g_imu.probe_fail++;                 /* after a timeout or bus error the firmware has freed the bus */
        g_imu.last_i2c_error = (uint32_t)node_i2c_last_error();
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
    node_pin_write(PIN_RST, false);
    node_sleep_ms(IMU_RST_LOW_MS);
    (void)node_i2c_begin(IMU_I2C_HZ);       /* resets and frees the bus */
    node_pin_write(PIN_RST, true);
    node_sleep_ms(2U);                      /* INT may still be low from the old session: let it release */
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
    reset_seen = 0;
    drain(IMU_DRAIN_MS);
    if (!reset_seen || err_streak >= IMU_ERR_STREAK_MAX) {
        return -1;
    }

    /* product ID (also proves the control channel works) */
    product_seen = 0;
    t0 = node_millis();
    while (!product_seen && (uint32_t)(node_millis() - t0) < IMU_PRODUCT_WAIT_MS && err_streak < IMU_ERR_STREAK_MAX) {
        uint32_t t1 = node_millis();

        (void)shtp_write(CH_CONTROL, req, sizeof(req));
        while (!product_seen && (uint32_t)(node_millis() - t1) < IMU_PRODUCT_RESEND_MS &&
               err_streak < IMU_ERR_STREAK_MAX) {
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
    g_imu.last_report_ms = node_millis();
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
            g_imu.last_report_ms = node_millis();
        }
        if ((uint32_t)(node_millis() - g_imu.last_report_ms) >= IMU_SILENT_MS) {
            return;
        }
        cur.i2c_errors = g_imu.i2c_errors;
    }
}

static void imu_task(void)
{
    cur.state = IMU_STATE_ABSENT;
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
            node_sleep_ms(IMU_ABSENT_RETRY_MS);
        }
    }
}

/* ---- API ---- */

bool bno086_begin(uint32_t rate_hz)
{
    if (rate_hz < 1U || rate_hz > 100U) {
        node_log("bno086_begin: rate_hz must be 1..100");
        return false;
    }
    if (started) {
        node_log("bno086_begin: already started");
        return false;
    }
    report_interval_us = 1000000UL / rate_hz;
    node_i2c_log_errors(false);                     /* the sensor does not answer while it is busy: not an error */
    if (!node_i2c_begin(IMU_I2C_HZ)) {
        return false;
    }
    /* The pin cannot be written before it is an output, so RST drops low for a moment here. That is harmless: the
       task hardware-resets the sensor first thing anyway. */
    if (!node_pin_mode(PIN_RST, NODE_OUTPUT)) {
        return false;
    }
    node_pin_write(PIN_RST, true);
    if (!node_pin_mode(PIN_INT, NODE_INPUT_PULLUP)) {
        return false;
    }
    if (!node_task_start("imu", imu_task)) {
        return false;
    }
    started = true;
    return true;
}

void bno086_get_snapshot(struct imu_snapshot *s)
{
    node_lock();
    *s = cur;
    s->resets = g_imu.resets;
    s->i2c_errors = g_imu.i2c_errors;
    node_unlock();
}

bool bno086_read(struct bno086_data *out)
{
    struct imu_snapshot s;

    bno086_get_snapshot(&s);
    if (s.state != IMU_STATE_RUNNING || s.accel_count == 0U) {
        return false;
    }
    for (uint32_t i = 0; i < 3U; i++) {
        out->accel[i] = (float)s.accel[i] * 0.01f;
        out->linear_accel[i] = (float)s.lin[i] * 0.01f;
        out->gyro[i] = (float)s.gyro[i] * 0.1f;
    }
    return true;
}
