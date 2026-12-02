/*
 * PC simulator for CAN node apps. Linked with an app, node_common.c and the app's optional sim_inputs.c.
 * Implements the node API with virtual time: the app runs as fast as the PC allows, and time only moves by the loop
 * period and node_sleep_ms() (plus 1 ms per 1000 node_millis() / node_pin_read() calls, so busy-wait loops end).
 * The rules follow the board firmware (harness/Src/node_board.c): channel gap, pin ownership, I2C/SPI needs IMU off.
 */
#define _POSIX_C_SOURCE 200809L

#include <math.h>
#include <signal.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "node_port.h"
#include "sim.h"
#include "can_proto.h"
#include "gps.h"
#include "imu.h"

#if !defined(CAN_NODE_ID) || !defined(CAN_NODE_GPS) || !defined(CAN_NODE_IMU) || !defined(APP_LOOP_MS)
#error "build the simulator with ./node sim (it passes CAN_NODE_ID, CAN_NODE_GPS, CAN_NODE_IMU, APP_LOOP_MS)"
#endif
#ifndef IMU_RATE_HZ
#define IMU_RATE_HZ 50
#endif
#ifndef APP_NAME
#define APP_NAME "app"
#endif

#define HANG_SECONDS        5U          /* real time without a loop finishing */
#define RX_QUEUE_LEN        16U
#define BUSY_CALLS_PER_MS   1000U
#define FRAME_BITS          130.0       /* classic CAN, 8 data bytes, with stuffing bits */
#define BUS_BITRATE         500000.0
#define BUS_LOAD_HINT_PCT   20.0
#define I2C_NACK_LOG_MS     1000U
#define COUNTER_STALE_US    2000000.0
#define COUNTER_EDGE_CAP    1000        /* edges handled per simulated ms */

static const char *const pin_names[NODE_PIN_COUNT] = {
    "PIN_SCK", "PIN_MISO", "PIN_MOSI", "PIN_CS0", "PIN_CS1", "PIN_CS2"
};

/* ---- printing ---- */

static uint32_t now_ms;                 /* virtual time */
static uint32_t end_ms;

static void say(const char *tag, const char *fmt, ...) __attribute__((format(printf, 2, 3)));

static void say(const char *tag, const char *fmt, ...)
{
    va_list ap;

    printf("[%4u.%03u] %s  ", (unsigned)(now_ms / 1000U), (unsigned)(now_ms % 1000U), tag);
    va_start(ap, fmt);
    vprintf(fmt, ap);
    va_end(ap);
    putchar('\n');
}

void node_port_log_line(const char *line, size_t len)
{
    say("LOG", "%.*s", (int)len, line);
}

/* ---- the app and its calls ---- */

void __attribute__((weak)) user_on_can(const struct node_can_msg *msg)
{
    (void)msg;
}

static volatile const char *user_call = "user_setup";      /* what is running, for the hang message */
static uint32_t user_call_start_ms;
static bool in_user, slow_warned;
static uint32_t sim_loops;

static void enter_user(const char *name)
{
    user_call = name;
    in_user = true;
    user_call_start_ms = now_ms;
    slow_warned = false;
    alarm(HANG_SECONDS);
}

static void leave_user(void)
{
    in_user = false;
}

static void hang_handler(int sig)
{
    static const char tail[] = "() never returned: is there an endless loop?\n";
    (void)sig;
    const char *name = (const char *)user_call;
    if (write(STDOUT_FILENO, name, strlen(name)) < 0 || write(STDOUT_FILENO, tail, sizeof(tail) - 1U) < 0) {
        /* nothing more to do */
    }
    _exit(2);
}

/* ---- CAN ---- */

/* One slot per CAN type, like the board's can_if.c: 1..9 telemetry, 0xA..0xF the app's channels 0..5. */
#define SLOTS               (CAN_DATA_USER_LAST + 1U)
#define TELEMETRY_GAP_MS    5U

struct slot {
    bool     pending;                   /* a value waits for the gap to end */
    bool     ever_sent;
    uint32_t last_ms;
    uint8_t  data[8];
    char     layout;                    /* app channels: how the app packed it */
    uint32_t frames;
};

static struct slot slots[SLOTS];
static bool emitted_this_ms;
static uint32_t emitted_ms;

static const char *const telemetry_names[CAN_DATA_USER_FIRST] = {
    "HB", "GPS_POS", "GPS_VEL", "GPS_STAT", "GPS_TIME", "IMU_ACCEL", "IMU_LINACC", "IMU_GYRO", "IMU_QUAT", "IMU_STAT"
};
static const char *const imu_states[4] = { "absent", "init", "running", "error" };

static uint32_t get_u16(const uint8_t *d, uint32_t index)
{
    return (uint32_t)(uint16_t)node_get_i16(d, index);
}

/* The values of a telemetry frame as the receiver decodes them (layouts: common/Inc/can_proto.h). */
static void decode_telemetry(uint32_t type, const uint8_t *d, char *out, size_t size)
{
    switch (type) {
    case CAN_DATA_GPS_POS:
        snprintf(out, size, "lat %.7f  lon %.7f", node_get_i32(d, 0) / 1e7, node_get_i32(d, 1) / 1e7);
        break;
    case CAN_DATA_GPS_VEL:
        snprintf(out, size, "alt %.2f m  speed %.2f m/s  course %.2f deg", node_get_i32(d, 0) / 100.0,
                 get_u16(d, 2) / 100.0, get_u16(d, 3) / 100.0);
        break;
    case CAN_DATA_GPS_STAT:
        snprintf(out, size, "fix %u  quality %u  sats %u  hdop %.2f  fix age %s%u ms", d[0] & 1U, (d[0] >> 1) & 7U,
                 d[1], get_u16(d, 1) / 100.0, (can_proto_get_u32le(&d[4]) == CAN_GPS_FIX_AGE_NEVER) ? "never " : "",
                 (unsigned)can_proto_get_u32le(&d[4]));
        break;
    case CAN_DATA_GPS_TIME: {
        uint32_t ms = can_proto_get_u32le(d);

        snprintf(out, size, "%02u:%02u:%02u.%03u UTC  date %u.%u.%02u", (unsigned)(ms / 3600000U),
                 (unsigned)(ms / 60000U % 60U), (unsigned)(ms / 1000U % 60U), (unsigned)(ms % 1000U), d[4], d[5], d[6]);
        break;
    }
    case CAN_DATA_IMU_ACCEL:
    case CAN_DATA_IMU_LINACC:
    case CAN_DATA_IMU_GYRO: {
        double unit = (type == CAN_DATA_IMU_GYRO) ? 0.1 : 0.01;     /* deg/s or m/s^2 per count */

        snprintf(out, size, "x %.2f  y %.2f  z %.2f  accuracy %u  count %u", node_get_i16(d, 0) * unit,
                 node_get_i16(d, 1) * unit, node_get_i16(d, 2) * unit, d[6], d[7]);
        break;
    }
    case CAN_DATA_IMU_QUAT:
        snprintf(out, size, "i %.4f  j %.4f  k %.4f  real %.4f", node_get_i16(d, 0) / 16384.0,
                 node_get_i16(d, 1) / 16384.0, node_get_i16(d, 2) / 16384.0, node_get_i16(d, 3) / 16384.0);
        break;
    default:                            /* CAN_DATA_IMU_STAT */
        snprintf(out, size, "%s  quat accuracy %u  heading accuracy %.2f deg  resets %u  i2c errors %u  rate %u Hz",
                 imu_states[d[0] & 3U], d[1], get_u16(d, 1) / 100.0, d[4], d[5], d[6]);
        break;
    }
}

static void print_frame(uint32_t type)
{
    const struct slot *sl = &slots[type];
    char vals[120];
    char hex[40];
    char name[16];
    const char *layout = "raw";

    vals[0] = '\0';
    if (type < CAN_DATA_USER_FIRST) {
        snprintf(name, sizeof(name), "%s", telemetry_names[type]);
        decode_telemetry(type, sl->data, vals, sizeof(vals));
    } else {
        snprintf(name, sizeof(name), "ch%u", (unsigned)(type - CAN_DATA_USER_FIRST));
        if (sl->layout == 'f') {
            layout = "f32";
            snprintf(vals, sizeof(vals), "%.3f  %.3f", node_get_f32(sl->data, 0), node_get_f32(sl->data, 1));
        } else if (sl->layout == 'i') {
            layout = "i32";
            snprintf(vals, sizeof(vals), "%d  %d", (int)node_get_i32(sl->data, 0), (int)node_get_i32(sl->data, 1));
        } else if (sl->layout == 'h') {
            layout = "i16";
            snprintf(vals, sizeof(vals), "%d  %d  %d  %d", node_get_i16(sl->data, 0), node_get_i16(sl->data, 1),
                     node_get_i16(sl->data, 2), node_get_i16(sl->data, 3));
        }
    }
    for (size_t i = 0; i < 8U; i++) {
        snprintf(&hex[i * 3U], sizeof(hex) - i * 3U, "%02X%s", sl->data[i], (i < 7U) ? " " : "");
    }
    if (type < CAN_DATA_USER_FIRST) {
        say("CAN", "id=0x%03X %-10s %s (%s)", (unsigned)can_data_id(type, CAN_NODE_ID), name, vals, hex);
    } else {
        say("CAN", "id=0x%03X %-3s  %s  %-24s (%s)", (unsigned)can_data_id(type, CAN_NODE_ID), name, layout, vals, hex);
    }
}

/* One pass of the CAN thread: at most one frame per ms, the lowest type first; a type waits for its gap. */
static void can_pass(void)
{
    if (emitted_this_ms && emitted_ms == now_ms) {
        return;
    }
    for (uint32_t t = CAN_DATA_GPS_POS; t < SLOTS; t++) {
        struct slot *sl = &slots[t];
        uint32_t gap = (t < CAN_DATA_USER_FIRST) ? TELEMETRY_GAP_MS : NODE_CAN_MIN_GAP_MS;

        if (sl->pending && (!sl->ever_sent || now_ms - sl->last_ms >= gap)) {
            sl->pending = false;
            sl->ever_sent = true;
            sl->last_ms = now_ms;
            sl->frames++;
            print_frame(t);
            emitted_this_ms = true;
            emitted_ms = now_ms;
            return;
        }
    }
}

static void put_slot(uint32_t type, const uint8_t data[8], char layout)
{
    struct slot *sl = &slots[type];

    memcpy(sl->data, data, 8);          /* newest value wins */
    sl->layout = layout;
    sl->pending = true;
    can_pass();
}

void node_port_can_send(uint32_t channel, const uint8_t data[8], char layout)
{
    put_slot(CAN_DATA_USER_FIRST + channel, data, layout);
}

void node_port_telemetry_send(uint32_t type, const uint8_t data[8])
{
    put_slot(type, data, 'b');
}

/* receive */

static struct { uint8_t node; uint8_t channel; } listens[NODE_CAN_LISTEN_MAX];
static uint32_t listen_count;
static struct node_can_msg rx_queue[RX_QUEUE_LEN];
static uint32_t rx_head, rx_tail, rx_dropped;
static bool ignored_seen[16][NODE_CAN_CHANNELS];

bool node_can_listen(uint32_t from_node, uint32_t channel)
{
    if (from_node > 15U || channel >= NODE_CAN_CHANNELS) {
        node_log("node_can_listen: node must be 0..15 and channel 0..5");
        return false;
    }
    if (from_node == CAN_NODE_ID) {
        node_log("node_can_listen: node %u is this node: you cannot listen to yourself", (unsigned)from_node);
        return false;
    }
    for (uint32_t i = 0; i < listen_count; i++) {
        if (listens[i].node == from_node && listens[i].channel == channel) {
            return true;
        }
    }
    if (listen_count >= NODE_CAN_LISTEN_MAX) {
        node_log("node_can_listen: at most %u channels", (unsigned)NODE_CAN_LISTEN_MAX);
        return false;
    }
    listens[listen_count].node = (uint8_t)from_node;
    listens[listen_count].channel = (uint8_t)channel;
    listen_count++;
    return true;
}

void sim_can_inject(uint8_t from_node, uint8_t channel, const uint8_t data[8])
{
    bool wanted = false;

    for (uint32_t i = 0; i < listen_count; i++) {
        wanted = wanted || (listens[i].node == from_node && listens[i].channel == channel);
    }
    if (!wanted) {
        if (from_node < 16U && channel < NODE_CAN_CHANNELS && !ignored_seen[from_node][channel]) {
            ignored_seen[from_node][channel] = true;
            say("SIM", "message from node %u channel %u ignored: the app never called node_can_listen(%u, %u)",
                (unsigned)from_node, (unsigned)channel, (unsigned)from_node, (unsigned)channel);
        }
        return;
    }
    if (rx_head - rx_tail >= RX_QUEUE_LEN) {
        rx_dropped++;
        return;
    }
    struct node_can_msg *m = &rx_queue[rx_head % RX_QUEUE_LEN];
    m->from_node = from_node;
    m->channel = channel;
    memcpy(m->data, data, 8);
    rx_head++;
}

static void deliver_rx(void)
{
    static uint32_t drops_logged_ms;

    if (rx_dropped > 0U && (drops_logged_ms == 0U || now_ms - drops_logged_ms >= 1000U)) {
        node_log("CAN receive queue full: %u messages lost", (unsigned)rx_dropped);
        rx_dropped = 0U;
        drops_logged_ms = now_ms + 1U;
    }
    while (rx_tail != rx_head) {
        struct node_can_msg m = rx_queue[rx_tail % RX_QUEUE_LEN];
        rx_tail++;
        enter_user("user_on_can");
        user_on_can(&m);
        leave_user();
    }
}

uint32_t node_id(void)
{
    return CAN_NODE_ID;
}

/* ---- pins ---- */

enum pin_use { USE_NONE, USE_GPIO, USE_COUNTER, USE_SPI_CS, USE_SPI_BUS };

static struct {
    enum pin_use       use;
    enum node_pin_mode mode;
    bool               level;           /* output level */
    bool               warned;
} pins[NODE_PIN_COUNT];

static bool spi_ready, i2c_ready;

static bool pin_valid(enum node_pin pin)
{
    if ((unsigned)pin >= (unsigned)NODE_PIN_COUNT) {
        node_log("pin %d does not exist (use PIN_SCK .. PIN_CS2)", (int)pin);
        return false;
    }
    return true;
}

/* The GPS driver owns CS0/CS1 and the IMU driver MISO/MOSI. Logs and returns true if the pin is taken. */
static bool driver_owns(enum node_pin pin)
{
    const char *who = NULL, *opt = NULL;

    if ((pin == PIN_CS0 || pin == PIN_CS1) && CAN_NODE_GPS) {
        who = "GPS";
        opt = "APP_USE_GPS";
    } else if ((pin == PIN_MISO || pin == PIN_MOSI) && CAN_NODE_IMU) {
        who = "IMU";
        opt = "APP_USE_IMU";
    }
    if (who != NULL) {
        node_log("%s is used by the %s driver: set %s OFF in app.cmake", pin_names[pin], who, opt);
    }
    return who != NULL;
}

/* Log a pin problem once per pin: these calls are usually in a loop. */
static void warn_once(enum node_pin pin, const char *what, const char *fix)
{
    if (!pins[pin].warned) {
        pins[pin].warned = true;
        node_log("%s: %s %s", pin_names[pin], what, fix);
    }
}

static void print_pin(enum node_pin pin)
{
    say("PIN", "%s = %s", pin_names[pin], pins[pin].level ? "high" : "low");
}

enum node_pin_mode sim_pin_mode(enum node_pin pin)
{
    return ((unsigned)pin < (unsigned)NODE_PIN_COUNT) ? pins[pin].mode : NODE_INPUT;
}

bool __attribute__((weak)) sim_pin(enum node_pin pin, uint32_t ms)
{
    (void)ms;
    return sim_pin_mode(pin) == NODE_INPUT_PULLUP;
}

float __attribute__((weak)) sim_pulse_hz(enum node_pin pin, uint32_t ms)
{
    (void)pin;
    (void)ms;
    return 0.0f;
}

bool __attribute__((weak)) sim_i2c(uint8_t addr, const uint8_t *tx, size_t ntx, uint8_t *rx, size_t nrx)
{
    (void)addr; (void)tx; (void)ntx; (void)rx; (void)nrx;
    return false;
}

bool __attribute__((weak)) sim_spi(enum node_pin cs, const uint8_t *tx, uint8_t *rx, size_t len)
{
    (void)cs; (void)tx; (void)rx; (void)len;
    return false;
}

void __attribute__((weak)) sim_every_ms(uint32_t ms)
{
    (void)ms;
}

/* Does a pin in a busy loop make time pass? Every 1000 calls cost 1 ms. */
static void advance(uint32_t ms);
static void busy_call(void)
{
    static uint32_t calls;

    if (++calls >= BUSY_CALLS_PER_MS) {
        calls = 0U;
        advance(1U);
    }
}

bool node_pin_mode(enum node_pin pin, enum node_pin_mode mode)
{
    if (!pin_valid(pin) || driver_owns(pin)) {
        return false;
    }
    if (pins[pin].use == USE_COUNTER || pins[pin].use == USE_SPI_CS || pins[pin].use == USE_SPI_BUS) {
        node_log("%s is already used by a %s", pin_names[pin],
                 (pins[pin].use == USE_COUNTER) ? "pulse counter" : "SPI bus");
        return false;
    }
    bool was_output = pins[pin].use == USE_GPIO && pins[pin].mode == NODE_OUTPUT;
    pins[pin].use = USE_GPIO;
    pins[pin].mode = mode;
    if (mode == NODE_OUTPUT && !was_output) {
        pins[pin].level = false;
        print_pin(pin);
    }
    return true;
}

void node_pin_write(enum node_pin pin, bool high)
{
    if (!pin_valid(pin)) {
        return;
    }
    if (driver_owns(pin)) {
        return;
    }
    if (pins[pin].use != USE_GPIO || pins[pin].mode != NODE_OUTPUT) {
        warn_once(pin, "node_pin_write() has no effect:", "call node_pin_mode(pin, NODE_OUTPUT) first");
        return;
    }
    if (pins[pin].level != high) {
        pins[pin].level = high;
        print_pin(pin);
    }
}

bool node_pin_read(enum node_pin pin)
{
    busy_call();
    if (!pin_valid(pin)) {
        return false;
    }
    if (driver_owns(pin)) {
        return false;
    }
    if (pins[pin].use == USE_NONE) {
        warn_once(pin, "node_pin_read() gives false:", "call node_pin_mode() first");
        return false;
    }
    if (pins[pin].use == USE_GPIO && pins[pin].mode == NODE_OUTPUT) {
        return pins[pin].level;
    }
    if (pins[pin].use == USE_SPI_CS) {
        return true;
    }
    return sim_pin(pin, now_ms);
}

/* ---- pulse counter ---- */

struct counter {
    bool     active;
    uint32_t min_gap_us;
    uint32_t count;
    uint32_t ref_count;                 /* count at the previous node_counter_hz() call */
    double   phase, last_edge_us, ref_edge_us, last_hz;
};

static struct counter counters[NODE_PIN_COUNT];

bool node_counter_begin(enum node_pin pin, uint32_t min_gap_us)
{
    if (!pin_valid(pin) || driver_owns(pin)) {
        return false;
    }
    if (pins[pin].use == USE_COUNTER || pins[pin].use == USE_SPI_CS || pins[pin].use == USE_SPI_BUS) {
        node_log("%s is already used by a %s", pin_names[pin],
                 (pins[pin].use == USE_COUNTER) ? "pulse counter" : "SPI bus");
        return false;
    }
    pins[pin].use = USE_COUNTER;
    pins[pin].mode = NODE_INPUT_PULLUP;
    memset(&counters[pin], 0, sizeof(counters[pin]));
    counters[pin].active = true;
    counters[pin].min_gap_us = min_gap_us;
    return true;
}

/* The pulse frequency is integrated into a phase: one edge each time it passes 1, so a slowly rising rate works. */
static void counter_tick(enum node_pin pin)
{
    double now_us = (double)now_ms * 1000.0;
    double hz = (double)sim_pulse_hz(pin, now_ms);
    struct counter *c = &counters[pin];

    if (!(hz > 0.0)) {
        return;
    }
    c->phase += hz / 1000.0;
    for (int i = 0; i < COUNTER_EDGE_CAP && c->phase >= 1.0; i++) {
        double t = now_us - (c->phase - 1.0) / hz * 1e6;     /* when it crossed, within this millisecond */

        c->phase -= 1.0;
        if (c->count > 0U && t - c->last_edge_us < (double)c->min_gap_us) {
            continue;                   /* too close to the last edge: ignored, like the board */
        }
        c->count++;
        c->last_edge_us = t;
        if (c->count == 1U) {
            c->ref_edge_us = t;
            c->ref_count = 1U;
        }
    }
}

static bool counter_ready(enum node_pin pin)
{
    if (!pin_valid(pin)) {
        return false;
    }
    if (!counters[pin].active) {
        warn_once(pin, "no pulse counter:", "call node_counter_begin() first");
        return false;
    }
    return true;
}

uint32_t node_counter_read(enum node_pin pin)
{
    busy_call();
    return counter_ready(pin) ? counters[pin].count : 0U;
}

/* Edges since the last call divided by the time between their last edges; falls off like the board after a stop. */
float node_counter_hz(enum node_pin pin)
{
    busy_call();
    if (!counter_ready(pin)) {
        return 0.0f;
    }
    struct counter *c = &counters[pin];
    double now_us = (double)now_ms * 1000.0;
    double n = (double)(c->count - c->ref_count);

    if (c->count == 0U) {
        return 0.0f;
    }
    if (n > 0.0 && c->last_edge_us > c->ref_edge_us) {
        c->last_hz = n * 1e6 / (c->last_edge_us - c->ref_edge_us);
        c->ref_edge_us = c->last_edge_us;
        c->ref_count = c->count;
    }
    double since_us = now_us - c->last_edge_us;
    if (since_us > COUNTER_STALE_US) {
        c->last_hz = 0.0;
    } else if (since_us > 0.0 && c->last_hz > 1e6 / since_us) {
        return (float)(1e6 / since_us);
    }
    return (float)c->last_hz;
}

/* ---- I2C ---- */

bool node_i2c_begin(void)
{
    if (CAN_NODE_IMU) {
        node_log("I2C needs the IMU driver off: set APP_USE_IMU OFF in app.cmake");
        return false;
    }
    i2c_ready = true;
    return true;
}

static bool i2c_do(uint8_t addr, const uint8_t *tx, size_t ntx, uint8_t *rx, size_t nrx)
{
    static uint32_t warned_ms;
    static bool warned_not_begun;

    if (!i2c_ready) {
        if (!warned_not_begun) {
            warned_not_begun = true;
            node_log("I2C: call node_i2c_begin() first");
        }
        return false;
    }
    if ((ntx > 0U && tx == NULL) || (nrx > 0U && rx == NULL) || addr > 0x7FU) {
        node_log("I2C: bad arguments (address 0x%02X, %u bytes out, %u in)", addr, (unsigned)ntx, (unsigned)nrx);
        return false;
    }
    if (nrx > 0U) {
        memset(rx, 0, nrx);
    }
    if (!sim_i2c(addr, tx, ntx, rx, nrx)) {
        if (warned_ms == 0U || now_ms - warned_ms >= I2C_NACK_LOG_MS) {
            warned_ms = now_ms + 1U;
            node_log("I2C: no answer from address 0x%02X", addr);
        }
        return false;
    }
    return true;
}

bool node_i2c_write(uint8_t addr, const uint8_t *data, size_t len)
{
    return i2c_do(addr, data, len, NULL, 0U);
}

bool node_i2c_read(uint8_t addr, uint8_t *data, size_t len)
{
    return i2c_do(addr, NULL, 0U, data, len);
}

bool node_i2c_write_reg(uint8_t addr, uint8_t reg, uint8_t value)
{
    const uint8_t tx[2] = { reg, value };

    return i2c_do(addr, tx, sizeof(tx), NULL, 0U);
}

bool node_i2c_read_regs(uint8_t addr, uint8_t first_reg, uint8_t *data, size_t len)
{
    return i2c_do(addr, &first_reg, 1U, data, len);
}

/* ---- SPI ---- */

bool node_spi_begin(enum node_pin cs)
{
    if (CAN_NODE_IMU) {
        node_log("SPI needs PIN_MISO and PIN_MOSI: set APP_USE_IMU OFF in app.cmake");
        return false;
    }
    if (!pin_valid(cs) || driver_owns(cs)) {
        return false;
    }
    if (cs == PIN_SCK || cs == PIN_MISO || cs == PIN_MOSI) {
        node_log("%s is an SPI data pin: use PIN_CS0, PIN_CS1 or PIN_CS2 as chip select", pin_names[cs]);
        return false;
    }
    if (pins[cs].use == USE_SPI_CS) {
        return true;
    }
    if (pins[cs].use != USE_NONE && pins[cs].use != USE_GPIO) {
        node_log("%s is already used by a pulse counter", pin_names[cs]);
        return false;
    }
    for (enum node_pin p = PIN_SCK; p <= PIN_MOSI; p++) {
        if (pins[p].use != USE_NONE && pins[p].use != USE_SPI_BUS) {
            node_log("%s is already used: SPI needs it", pin_names[p]);
            return false;
        }
        pins[p].use = USE_SPI_BUS;
    }
    pins[cs].use = USE_SPI_CS;
    pins[cs].mode = NODE_OUTPUT;
    pins[cs].level = true;              /* chip select idles high */
    spi_ready = true;
    print_pin(cs);
    return true;
}

bool node_spi_transfer(enum node_pin cs, const uint8_t *tx, uint8_t *rx, size_t len)
{
    static bool warned_no_chip[NODE_PIN_COUNT];
    uint8_t *tx_copy, *rx_copy;
    bool answered;

    if (!pin_valid(cs)) {
        return false;
    }
    if (!spi_ready || pins[cs].use != USE_SPI_CS) {
        warn_once(cs, "node_spi_transfer failed:", "call node_spi_begin() for this chip select first");
        return false;
    }
    if (len == 0U) {
        return true;
    }
    tx_copy = calloc(len, 1U);
    rx_copy = calloc(len, 1U);
    if (tx_copy == NULL || rx_copy == NULL) {
        free(tx_copy);
        free(rx_copy);
        return false;
    }
    if (tx != NULL) {
        memcpy(tx_copy, tx, len);
    }
    answered = sim_spi(cs, tx_copy, rx_copy, len);
    if (!answered) {
        memset(rx_copy, 0xFF, len);     /* nothing drives MISO */
        if (!warned_no_chip[cs]) {
            warned_no_chip[cs] = true;
            say("SIM", "no simulated chip on %s: reads give 0xFF (define sim_spi() in sim_inputs.c)", pin_names[cs]);
        }
    }
    if (rx != NULL) {
        memcpy(rx, rx_copy, len);
    }
    free(tx_copy);
    free(rx_copy);
    return true;
}

/* ---- GPS and IMU ---- */

#define SIM_PI           3.14159265358979323846
#define CIRCLE_RADIUS_M  100.0
#define CIRCLE_SPEED_MPS 5.0
#define GPS_LAT0_DEG     40.0
#define GPS_LON0_DEG     -86.0

bool __attribute__((weak)) sim_gps(uint32_t ms, struct node_gps *out)
{
    double theta = CIRCLE_SPEED_MPS / CIRCLE_RADIUS_M * (double)ms / 1000.0;    /* radians travelled */
    double east_m = CIRCLE_RADIUS_M * sin(theta);
    double north_m = CIRCLE_RADIUS_M * (1.0 - cos(theta));

    if (ms < 2000U) {
        return false;                   /* no fix yet */
    }
    out->lat_deg = GPS_LAT0_DEG + north_m / 111320.0;
    out->lon_deg = GPS_LON0_DEG + east_m / (111320.0 * cos(GPS_LAT0_DEG * SIM_PI / 180.0));
    out->altitude_m = 180.0f;
    out->speed_mps = (float)CIRCLE_SPEED_MPS;
    out->course_deg = (float)fmod(90.0 - theta * 180.0 / SIM_PI + 3600.0 * 1000.0, 360.0);
    out->satellites = 9U;
    return true;
}

bool __attribute__((weak)) sim_imu(uint32_t ms, struct node_imu *out)
{
    double t = (double)ms / 1000.0;
    double centripetal = CIRCLE_SPEED_MPS * CIRCLE_SPEED_MPS / CIRCLE_RADIUS_M;
    double omega_dps = CIRCLE_SPEED_MPS / CIRCLE_RADIUS_M * 180.0 / SIM_PI;
    /* a little vibration so a filter has something to do */
    double vx = 0.3 * sin(t * 40.0), vy = 0.2 * sin(t * 25.0 + 1.0), vz = 0.2 * sin(t * 31.0 + 2.0);

    out->linear_accel[0] = (float)vx;
    out->linear_accel[1] = (float)(centripetal + vy);
    out->linear_accel[2] = (float)vz;
    out->accel[0] = out->linear_accel[0];
    out->accel[1] = out->linear_accel[1];
    out->accel[2] = (float)(9.81 + vz);
    out->gyro[0] = 0.0f;
    out->gyro[1] = 0.0f;
    out->gyro[2] = (float)omega_dps;
    return true;
}

bool node_gps_read(struct node_gps *out)
{
    static bool warned;

    if (!CAN_NODE_GPS) {
        if (!warned) {
            warned = true;
            node_log("GPS is off: set APP_USE_GPS ON in app.cmake");
        }
        return false;
    }
    return out != NULL && sim_gps(now_ms, out);
}

bool node_imu_read(struct node_imu *out)
{
    static bool warned;

    if (!CAN_NODE_IMU) {
        if (!warned) {
            warned = true;
            node_log("IMU is off: set APP_USE_IMU ON in app.cmake");
        }
        return false;
    }
    return out != NULL && sim_imu(now_ms, out);
}

/* The drivers' snapshots, made from sim_gps() / sim_imu() for apps that read the driver data directly. */

#define SIM_UTC_START_S     (12U * 3600U)       /* the simulated GPS clock starts at 12:00:00 UTC, 1 Dec 2026 */
#define SIM_DATE_DDMMYY     11226U
#define SIM_HDOP_X100       90U
#define SIM_HEADING_ACC_X100 150U
#define Q14_ONE             16384.0f

static int32_t scaled(double v, double scale)
{
    return (int32_t)lround(v * scale);
}

static int16_t scaled16(float v, float scale)
{
    float x = v * scale;

    return (x > 32767.0f) ? (int16_t)32767 : (x < -32768.0f) ? (int16_t)-32768 : (int16_t)lroundf(x);
}

/* A receiver that sends one RMC a second; the fix is the one sim_gps() gives. */
void gps_get_snapshot(struct gps_fix_snapshot *s)
{
    static bool have_fix_ever;
    static uint32_t last_fix_ms;
    struct node_gps g;
    uint32_t sec = now_ms / 1000U;
    uint32_t t = (SIM_UTC_START_S + sec) % 86400U;
    bool fix = sim_gps(now_ms, &g);

    memset(s, 0, sizeof(*s));
    s->rmc_count = sec;
    s->utc_hhmmss = (t / 3600U) * 10000U + (t / 60U % 60U) * 100U + t % 60U;
    s->date_ddmmyy = SIM_DATE_DDMMYY;
    if (fix) {
        have_fix_ever = true;
        last_fix_ms = sec * 1000U;
        s->fix_valid = 1U;
        s->fix_quality = 1U;
        s->satellites = g.satellites;
        s->hdop_x100 = SIM_HDOP_X100;
        s->lat_e7 = (int32_t)scaled(g.lat_deg, 1e7);
        s->lon_e7 = (int32_t)scaled(g.lon_deg, 1e7);
        s->alt_cm = scaled(g.altitude_m, 100.0);
        s->speed_mmps = scaled(g.speed_mps, 1000.0);
        s->course_x100 = (uint32_t)scaled(g.course_deg, 100.0);
    }
    s->have_fix_ever = have_fix_ever;
    s->last_fix_ms = last_fix_ms;
}

/* The sensor delivers a sample per IMU_RATE_HZ; the orientation is always "no rotation" (unit quaternion). */
void imu_get_snapshot(struct imu_snapshot *s)
{
    struct node_imu m;
    bool running = sim_imu(now_ms, &m);
    uint32_t count = running ? (uint32_t)((uint64_t)now_ms * IMU_RATE_HZ / 1000U) + 1U : 0U;

    memset(s, 0, sizeof(*s));
    s->state = running ? IMU_STATE_RUNNING : IMU_STATE_ABSENT;
    if (!running) {
        return;
    }
    for (uint32_t k = 0; k < 3U; k++) {
        s->accel[k] = scaled16(m.accel[k], 100.0f);
        s->lin[k] = scaled16(m.linear_accel[k], 100.0f);
        s->gyro[k] = scaled16(m.gyro[k], 10.0f);
    }
    s->quat[3] = (int16_t)Q14_ONE;
    s->accel_acc = s->lin_acc = s->gyro_acc = s->quat_acc = 3U;
    s->heading_acc_x100 = SIM_HEADING_ACC_X100;
    s->accel_count = s->lin_count = s->gyro_count = s->quat_count = count;
}

/* ---- LED ---- */

static int led_state = -1;              /* -1 = the base firmware owns it, else 0 / 1 */

void node_led(bool on)
{
    if (led_state != (int)on) {
        led_state = on;
        say("LED", "%s", on ? "on" : "off");
    }
}

void node_led_auto(void)
{
    if (led_state != -1) {
        led_state = -1;
        say("LED", "auto (base firmware)");
    }
}

/* ---- time ---- */

static void finish(void)
{
    double seconds = (double)now_ms / 1000.0;
    double app_fps = 0.0;

    alarm(0);
    printf("--- sim finished: %.3f s simulated, %u loops of %u ms ---\n", seconds, (unsigned)sim_loops,
           (unsigned)APP_LOOP_MS);
    for (uint32_t t = CAN_DATA_GPS_POS; t < SLOTS; t++) {
        char name[16];

        if (slots[t].frames == 0U) {
            continue;
        }
        if (t < CAN_DATA_USER_FIRST) {
            snprintf(name, sizeof(name), "%s", telemetry_names[t]);
        } else {
            snprintf(name, sizeof(name), "ch%u", (unsigned)(t - CAN_DATA_USER_FIRST));
        }
        printf("CAN %s: %u frames, %.1f per second\n", name, (unsigned)slots[t].frames,
               (seconds > 0.0) ? slots[t].frames / seconds : 0.0);
        app_fps += (seconds > 0.0) ? slots[t].frames / seconds : 0.0;
    }
    /* The base firmware only adds the heartbeat, once a second. */
    double base_fps = 1.0;
    double load = (app_fps + base_fps) * FRAME_BITS / BUS_BITRATE * 100.0;
    printf("bus load of this node: about %.0f %% of a 500 kbit/s bus (app %.0f frames/s, heartbeat %.0f frame/s)\n",
           load, app_fps, base_fps);
    if (load > BUS_LOAD_HINT_PCT) {
        printf("hint: that is a lot for a bus shared with other nodes. Send less often, or lower the IMU rate.\n");
    }
    if (rx_dropped > 0U) {
        printf("hint: %u received messages were dropped: user_loop() is too slow\n", (unsigned)rx_dropped);
    }
    fflush(stdout);
    exit(0);
}

/* Move virtual time forward one millisecond at a time, so the CAN gap, pulses and scripted events stay in step. */
static void advance(uint32_t ms)
{
    for (uint32_t i = 0; i < ms; i++) {
        if (now_ms >= end_ms) {
            finish();
        }
        now_ms++;
        sim_every_ms(now_ms);
        for (enum node_pin p = PIN_SCK; p < NODE_PIN_COUNT; p++) {
            if (counters[p].active) {
                counter_tick(p);
            }
        }
        can_pass();
        if (in_user && !slow_warned && now_ms - user_call_start_ms >= 2000U &&
            strcmp((const char *)user_call, "user_setup") != 0) {
            slow_warned = true;
            say("SIM", "%s() has run for 2 s without returning: return from it and it will be called again", user_call);
        }
    }
}

uint32_t node_millis(void)
{
    busy_call();
    return now_ms;
}

void node_sleep_ms(uint32_t ms)
{
    advance(ms);
}

/* ---- main ---- */

static void usage(const char *prog)
{
    fprintf(stderr, "usage: %s [--seconds N]\n", prog);
    exit(64);
}

int main(int argc, char **argv)
{
    double seconds = 5.0;

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--seconds") == 0 && i + 1 < argc) {
            seconds = atof(argv[++i]);
        } else {
            usage(argv[0]);
        }
    }
    if (!(seconds > 0.0) || seconds > 86400.0) {
        fprintf(stderr, "--seconds must be between 0 and 86400\n");
        return 64;
    }
    end_ms = (uint32_t)(seconds * 1000.0 + 0.5);

    setvbuf(stdout, NULL, _IOLBF, 0);
    signal(SIGALRM, hang_handler);

    say("SIM", "app %s, node %u, GPS %s, IMU %s, loop %u ms, %.1f s", APP_NAME, (unsigned)CAN_NODE_ID,
        CAN_NODE_GPS ? "on" : "off", CAN_NODE_IMU ? "on" : "off", (unsigned)APP_LOOP_MS, seconds);

    node_log("app %s, node id %u", APP_NAME, (unsigned)CAN_NODE_ID);       /* same first line as the board */
    enter_user("user_setup");
    user_setup();
    leave_user();

    uint32_t due_ms = now_ms;
    while (now_ms < end_ms) {
        deliver_rx();
        enter_user("user_loop");
        user_loop();
        leave_user();
        sim_loops++;
        due_ms += APP_LOOP_MS;
        if (due_ms < now_ms) {
            due_ms = now_ms;            /* ran late: do not try to catch up */
        }
        advance(due_ms - now_ms);
    }
    finish();
    return 0;
}
