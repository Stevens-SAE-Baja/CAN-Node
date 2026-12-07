/*
 * PC simulator for CAN node apps. Linked with an app, node_common.c, the app's optional sim_inputs.c and the device
 * models of its drivers. Implements the node API with virtual time: the app runs as fast as the PC allows, and time
 * only moves by the loop period and node_sleep_ms() / node_pin_wait() (plus 1 ms per 1000 node_millis() or
 * node_pin_read() calls, so busy-wait loops end).
 * The rules and log texts follow the board firmware (harness/Src): channel gap, pin claims, I2C, SPI, UART, tasks.
 * Background tasks are real threads, but exactly one runs at a time (a baton), so the output is the same every run.
 */
#define _POSIX_C_SOURCE 200809L

#include <math.h>
#include <pthread.h>
#include <signal.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "node_port.h"
#include "sim.h"
#include "can_proto.h"

#if !defined(CAN_NODE_ID) || !defined(APP_LOOP_MS)
#error "build the simulator with ./node sim (it passes CAN_NODE_ID, APP_LOOP_MS)"
#endif
#ifndef APP_NAME
#define APP_NAME "app"
#endif
#ifndef APP_DRIVERS_TEXT
#define APP_DRIVERS_TEXT "none"
#endif

#define HANG_SECONDS        5U          /* real time without the running code giving the baton back */
#define RX_QUEUE_LEN        16U
#define BUSY_CALLS_PER_MS   1000U
#define FRAME_BITS          130.0       /* classic CAN, 8 data bytes, with stuffing bits */
#define BUS_BITRATE         500000.0
#define BUS_LOAD_HINT_PCT   20.0
#define I2C_NACK_LOG_MS     1000U
#define COUNTER_STALE_US    2000000.0
#define COUNTER_EDGE_CAP    1000        /* edges handled per simulated ms */
#define UART_RING           512U        /* like the board: bytes buffered for the app */
#define UART_BURST_MAX      128U        /* bytes one ms can carry at the highest baud rate (921600) */
#define TASK_STACK_BYTES    (1024U * 1024U)
#define TASK_NAME_MAX       15U
#define MAX_DEVICES         8U
#define PWM_HZ_MIN          1U          /* like the board: harness/Src/node_pwm.c */
#define PWM_HZ_MIN_LPTIM    30U         /* PIN_CS2 */
#define PWM_HZ_MAX          100000U
#define COUNTER_MAX_GAP_US  500000U
#define STACK_NEAR_BYTES    (256U * 1024U)  /* a table this close to the caller's stack counts as being on it */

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


/* ---- who runs: the app thread and the background tasks, one at a time ---- */

struct ctx {
    const char *name;                   /* the task's name; NULL for the app thread */
    void      (*entry)(void);
    uint32_t    wake;                   /* may run once now_ms has reached this */
    bool        dead;                   /* the task's entry() returned */
};

/* Slot 0 is the app thread (user_setup, user_loop, user_on_can). Tasks follow in the order they were started. The
 * first ready one in this order runs, so user_loop goes first when it is due at the same ms as a task. */
static struct ctx ctxs[1U + NODE_TASKS_MAX] = { { NULL, NULL, 0U, false } };
static uint32_t ctx_count = 1U;
static struct ctx *volatile owner = &ctxs[0];      /* holds the baton: the only code that runs */
static pthread_mutex_t baton_mutex = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t baton_cond = PTHREAD_COND_INITIALIZER;

static volatile const char *user_call = "user_setup";      /* what the app thread is in, for the hang message */
static uint32_t user_call_start_ms;
static bool in_user, slow_warned;
static uint32_t sim_loops;

static void tick(void);
static void finish(void) __attribute__((noreturn));

void __attribute__((weak)) user_on_can(const struct node_can_msg *msg)
{
    (void)msg;
}

/* Declared weak and never defined here: NULL when the app has no handler, as on the board (see node_board.c). */
extern void user_on_command(const struct node_command *cmd) __attribute__((weak));

bool node_port_has_command_handler(void)
{
    return user_on_command != NULL;
}

static void hang_handler(int sig)
{
    static const char tail[] = "never returned: is there an endless loop?\n";
    static const char task_tail[] = " never called node_sleep_ms() or node_pin_wait(): is there an endless loop?\n";
    const struct ctx *c = owner;
    (void)sig;

    if (c->name == NULL) {
        const char *name = (const char *)user_call;

        if (write(STDOUT_FILENO, name, strlen(name)) < 0 || write(STDOUT_FILENO, "() ", 3) < 0 ||
            write(STDOUT_FILENO, tail, sizeof(tail) - 1U) < 0) {
            /* nothing more to do */
        }
    } else if (write(STDOUT_FILENO, "task ", 5) < 0 || write(STDOUT_FILENO, c->name, strlen(c->name)) < 0 ||
               write(STDOUT_FILENO, task_tail, sizeof(task_tail) - 1U) < 0) {
        /* nothing more to do */
    }
    _exit(2);
}

static void enter_user(const char *name)
{
    user_call = name;
    in_user = true;
    user_call_start_ms = now_ms;
    slow_warned = false;
}

static void leave_user(void)
{
    in_user = false;
}

static void pass_baton(struct ctx *to)
{
    pthread_mutex_lock(&baton_mutex);
    owner = to;
    pthread_cond_broadcast(&baton_cond);
    pthread_mutex_unlock(&baton_mutex);
}

static void wait_baton(const struct ctx *me)
{
    pthread_mutex_lock(&baton_mutex);
    while (owner != me) {
        pthread_cond_wait(&baton_cond, &baton_mutex);
    }
    pthread_mutex_unlock(&baton_mutex);
    alarm(HANG_SECONDS);                /* whoever has the baton now has this long to give it back */
}

/* The first code that is ready to run. When nobody is, simulated time moves on until somebody is. */
static struct ctx *choose(void)
{
    for (;;) {
        if (now_ms >= end_ms) {
            finish();
        }
        for (uint32_t i = 0; i < ctx_count; i++) {
            if (!ctxs[i].dead && ctxs[i].wake <= now_ms) {
                return &ctxs[i];
            }
        }
        tick();
    }
}

/* Give the baton away until simulated time reaches wake and this code is the first in line again. */
static void wait_until(uint32_t wake)
{
    struct ctx *me = owner;

    me->wake = wake;
    for (;;) {
        struct ctx *next = choose();

        if (next == me) {
            return;
        }
        pass_baton(next);
        wait_baton(me);
    }
}

/* ---- node_lock ---- */

static struct ctx *lock_owner;
static uint32_t lock_depth;
static bool lock_sleep_warned;

static void drop_lock_if_held(const char *what)
{
    if (lock_owner == owner) {
        node_log("%s() ended while it still held node_lock(): call node_unlock() for every node_lock()", what);
        lock_owner = NULL;
        lock_depth = 0U;
    }
}

void node_lock(void)
{
    struct ctx *me = owner;

    while (lock_owner != NULL && lock_owner != me) {
        wait_until(now_ms + 1U);        /* the holder slept: it should not have, but the board waits too */
    }
    lock_owner = me;
    lock_depth++;
}

void node_unlock(void)
{
    if (lock_owner != owner) {
        node_log("node_unlock() without node_lock() in the same place");
        return;
    }
    if (--lock_depth == 0U) {
        lock_owner = NULL;
    }
}

/* Sleeping while holding the lock makes everybody who needs it wait: say so, once. */
static void check_sleep_with_lock(const char *call)
{
    if (lock_owner == owner && !lock_sleep_warned) {
        lock_sleep_warned = true;
        node_log("%s() while holding node_lock(): everybody who needs the lock waits. Call node_unlock() first", call);
    }
}

/* ---- tasks ---- */

static void *task_main(void *arg)
{
    struct ctx *me = arg;

    wait_baton(me);
    me->entry();
    drop_lock_if_held(me->name);
    me->dead = true;
    pass_baton(choose());               /* the app thread never ends, so somebody is always there */
    return NULL;
}

bool node_task_start(const char *name, void (*entry)(void))
{
    static char names[NODE_TASKS_MAX][TASK_NAME_MAX + 1U];
    pthread_attr_t attr;
    pthread_t thread;
    struct ctx *c;

    if (entry == NULL) {
        node_log("node_task_start: no function given");
        return false;
    }
    if (ctx_count > NODE_TASKS_MAX) {
        node_log("node_task_start: at most %u tasks", (unsigned)NODE_TASKS_MAX);
        return false;
    }
    c = &ctxs[ctx_count];
    snprintf(names[ctx_count - 1U], sizeof(names[0]), "%s", (name != NULL) ? name : "");
    c->name = names[ctx_count - 1U];
    c->entry = entry;
    c->wake = now_ms;
    c->dead = false;
    pthread_attr_init(&attr);
    pthread_attr_setstacksize(&attr, TASK_STACK_BYTES);
    pthread_attr_setdetachstate(&attr, PTHREAD_CREATE_DETACHED);
    if (pthread_create(&thread, &attr, task_main, c) != 0) {
        pthread_attr_destroy(&attr);
        node_log("node_task_start: no memory for the task");
        return false;
    }
    pthread_attr_destroy(&attr);
    ctx_count++;
    return true;
}

/* ---- CAN ---- */

/*
 * The frames are chosen by harness/Src/node_sched.c, the code the board's CAN thread runs: the heartbeat, then channel
 * data (round robin), then the pieces of the channel descriptions. At most one frame per simulated ms, like the board's
 * 1 ms pass. Every frame goes to the bus statistics, to the optional --can-log file and to a receiver that rebuilds the
 * descriptions from the DESC pieces, as the ECU does, and stops the simulation if they differ from what was registered.
 */
static const char *const type_names[CAN_CH_TYPES] = { "f32", "i32", "u32", "i16", "u16", "i8", "u8" };

static bool emitted_this_ms;
static uint32_t emitted_ms;
static uint32_t heartbeat_frames;
static uint32_t channel_frames[NODE_CHANNELS];
static uint32_t desc_frames;
static uint8_t hb_seq;
static FILE *can_log;                   /* --can-log FILE */

/* How many decimals show a value of this field: as many as its scale needs (at most 7), 3 for floats. */
static int decimals_of(const struct can_ch_field *fld)
{
    double scale = fabs((double)fld->scale);
    int dec;

    if (fld->type == CAN_CH_F32) {
        return 3;
    }
    for (dec = 0; dec < 7; dec++) {
        double x = scale * pow(10.0, dec);

        if (x == 0.0 || (round(x) >= 1.0 && fabs(x - round(x)) < 1e-4 * x)) {
            break;
        }
    }
    return dec;
}

/* "ch0 wheel  speed 6.100 km/h  pulses 21.180 Hz": the frame decoded with the registered description. */
static void print_channel(const struct node_frame *f)
{
    struct can_ch_desc d;
    char line[240];
    size_t n;

    if (!node_channel_desc(f->index, &d)) {
        return;
    }
    n = (size_t)snprintf(line, sizeof(line), "ch%u %s", (unsigned)f->index, d.name);
    for (uint32_t i = 0; i < d.fields && n < sizeof(line); i++) {
        /* The PC may use double: integers are shown exactly (raw * scale), floats as they are. */
        double sc = (d.field[i].scale == 0.0f) ? 1.0 : (double)d.field[i].scale;
        double v = (d.field[i].type == CAN_CH_F32) ? (double)can_ch_unpack(&d, f->data, i)
                                                    : (double)can_ch_unpack_raw(&d, f->data, i) * sc;

        n += (size_t)snprintf(line + n, sizeof(line) - n, "  %s %.*f%s%s", d.field[i].name, decimals_of(&d.field[i]), v,
                              (d.field[i].unit[0] != '\0') ? " " : "", d.field[i].unit);
    }
    say("CAN", "%s", line);
}

/* The simulator's own bus receiver, like the ECU's: it collects the pieces of each channel, decodes the finished
 * description with can_channels.c and compares it with what the app registered. */
struct rx_desc {
    uint8_t  len;
    uint64_t seen;
    uint8_t  buf[CAN_CH_PIECES_MAX * CAN_CH_PIECE_BYTES];
};
static struct rx_desc rx_descs[NODE_CHANNELS];
static uint32_t rx_complete_mask;       /* channels whose description the receiver has rebuilt and found equal */

static void desc_mismatch(uint32_t channel, const char *what) __attribute__((noreturn));

static void desc_mismatch(uint32_t channel, const char *what)
{
    say("SIM", "ERROR: the description of channel %u that goes over the bus differs from the one registered: %s",
        (unsigned)channel, what);
    fflush(stdout);
    exit(3);
}

static void receive_desc(const uint8_t *d)
{
    uint32_t ch = d[0], k = d[1], total = d[2], np = can_ch_pieces(total);
    struct can_ch_desc got, want;
    struct rx_desc *r;

    if (ch >= NODE_CHANNELS || np == 0U || k >= np) {
        desc_mismatch(ch, "a DESC piece with a bad header");
    }
    r = &rx_descs[ch];
    if (r->len != total) {
        r->len = (uint8_t)total;
        r->seen = 0;
    }
    memcpy(&r->buf[k * CAN_CH_PIECE_BYTES], d + 3, CAN_CH_PIECE_BYTES);
    r->seen |= 1ULL << k;
    if (r->seen != ((1ULL << np) - 1ULL)) {
        return;
    }
    r->seen = 0;
    if (!can_ch_decode(&got, r->buf, total)) {
        desc_mismatch(ch, "the pieces do not decode (bad CRC or contents)");
    }
    if (!node_channel_desc(ch, &want)) {
        desc_mismatch(ch, "the channel is not registered");
    }
    if (strcmp(got.name, want.name) != 0 || got.fields != want.fields) {
        desc_mismatch(ch, "name or number of fields");
    }
    for (uint32_t i = 0; i < want.fields; i++) {
        if (strcmp(got.field[i].name, want.field[i].name) != 0 || strcmp(got.field[i].unit, want.field[i].unit) != 0 ||
            got.field[i].type != want.field[i].type || memcmp(&got.field[i].scale, &want.field[i].scale, 4U) != 0) {
            desc_mismatch(ch, "a field name, unit, type or scale");
        }
    }
    rx_complete_mask |= 1U << ch;
}

/* One frame goes onto the bus. */
static void emit(const struct node_frame *f)
{
    if (can_log != NULL) {
        fprintf(can_log, "%u %03x ", (unsigned)now_ms, (unsigned)f->id);
        for (size_t i = 0; i < 8U; i++) {
            fprintf(can_log, "%02x", f->data[i]);
        }
        fputc('\n', can_log);
    }
    switch (f->kind) {
    case NODE_FRAME_HEARTBEAT:
        heartbeat_frames++;             /* every second: not worth a line */
        break;
    case NODE_FRAME_DATA:
        channel_frames[f->index]++;
        print_channel(f);
        break;
    default:
        desc_frames++;
        receive_desc(f->data);
        break;
    }
}

/* One pass of the CAN thread: at most one frame per ms. */
static void can_pass(void)
{
    struct node_frame f;

    if (emitted_this_ms && emitted_ms == now_ms) {
        return;
    }
    if (node_sched_next(now_ms, &f)) {
        emitted_this_ms = true;
        emitted_ms = now_ms;
        emit(&f);
    }
}

static void put_heartbeat(void)
{
    uint8_t d[8] = {0};

    can_proto_put_u32le(&d[0], now_ms);
    d[4] = (uint8_t)(((node_channels_registered() != 0U) ? CAN_CAP_USER : 0U) |
                     (node_port_has_command_handler() ? CAN_CAP_CMD : 0U));
    d[5] = CAN_DATA_PROTO_VER;
    d[6] = hb_seq++;
    node_sched_put_heartbeat(d);
}

void node_port_can_send(uint32_t channel, const uint8_t data[8])
{
    node_sched_put_channel(channel, data);
    can_pass();
}

/* "wheel": speed (f32, km/h), pulses (f32, Hz), 8 bytes, DATA id 0x400" */
void node_port_channel_added(uint32_t channel)
{
    struct can_ch_desc d;
    char line[240];
    size_t n;
    uint32_t bytes = 0;

    if (!node_channel_desc(channel, &d)) {
        return;
    }
    n = (size_t)snprintf(line, sizeof(line), "channel %u \"%s\": ", (unsigned)channel, d.name);
    for (uint32_t i = 0; i < d.fields && n < sizeof(line); i++) {
        const struct can_ch_field *fld = &d.field[i];

        n += (size_t)snprintf(line + n, sizeof(line) - n, "%s%s (%s%s%s", (i != 0U) ? ", " : "", fld->name,
                              type_names[fld->type], (fld->unit[0] != '\0') ? ", " : "", fld->unit);
        if (fld->scale != 0.0f && fld->scale != 1.0f) {
            n += (size_t)snprintf(line + n, sizeof(line) - n, ", x%g", (double)fld->scale);
        }
        n += (size_t)snprintf(line + n, sizeof(line) - n, ")");
        bytes += can_ch_type_size(fld->type);
    }
    say("CAN", "%s, %u bytes, DATA id 0x%03X", line, (unsigned)bytes, (unsigned)can_ch_data_id(channel, CAN_NODE_ID));
}

/* The simulator cannot tell static data from the stack exactly: it refuses what lies close to the caller's own stack
 * (the app thread's, or the task's own 1 MB stack). The board does it by address ranges. */
bool node_port_is_static(const void *p, size_t len)
{
    char here;
    uintptr_t a = (uintptr_t)p, s = (uintptr_t)&here;
    uintptr_t dist = (a > s) ? a - s : s - a;

    return len == 0U || dist > STACK_NEAR_BYTES;
}

uint32_t node_port_lock(void)
{
    return 0U;                          /* one thing runs at a time */
}

void node_port_unlock(uint32_t state)
{
    (void)state;
}

/* receive */

static struct { uint8_t node; uint8_t channel; } listens[NODE_CAN_LISTEN_MAX];
static uint32_t listen_count;
static struct node_can_msg rx_queue[RX_QUEUE_LEN];
static uint32_t rx_head, rx_tail, rx_dropped;
static bool ignored_seen[16][NODE_CHANNELS];

bool node_can_listen(uint32_t from_node, uint32_t channel)
{
    if (from_node > 15U || channel >= NODE_CHANNELS) {
        node_log("node_can_listen: the node must be 0..15 and the channel 0..31");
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
        if (from_node < 16U && channel < NODE_CHANNELS && !ignored_seen[from_node][channel]) {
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

/* node commands from the vehicle */

static uint32_t cmd_last_ms[NODE_COMMAND_CH_MAX + 1U];
static uint32_t cmd_seen;               /* bit c set = a command has arrived on channel c */
static bool cmd_ignored_said;

bool __attribute__((weak)) sim_command(uint32_t ms, struct node_command *cmd)
{
    (void)ms; (void)cmd;
    return false;
}

uint32_t node_command_age_ms(uint32_t channel)
{
    if (channel > NODE_COMMAND_CH_MAX || (cmd_seen & (1UL << channel)) == 0U) {
        return UINT32_MAX;
    }
    return now_ms - cmd_last_ms[channel];
}

/* Once per loop, like the board's ring: ask the hook, log the frame, deliver to the app. */
static void deliver_command(void)
{
    struct node_command c;

    memset(&c, 0, sizeof(c));
    if (!sim_command(now_ms, &c)) {
        return;
    }
    if (c.channel > NODE_COMMAND_CH_MAX) {
        say("SIM", "sim_command gave channel %u: command channels are 0..%u, the command is dropped",
            (unsigned)c.channel, (unsigned)NODE_COMMAND_CH_MAX);
        return;
    }
    cmd_last_ms[c.channel] = now_ms;
    cmd_seen |= 1UL << c.channel;
    if (can_log != NULL) {              /* the frame as the ECU sent it: 0x300 | channel << 4 | this node */
        fprintf(can_log, "%u %03x ", (unsigned)now_ms, (unsigned)can_cmd_id(c.channel, CAN_NODE_ID));
        for (size_t i = 0; i < 8U; i++) {
            fprintf(can_log, "%02x", c.data[i]);
        }
        fputc('\n', can_log);
    }
    if (user_on_command == NULL) {
        if (!cmd_ignored_said) {
            cmd_ignored_said = true;
            say("SIM", "a command arrived, but the app does not define user_on_command(): it is ignored");
        }
        return;
    }
    enter_user("user_on_command");
    user_on_command(&c);
    drop_lock_if_held("user_on_command");
    leave_user();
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
        drop_lock_if_held("user_on_can");
        leave_user();
    }
    deliver_command();
}

uint32_t node_id(void)
{
    return CAN_NODE_ID;
}


/* ---- device models ---- */

static const struct sim_device *devices[MAX_DEVICES];
static uint32_t device_count;

void sim_device_add(const struct sim_device *dev)
{
    if (device_count < MAX_DEVICES) {
        devices[device_count++] = dev;
    }
}

/* ---- pins ---- */

enum pin_use { USE_NONE, USE_GPIO, USE_COUNTER, USE_SPI_CS, USE_SPI_BUS, USE_UART, USE_PWM };

static struct {
    enum pin_use       use;
    enum node_pin_mode mode;
    bool               level;           /* output level */
    bool               warned;
} pins[NODE_PIN_COUNT];

static bool pin_valid(enum node_pin pin)
{
    if ((unsigned)pin >= (unsigned)NODE_PIN_COUNT) {
        static bool warned;

        if (!warned) {
            warned = true;
            node_log("bad pin number %u", (unsigned)pin);
        }
        return false;
    }
    return true;
}

static const char *use_name(enum pin_use use)
{
    switch (use) {
    case USE_COUNTER:   return "the pulse counter";
    case USE_SPI_CS:
    case USE_SPI_BUS:   return "SPI";
    case USE_UART:      return "the UART";
    case USE_PWM:       return "PWM";
    default:            return "node_pin_mode()";
    }
}

/* A pin belongs to one thing at a time. Asking again for the same thing is fine (what = the new use). */
static bool available(enum node_pin pin, enum pin_use what)
{
    if (pins[pin].use != USE_NONE && pins[pin].use != what) {
        node_log("%s is already used by %s", pin_names[pin], use_name(pins[pin].use));
        return false;
    }
    return true;
}

static bool claim(enum node_pin pin, enum pin_use what)
{
    if (!available(pin, what)) {
        return false;
    }
    pins[pin].use = what;
    return true;
}

/* Log a pin problem once per pin: these calls are usually in a loop. */
static void warn_once(enum node_pin pin, const char *what)
{
    if (!pins[pin].warned) {
        pins[pin].warned = true;
        node_log("%s: %s", pin_names[pin], what);
    }
}

static void print_pin(enum node_pin pin)
{
    say("PIN", "%s = %s", pin_names[pin], pins[pin].level ? "high" : "low");
}

static void set_output_level(enum node_pin pin, bool high)
{
    pins[pin].level = high;
    print_pin(pin);
    for (uint32_t i = 0; i < device_count; i++) {
        if (devices[i]->pin_write != NULL) {
            devices[i]->pin_write(pin, high);
        }
    }
}

enum node_pin_mode sim_pin_mode(enum node_pin pin)
{
    return ((unsigned)pin < (unsigned)NODE_PIN_COUNT) ? pins[pin].mode : NODE_INPUT;
}

bool sim_pin_output(enum node_pin pin, bool *level)
{
    if ((unsigned)pin >= (unsigned)NODE_PIN_COUNT || pins[pin].use != USE_GPIO || pins[pin].mode != NODE_OUTPUT) {
        return false;
    }
    *level = pins[pin].level;
    return true;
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

size_t __attribute__((weak)) sim_uart(uint32_t ms, uint8_t *out, size_t max)
{
    (void)ms; (void)out; (void)max;
    return 0U;
}

void __attribute__((weak)) sim_uart_tx(const uint8_t *data, size_t len)
{
    (void)data; (void)len;
}

void __attribute__((weak)) sim_every_ms(uint32_t ms)
{
    (void)ms;
}

/* A pin a device drives wins over the app's sim_pin(). */
static bool pin_value(enum node_pin pin)
{
    bool level;

    for (uint32_t i = 0; i < device_count; i++) {
        if (devices[i]->pin_read != NULL && devices[i]->pin_read(pin, &level)) {
            return level;
        }
    }
    return sim_pin(pin, now_ms);
}

/* Does a call in a busy loop make time pass? Every 1000 calls cost 1 ms. */
static void busy_call(void)
{
    static uint32_t calls;

    if (++calls >= BUSY_CALLS_PER_MS) {
        calls = 0U;
        wait_until(now_ms + 1U);
    }
}

bool node_pin_mode(enum node_pin pin, enum node_pin_mode mode)
{
    if (!pin_valid(pin)) {
        return false;
    }
    if ((unsigned)mode > (unsigned)NODE_OUTPUT) {
        node_log("%s: unknown pin mode", pin_names[pin]);
        return false;
    }
    bool was_output = pins[pin].use == USE_GPIO && pins[pin].mode == NODE_OUTPUT;

    if (!claim(pin, USE_GPIO)) {
        return false;
    }
    pins[pin].mode = mode;
    if (mode == NODE_OUTPUT && !was_output) {
        set_output_level(pin, false);   /* a new output starts low */
    }
    return true;
}

void node_pin_write(enum node_pin pin, bool high)
{
    if (!pin_valid(pin)) {
        return;
    }
    if (pins[pin].use != USE_GPIO || pins[pin].mode != NODE_OUTPUT) {
        warn_once(pin, "write ignored, call node_pin_mode(pin, NODE_OUTPUT) first");
        return;
    }
    if (pins[pin].level != high) {
        set_output_level(pin, high);
    }
}

/* The level of a pin that is not an output. Logs and gives false for a pin nobody set up. */
static bool pin_level(enum node_pin pin, const char *what)
{
    if (pins[pin].use == USE_NONE) {
        warn_once(pin, what);
        return false;
    }
    if (pins[pin].use == USE_GPIO && pins[pin].mode == NODE_OUTPUT) {
        return pins[pin].level;
    }
    if (pins[pin].use == USE_SPI_CS) {
        return true;
    }
    return pin_value(pin);
}

bool node_pin_read(enum node_pin pin)
{
    busy_call();
    return pin_valid(pin) && pin_level(pin, "read gives false, call node_pin_mode() first");
}

bool node_pin_wait(enum node_pin pin, bool high, uint32_t timeout_ms)
{
    uint32_t start_ms = now_ms;

    if (!pin_valid(pin)) {
        return false;
    }
    check_sleep_with_lock("node_pin_wait");
    for (;;) {
        if (pin_level(pin, "wait gives false, call node_pin_mode() first") == high) {
            return true;
        }
        if (now_ms - start_ms >= timeout_ms) {
            return false;
        }
        wait_until(now_ms + 1U);        /* looks once per ms, like the board */
    }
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
    if (!pin_valid(pin) || !available(pin, USE_COUNTER)) {
        return false;
    }
    if (min_gap_us > COUNTER_MAX_GAP_US) {
        node_log("node_counter_begin: min_gap_us can be at most %u", (unsigned)COUNTER_MAX_GAP_US);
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
        warn_once(pin, "node_counter_begin() first");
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

static struct {
    bool                ready;
    bool                log_errors;
    enum node_i2c_error last;
} i2c = { false, true, NODE_I2C_OK };

bool node_i2c_begin(uint32_t hz)
{
    if (hz != 100000U && hz != 400000U) {
        node_log("node_i2c_begin: hz must be 100000 or 400000");
        i2c.last = NODE_I2C_BUS_ERROR;
        return false;
    }
    i2c.ready = true;
    i2c.last = NODE_I2C_OK;
    return true;
}

enum node_i2c_error node_i2c_last_error(void)
{
    return i2c.last;
}

void node_i2c_log_errors(bool on)
{
    i2c.log_errors = on;
}

static bool i2c_answer(uint8_t addr, const uint8_t *tx, size_t ntx, uint8_t *rx, size_t nrx)
{
    if (sim_i2c(addr, tx, ntx, rx, nrx)) {
        return true;
    }
    for (uint32_t i = 0; i < device_count; i++) {
        if (devices[i]->i2c != NULL && devices[i]->i2c(addr, tx, ntx, rx, nrx)) {
            return true;
        }
    }
    return false;
}

static bool i2c_do(uint8_t addr, const uint8_t *tx, size_t ntx, uint8_t *rx, size_t nrx)
{
    static uint32_t warned_ms;
    static bool warned_not_begun;

    i2c.last = NODE_I2C_BUS_ERROR;
    if (!i2c.ready) {
        if (!warned_not_begun) {
            warned_not_begun = true;
            node_log("I2C: call node_i2c_begin() first");
        }
        return false;
    }
    if ((ntx > 0U && tx == NULL) || (nrx > 0U && rx == NULL) || addr > 0x7FU || ntx > 65535U || nrx > 65535U) {
        node_log("I2C: the address is 7 bits (0..0x7F) and at most 65535 bytes at a time");
        return false;
    }
    if (nrx > 0U) {
        memset(rx, 0, nrx);
    }
    if (!i2c_answer(addr, tx, ntx, rx, nrx)) {
        i2c.last = NODE_I2C_NO_ANSWER;
        if (i2c.log_errors && (warned_ms == 0U || now_ms - warned_ms >= I2C_NACK_LOG_MS)) {
            warned_ms = now_ms + 1U;
            node_log("I2C: no answer from address 0x%02x", (unsigned)addr);
        }
        return false;
    }
    i2c.last = NODE_I2C_OK;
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

static struct {
    uint32_t hz[NODE_PIN_COUNT];        /* per chip select: what node_spi_begin() was given */
    uint32_t mode[NODE_PIN_COUNT];
} spi;

bool node_spi_begin(enum node_pin cs, uint32_t hz, uint32_t mode)
{
    if (!pin_valid(cs)) {
        return false;
    }
    if (cs == PIN_SCK || cs == PIN_MISO || cs == PIN_MOSI) {
        node_log("%s is an SPI data pin: use PIN_CS0, PIN_CS1 or PIN_CS2 as chip select", pin_names[cs]);
        return false;
    }
    if (hz < 10000U || hz > 1000000U || mode > 3U) {
        node_log("node_spi_begin: hz must be 10000..1000000 and mode 0..3");
        return false;
    }
    if (!available(cs, USE_SPI_CS) || !available(PIN_SCK, USE_SPI_BUS) || !available(PIN_MISO, USE_SPI_BUS) ||
        !available(PIN_MOSI, USE_SPI_BUS)) {
        return false;
    }
    pins[cs].use = USE_SPI_CS;
    for (enum node_pin p = PIN_SCK; p <= PIN_MOSI; p++) {
        pins[p].use = USE_SPI_BUS;
    }
    bool first = spi.hz[cs] == 0U;

    spi.hz[cs] = hz;
    spi.mode[cs] = mode;
    pins[cs].mode = NODE_OUTPUT;
    if (first) {
        pins[cs].level = true;          /* chip select idles high */
        print_pin(cs);
    }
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
    if (pins[cs].use != USE_SPI_CS) {
        node_log("node_spi_transfer: call node_spi_begin(%s) first", pin_names[cs]);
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

/* ---- UART ---- */

static struct {
    bool     begun;
    uint32_t baud;
    double   credit;                    /* bytes the line could carry so far: the baud rate sets the pace */
    uint8_t  ring[UART_RING];
    uint32_t head, tail;                /* the app reads at tail */
    uint32_t errors;                    /* bytes lost because the app did not read fast enough */
} uart;

bool node_uart_begin(uint32_t baud)
{
    if (baud < 1200U || baud > 921600U) {
        node_log("node_uart_begin: baud must be 1200..921600");
        return false;
    }
    if (!available(PIN_CS0, USE_UART) || !available(PIN_CS1, USE_UART)) {
        return false;
    }
    pins[PIN_CS0].use = USE_UART;
    pins[PIN_CS1].use = USE_UART;
    uart.baud = baud;
    uart.begun = true;                  /* again: only the speed changes */
    return true;
}

static void uart_tick(void)
{
    uint8_t buf[UART_BURST_MAX];
    size_t allowed, n;

    uart.credit += (double)(uart.begun ? uart.baud : 9600U) / 10000.0;      /* 10 bits a byte, per ms */
    allowed = (size_t)uart.credit;
    if (allowed > sizeof(buf)) {
        allowed = sizeof(buf);
    }
    uart.credit -= (double)allowed;     /* a device with nothing to say wastes the time, like a real line */
    n = sim_uart(now_ms, buf, allowed);
    if (n > allowed) {
        n = allowed;
    }
    for (uint32_t i = 0; i < device_count && n < allowed; i++) {
        if (devices[i]->uart != NULL) {
            n += devices[i]->uart(buf + n, allowed - n);
        }
    }
    for (size_t i = 0; uart.begun && i < n; i++) {
        if (uart.head - uart.tail >= UART_RING) {
            uart.errors++;
        } else {
            uart.ring[uart.head++ % UART_RING] = buf[i];
        }
    }
}

bool node_uart_write(const void *data, size_t len)
{
    if (!uart.begun) {
        node_log("UART: call node_uart_begin() first");
        return false;
    }
    if (data == NULL && len > 0U) {
        return false;
    }
    /* The call returns when the last byte is out: 10 bits per byte take time. Other code runs meanwhile. */
    wait_until(now_ms + (uint32_t)(((uint64_t)len * 10000U + uart.baud - 1U) / uart.baud));
    sim_uart_tx(data, len);
    for (uint32_t i = 0; i < device_count; i++) {
        if (devices[i]->uart_tx != NULL) {
            devices[i]->uart_tx(data, len);
        }
    }
    return true;
}

size_t node_uart_read(void *data, size_t max)
{
    uint8_t *out = data;
    size_t n = 0;

    busy_call();
    if (!uart.begun) {
        return 0U;
    }
    while (n < max && uart.tail != uart.head) {
        out[n++] = uart.ring[uart.tail++ % UART_RING];
    }
    return n;
}

uint32_t node_uart_errors(void)
{
    return uart.errors;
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


/* ---- PWM: the same rules as harness/Src/node_pwm.c, the duty is only stored ---- */

enum { PWM_TIM1, PWM_TIM3, PWM_LPTIM2, PWM_TIMERS, PWM_NONE = 0xFF };

/* The timer of each pin: pins on one timer share one frequency. PIN_SCK has none. */
static const uint8_t pwm_timer[NODE_PIN_COUNT] = {
    [PIN_SCK] = PWM_NONE, [PIN_MISO] = PWM_TIM1, [PIN_MOSI] = PWM_TIM3, [PIN_CS0] = PWM_TIM3, [PIN_CS1] = PWM_TIM1,
    [PIN_CS2] = PWM_LPTIM2,
};

static struct {
    bool  on;
    float duty;
} pwm[NODE_PIN_COUNT];
static uint32_t pwm_hz[PWM_TIMERS];

float sim_pwm_duty(enum node_pin pin)
{
    return ((unsigned)pin < (unsigned)NODE_PIN_COUNT && pwm[pin].on) ? pwm[pin].duty : 0.0f;
}

bool node_pwm_begin(enum node_pin pin, uint32_t hz)
{
    uint32_t t, hz_min;
    bool was_on;

    if (!pin_valid(pin)) {
        return false;
    }
    t = pwm_timer[pin];
    if (t == PWM_NONE) {
        node_log("%s has no PWM: use PIN_MISO, PIN_MOSI, PIN_CS0, PIN_CS1 or PIN_CS2", pin_names[pin]);
        return false;
    }
    hz_min = (t == PWM_LPTIM2) ? PWM_HZ_MIN_LPTIM : PWM_HZ_MIN;
    if (hz < hz_min || hz > PWM_HZ_MAX) {
        node_log("node_pwm_begin: %s needs hz %u..%u", pin_names[pin], (unsigned)hz_min, (unsigned)PWM_HZ_MAX);
        return false;
    }
    if (pwm[pin].on && pwm_hz[t] == hz) {
        return true;
    }
    for (enum node_pin p = PIN_SCK; p < NODE_PIN_COUNT; p++) {
        if (p != pin && pwm_timer[p] == t && pwm[p].on && pwm_hz[t] != hz) {
            node_log("%s shares a timer with %s, which runs at %u Hz: use the same frequency", pin_names[pin],
                     pin_names[p], (unsigned)pwm_hz[t]);
            return false;
        }
    }
    was_on = pwm[pin].on;
    if (!claim(pin, USE_PWM)) {
        return false;
    }
    pwm_hz[t] = hz;
    pwm[pin].on = true;
    pwm[pin].duty = 0.0f;
    if (!was_on) {
        say("PIN", "%s = PWM %u Hz, duty 0", pin_names[pin], (unsigned)hz);
    }
    return true;
}

bool node_pwm_write(enum node_pin pin, float duty)
{
    if ((unsigned)pin >= (unsigned)NODE_PIN_COUNT || !pwm[pin].on) {
        if ((unsigned)pin < (unsigned)NODE_PIN_COUNT) {
            warn_once(pin, "node_pwm_begin() first");
        }
        return false;
    }
    pwm[pin].duty = !(duty > 0.0f) ? 0.0f : ((duty > 1.0f) ? 1.0f : duty);
    return true;
}

/* ---- time ---- */

static void finish(void)
{
    double seconds = (double)now_ms / 1000.0;
    double app_fps = 0.0, desc_fps = 0.0, hb_fps = 0.0;
    uint32_t registered = node_channels_registered();

    alarm(0);
    printf("--- sim finished: %.3f s simulated, %u loops of %u ms ---\n", seconds, (unsigned)sim_loops,
           (unsigned)APP_LOOP_MS);
    for (uint32_t c = 0; c < NODE_CHANNELS; c++) {
        struct can_ch_desc d;

        if (channel_frames[c] == 0U || !node_channel_desc(c, &d)) {
            continue;
        }
        printf("CAN ch%u %s: %u frames, %.1f per second\n", (unsigned)c, d.name, (unsigned)channel_frames[c],
               (seconds > 0.0) ? channel_frames[c] / seconds : 0.0);
        app_fps += (seconds > 0.0) ? channel_frames[c] / seconds : 0.0;
    }
    if (registered != 0U) {
        unsigned done = (unsigned)__builtin_popcount(rx_complete_mask);

        printf("CAN descriptions: %u frames, %.1f per second; the receiver rebuilt %u of %u channels, each equal to "
               "what was registered\n", (unsigned)desc_frames, (seconds > 0.0) ? desc_frames / seconds : 0.0, done,
               (unsigned)__builtin_popcount(registered));
        if (desc_frames == 0U && seconds >= 1.0) {
            printf("hint: no description went out because data was due in every millisecond, so the vehicle cannot "
                   "name your channels. Send less often.\n");
        }
    }
    desc_fps = (seconds > 0.0) ? desc_frames / seconds : 0.0;
    hb_fps = (seconds > 0.0) ? heartbeat_frames / seconds : 0.0;
    double load = (app_fps + desc_fps + hb_fps) * FRAME_BITS / BUS_BITRATE * 100.0;
    printf("bus load of this node: about %.0f %% of a 500 kbit/s bus (app %.0f frames/s, descriptions %.0f frames/s, "
           "heartbeat %.0f frame/s)\n", load, app_fps, desc_fps, hb_fps);
    if (load > BUS_LOAD_HINT_PCT) {
        printf("hint: that is a lot for a bus shared with other nodes. Send less often.\n");
    }
    if (rx_dropped > 0U) {
        printf("hint: %u received messages were dropped: user_loop() is too slow\n", (unsigned)rx_dropped);
    }
    if (can_log != NULL) {
        fclose(can_log);
    }
    fflush(stdout);
    exit(0);
}

/* Move virtual time forward one millisecond, so the CAN gap, pulses, devices and scripted events stay in step. */
static void tick(void)
{
    if (now_ms >= end_ms) {
        finish();
    }
    now_ms++;
    sim_every_ms(now_ms);
    for (uint32_t i = 0; i < device_count; i++) {
        if (devices[i]->tick != NULL) {
            devices[i]->tick(now_ms);
        }
    }
    uart_tick();
    for (enum node_pin p = PIN_SCK; p < NODE_PIN_COUNT; p++) {
        if (counters[p].active) {
            counter_tick(p);
        }
    }
    if (now_ms % CAN_DATA_HB_MS == 0U) {
        put_heartbeat();
    }
    can_pass();
    if (in_user && !slow_warned && now_ms - user_call_start_ms >= 2000U &&
        strcmp((const char *)user_call, "user_setup") != 0) {
        slow_warned = true;
        say("SIM", "%s() has run for 2 s without returning: return from it and it will be called again", user_call);
    }
}

uint32_t node_millis(void)
{
    busy_call();
    return now_ms;
}

void node_sleep_ms(uint32_t ms)
{
    check_sleep_with_lock("node_sleep_ms");
    wait_until(now_ms + ms);
}

/* ---- main ---- */

static void usage(const char *prog)
{
    fprintf(stderr, "usage: %s [--seconds N] [--can-log FILE]\n", prog);
    exit(64);
}

int main(int argc, char **argv)
{
    double seconds = 5.0;

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--seconds") == 0 && i + 1 < argc) {
            seconds = atof(argv[++i]);
        } else if (strcmp(argv[i], "--can-log") == 0 && i + 1 < argc) {
            can_log = fopen(argv[++i], "w");
            if (can_log == NULL) {
                fprintf(stderr, "cannot write %s\n", argv[i]);
                return 64;
            }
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
    alarm(HANG_SECONDS);

    say("SIM", "app %s, node %u, drivers %s, loop %u ms, %.1f s", APP_NAME, (unsigned)CAN_NODE_ID, APP_DRIVERS_TEXT,
        (unsigned)APP_LOOP_MS, seconds);

    node_log("app %s, node id %u", APP_NAME, (unsigned)CAN_NODE_ID);       /* same first line as the board */
    enter_user("user_setup");
    user_setup();
    drop_lock_if_held("user_setup");
    leave_user();
    put_heartbeat();                    /* the first heartbeat, then one per second from tick() */
    can_pass();

    uint32_t due_ms = now_ms;
    for (;;) {
        deliver_rx();
        enter_user("user_loop");
        user_loop();
        drop_lock_if_held("user_loop");
        leave_user();
        sim_loops++;
        due_ms += APP_LOOP_MS;
        if (due_ms < now_ms) {
            due_ms = now_ms;            /* ran late: do not try to catch up */
        }
        wait_until(due_ms);             /* the tasks run meanwhile; finish() ends the program at the last ms */
    }
}
