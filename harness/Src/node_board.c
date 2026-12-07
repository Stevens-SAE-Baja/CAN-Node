/*
 * The app API (harness/Inc/node_api.h) on the board: the app thread, log buffer, LED, CAN receive, background tasks.
 * Header pins, the pulse counter and SPI are in node_pins.c, I2C and the UART in node_bus.c. node_common.c (shared
 * with the PC simulator) supplies node_log and the channel registry on top of the node_port_*() functions below;
 * node_sched.c chooses the frames the CAN thread sends.
 *
 * The app thread runs at priority 20, below every base thread (wdg 12 is the next one up), so slow or stuck app code
 * cannot stop CAN, the firmware update or the watchdog. App tasks run at 21, below the app thread.
 */
#include "main.h"
#include "can_proto.h"
#include "node_api.h"
#include "node_port.h"
#include "node_board.h"
#include "tx_api.h"

#ifndef CAN_NODE_ID
#define CAN_NODE_ID             0U
#endif
#ifndef APP_NAME
#define APP_NAME                "app"
#endif
#ifndef APP_LOOP_MS
#define APP_LOOP_MS             10U
#endif

#define APP_STACK_SIZE          3072U
#define APP_PRIORITY            20U             /* below wdg (12), the lowest base thread */
#define TASK_STACK_SIZE         2048U
#define TASK_PRIORITY           21U             /* below the app thread: tasks run while user_loop() sleeps */
#define TASK_SLICE_TICKS        5U              /* two tasks of the same priority take turns */
#define TASK_NAME_LEN           12U             /* what node_fault.c keeps of a thread name */
#define APP_STUCK_MS            2000U
#define RX_RING_LEN             16U
#define CMD_RING_LEN            8U              /* node commands from the vehicle: 7 can wait */
#define LOG_MAGIC               0x4C4F4731U
#define LOG_SIZE                2048U           /* power of two */
#define LOG_LINE_MAX            119U            /* node_log cuts at this length */

#define MS_TO_TICKS(ms)  ((ULONG)(((ms) * TX_TIMER_TICKS_PER_SECOND) / 1000UL))

/* ---- Log ---- */

struct node_log_buf {
    uint32_t          magic;
    uint32_t          size;
    volatile uint32_t head;                     /* bytes ever written: the next byte goes to buf[head % size] */
    char              buf[LOG_SIZE];
};

struct node_log_buf g_node_log;                 /* read over SWD by "node log" */

static uint32_t digits(char *out, uint32_t v, uint32_t width, char pad)
{
    char tmp[10];
    uint32_t n = 0, len;

    do {
        tmp[n++] = (char)('0' + v % 10U);
        v /= 10U;
    } while (v != 0U);
    len = (n > width) ? n : width;
    for (uint32_t i = 0; i < len; i++) {
        out[i] = (i < len - n) ? pad : tmp[len - 1U - i];
    }
    return len;
}

/* Callable from any thread, not from an interrupt. The copy is the only part with interrupts off. */
void node_port_log_line(const char *line, size_t len)
{
    char tmp[LOG_LINE_MAX + 16U];
    uint32_t ms = node_millis();
    uint32_t n = 0;
    TX_INTERRUPT_SAVE_AREA

    tmp[n++] = '[';
    n += digits(&tmp[n], ms / 1000U, 5U, ' ');
    tmp[n++] = '.';
    n += digits(&tmp[n], ms % 1000U, 3U, '0');
    tmp[n++] = ']';
    tmp[n++] = ' ';
    for (size_t i = 0; i < len && i < LOG_LINE_MAX; i++) {
        tmp[n++] = line[i];
    }
    tmp[n++] = '\n';

    TX_DISABLE
    if (g_node_log.magic != LOG_MAGIC) {
        g_node_log.magic = LOG_MAGIC;
        g_node_log.size = LOG_SIZE;
    }
    uint32_t head = g_node_log.head;

    for (uint32_t i = 0; i < n; i++) {
        g_node_log.buf[(head + i) % LOG_SIZE] = tmp[i];
    }
    g_node_log.head = head + n;
    TX_RESTORE
}

/* ---- Time, identity ---- */

uint32_t node_millis(void)
{
    return (uint32_t)tx_time_get();             /* 1 kHz tick */
}

uint32_t node_id(void)
{
    return CAN_NODE_ID;
}

/* ---- App thread ---- */

static TX_THREAD app_thread;
static ULONG app_stack[APP_STACK_SIZE / sizeof(ULONG)];
static volatile bool in_user;                   /* inside user code (and not in node_sleep_ms) */
static volatile uint32_t user_since;            /* tick when it went in */

static struct node_can_msg rx_ring[RX_RING_LEN];        /* RX FIFO1 interrupt -> app thread */
static volatile uint32_t rx_head;
static volatile uint32_t rx_tail;
static volatile uint32_t rx_drops;
static uint32_t rx_drops_reported;
static uint32_t rx_drops_ms;

__attribute__((weak)) void user_on_can(const struct node_can_msg *msg)
{
    (void)msg;
}

/* The app's handler for node commands. Declared weak and never defined here, so it is NULL when the app has none: that
 * is what sets CAN_CAP_CMD in the heartbeat (a weak default function would always resolve and say "yes"). */
extern void user_on_command(const struct node_command *cmd) __attribute__((weak));

bool node_port_has_command_handler(void)
{
    return user_on_command != NULL;
}

/* Node commands: a second small ring (the public struct node_can_msg stays as it is), same single producer (the FIFO1
 * interrupt) and single consumer (the app thread) rules as rx_ring. The arrival tick of the latest command of each
 * channel is kept apart, for node_command_age_ms(). */
static struct node_command cmd_ring[CMD_RING_LEN];
static volatile uint32_t cmd_head;
static volatile uint32_t cmd_tail;
static volatile uint32_t cmd_drops;
static uint32_t cmd_drops_reported;
static uint32_t cmd_drops_ms;
static volatile uint32_t cmd_last_ms[NODE_COMMAND_CH_MAX + 1U];
static volatile uint32_t cmd_seen;              /* bit c set = a command has arrived on channel c */

static void user_enter(void)
{
    user_since = (uint32_t)tx_time_get();
    in_user = true;
}

bool node_app_stuck(void)
{
    return in_user && (uint32_t)((uint32_t)tx_time_get() - user_since) > APP_STUCK_MS;
}

void node_sleep_ms(uint32_t ms)
{
    /* Only the app thread counts as "in user code": a task sleeping must not touch the stuck detection. */
    bool was_in = in_user && tx_thread_identify() == &app_thread;

    if (was_in) {
        in_user = false;
    }
    if (ms == 0U) {
        tx_thread_relinquish();
    } else {
        tx_thread_sleep(MS_TO_TICKS(ms));
    }
    if (was_in) {
        user_enter();
    }
}

/* ISR: a node command for this node (the hardware filter has let it through, but check the node again). */
static void command_rx_isr(uint32_t id, const uint8_t *d)
{
    uint32_t ch = can_cmd_channel(id);
    uint32_t head = cmd_head;
    uint32_t next = (head + 1U) % CMD_RING_LEN;

    cmd_last_ms[ch] = (uint32_t)tx_time_get();  /* the age counts from arrival, also when the ring is full */
    __DMB();                                    /* the time before the "seen" bit: node_command_age_ms() reads in turn */
    cmd_seen |= 1UL << ch;
    if (next == cmd_tail) {
        cmd_drops++;
        return;
    }
    cmd_ring[head].channel = (uint8_t)ch;
    for (uint32_t i = 0; i < 8U; i++) {
        cmd_ring[head].data[i] = d[i];
    }
    __DMB();                                    /* the data must be written before the app sees the new head */
    cmd_head = next;
}

/* ISR: a message the app listens for (app channel data), or a command for this node. Everything else is dropped. */
void node_board_can_rx_isr(uint32_t id, uint32_t dlc, const uint8_t *d)
{
    uint32_t head = rx_head;
    uint32_t next = (head + 1U) % RX_RING_LEN;

    if (dlc != 8U) {
        return;
    }
    if (can_is_cmd_id(id)) {
        if (can_cmd_node(id) == CAN_NODE_ID) {
            command_rx_isr(id, d);
        }
        return;
    }
    if (!can_ch_is_data(id)) {
        return;
    }
    if (next == rx_tail) {
        rx_drops++;
        return;
    }
    rx_ring[head].from_node = (uint8_t)can_ch_id_node(id);
    rx_ring[head].channel = (uint8_t)can_ch_id_channel(id);
    for (uint32_t i = 0; i < 8U; i++) {
        rx_ring[head].data[i] = d[i];
    }
    __DMB();                                    /* the data must be written before the app sees the new head */
    rx_head = next;
}

uint32_t node_command_age_ms(uint32_t channel)
{
    uint32_t last, age;

    if (channel > NODE_COMMAND_CH_MAX || (cmd_seen & (1UL << channel)) == 0U) {
        return UINT32_MAX;
    }
    __DMB();                                    /* the "seen" bit first, then the time it stands for */
    last = cmd_last_ms[channel];
    age = node_millis() - last;                 /* the clock is read after the time, so it is never behind */
    return ((int32_t)age < 0) ? 0U : age;
}

static void rx_deliver(void)
{
    while (rx_tail != rx_head) {
        __DMB();                                /* read the data only after seeing the new head */
        struct node_can_msg m = rx_ring[rx_tail];

        __DMB();                                /* ... and finish reading it before the slot is given back */
        rx_tail = (rx_tail + 1U) % RX_RING_LEN;
        user_on_can(&m);
    }
    while (cmd_tail != cmd_head) {
        __DMB();
        struct node_command c = cmd_ring[cmd_tail];

        __DMB();
        cmd_tail = (cmd_tail + 1U) % CMD_RING_LEN;
        if (user_on_command != NULL) {
            user_on_command(&c);
        }
    }
    if (cmd_drops != cmd_drops_reported && (uint32_t)(node_millis() - cmd_drops_ms) >= 1000U) {
        node_log("CAN command queue full: %u commands lost", (unsigned)(cmd_drops - cmd_drops_reported));
        cmd_drops_reported = cmd_drops;
        cmd_drops_ms = node_millis();
    }
    if (rx_drops != rx_drops_reported && (uint32_t)(node_millis() - rx_drops_ms) >= 1000U) {
        node_log("CAN receive queue full: %u messages lost", (unsigned)(rx_drops - rx_drops_reported));
        rx_drops_reported = rx_drops;
        rx_drops_ms = node_millis();
    }
}

static void app_thread_entry(ULONG arg)
{
    ULONG period = MS_TO_TICKS(APP_LOOP_MS);
    ULONG next;

    (void)arg;
    node_log("app %s, node id %u", APP_NAME, (unsigned)CAN_NODE_ID);
    node_fault_log_last();
    if (node_fault_safe_mode()) {
        for (;;) {
            tx_thread_sleep(MS_TO_TICKS(1000U));
        }
    }

    user_enter();
    user_setup();
    in_user = false;

    next = tx_time_get() + period;
    for (;;) {
        ULONG now;

        user_enter();
        rx_deliver();
        user_loop();
        in_user = false;

        next += period;
        now = tx_time_get();
        if ((LONG)(next - now) <= 0) {          /* late: start the schedule again instead of catching up */
            next = now + period;
        }
        tx_thread_sleep(next - now);
    }
}

/* Cycle counter: pulse timestamps, SPI and I2C recovery delays. */
static void dwt_init(void)
{
    DCB->DEMCR |= DCB_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void node_delay_cycles(uint32_t n)
{
    uint32_t t0 = DWT->CYCCNT;

    while ((uint32_t)(DWT->CYCCNT - t0) < n) {
    }
}

/* ---- Background tasks and the lock ---- */

static TX_MUTEX user_lock;                      /* TX_INHERIT: a task holding it cannot block user_loop() for long */
static TX_THREAD task_thread[NODE_TASKS_MAX];
static char task_name[NODE_TASKS_MAX][TASK_NAME_LEN];
static void (*task_fn[NODE_TASKS_MAX])(void);
static uint32_t task_count;

uint32_t node_thread_slot(void)
{
    TX_THREAD *me = tx_thread_identify();

    for (uint32_t i = 0; i < task_count; i++) {
        if (me == &task_thread[i]) {
            return i + 1U;
        }
    }
    return 0;
}

void node_lock(void)
{
    (void)tx_mutex_get(&user_lock, TX_WAIT_FOREVER);
}

void node_unlock(void)
{
    (void)tx_mutex_put(&user_lock);
}

static void task_entry(ULONG i)
{
    task_fn[i]();                               /* returning is fine: the task just ends */
}

bool node_task_start(const char *name, void (*entry)(void))
{
    /* The stacks are only here, so the linker drops all of them when no app starts a task. */
    static ULONG stack[NODE_TASKS_MAX][TASK_STACK_SIZE / sizeof(ULONG)];
    uint32_t i;

    if (entry == NULL) {
        node_log("node_task_start: no function given");
        return false;
    }
    node_lock();
    i = task_count;
    if (i >= NODE_TASKS_MAX) {
        node_unlock();
        node_log("node_task_start: at most %u tasks", (unsigned)NODE_TASKS_MAX);
        return false;
    }
    for (uint32_t k = 0; k + 1U < TASK_NAME_LEN; k++) {
        task_name[i][k] = (name != NULL) ? name[k] : '\0';
        if (task_name[i][k] == '\0') {
            break;
        }
    }
    task_name[i][TASK_NAME_LEN - 1U] = '\0';
    task_fn[i] = entry;
    task_count = i + 1U;                        /* before the task can run: node_thread_slot() must know it */
    if (tx_thread_create(&task_thread[i], task_name[i], task_entry, i, stack[i], sizeof(stack[i]),
                         TASK_PRIORITY, TASK_PRIORITY, TASK_SLICE_TICKS, TX_AUTO_START) != TX_SUCCESS) {
        task_count = i;
        node_unlock();
        node_log("node_task_start: could not start the task");
        return false;
    }
    node_unlock();
    return true;
}

void node_app_create(void)
{
    dwt_init();
    if (tx_mutex_create(&user_lock, "lock", TX_INHERIT) != TX_SUCCESS) {
        Error_Handler();
    }
    node_pins_create();
    node_bus_create();
    if (tx_thread_create(&app_thread, "app", app_thread_entry, 0,
                         app_stack, sizeof(app_stack),
                         APP_PRIORITY, APP_PRIORITY,
                         TX_NO_TIME_SLICE, TX_AUTO_START) != TX_SUCCESS) {
        Error_Handler();
    }
}

/* ---- LED ---- */

static volatile bool led_owned;
static volatile bool led_want;

void node_led(bool on)
{
    led_want = on;
    led_owned = true;
    led_app_write(on);                          /* does nothing while a fault pattern is blinking */
}

void node_led_auto(void)
{
    led_owned = false;
}

bool node_led_owned(bool *on)
{
    *on = led_want;
    return led_owned;
}

/* ---- CAN ---- */

void node_port_can_send(uint32_t channel, const uint8_t data[8])
{
    node_sched_put_channel(channel, data);
}

void node_port_channel_added(uint32_t channel)
{
    (void)channel;                              /* the CAN thread sees the new registration by itself */
}

uint32_t node_port_lock(void)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    return primask;
}

void node_port_unlock(uint32_t primask)
{
    if (primask == 0U) {
        __enable_irq();
    }
}

extern char _sdata[], _ebss[];                  /* linker script: the static data of the image (.data and .bss) */

/* Flash (the image) or static data, and not inside the stack of the calling thread. Stacks of the base threads are
 * static arrays too, but a table cannot be in those: only the calling thread's own stack is a realistic mistake. */
bool node_port_is_static(const void *p, size_t len)
{
    uintptr_t a = (uintptr_t)p;
    uintptr_t e = a + len;
    const TX_THREAD *me = tx_thread_identify();

    if (e < a) {
        return false;
    }
    if (a >= FLASH_BASE && e <= FLASH_BASE + 0x10000U) {
        return true;
    }
    if (a < (uintptr_t)_sdata || e > (uintptr_t)_ebss) {
        return false;
    }
    if (me != NULL && a <= (uintptr_t)me->tx_thread_stack_end && e > (uintptr_t)me->tx_thread_stack_start) {
        return false;
    }
    return true;
}

bool node_can_listen(uint32_t from_node, uint32_t channel)
{
    if (from_node > CAN_NODE_ID_MAX || channel >= NODE_CHANNELS) {
        node_log("node_can_listen: the node must be 0..15 and the channel 0..31");
        return false;
    }
    if (from_node == CAN_NODE_ID) {
        node_log("node_can_listen: node %u is this node: you cannot listen to yourself", (unsigned)from_node);
        return false;
    }
    if (!can_if_listen_add(can_ch_data_id(channel, from_node))) {
        node_log("node_can_listen: at most %u channels", (unsigned)NODE_CAN_LISTEN_MAX);
        return false;
    }
    return true;
}
