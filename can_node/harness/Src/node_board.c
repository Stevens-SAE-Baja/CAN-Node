/*
 * The app API (harness/Inc/node_api.h) on the board: the app thread, log buffer, LED, CAN channels, header pins, pulse
 * counter, I2C, bit-banged SPI and the GPS / IMU readers. node_common.c (shared with the PC simulator) supplies
 * node_log and the CAN pack / unpack helpers on top of node_port_log_line() and node_port_can_send() below.
 *
 * The app thread runs at priority 20, below every base thread (wdg 12 is the next one up), so slow or stuck app code
 * cannot stop CAN, the firmware update or the watchdog. The pins PB3..PB8 (header J4) are driven with the HAL.
 */
#include "main.h"
#include "can_proto.h"
#include "node_api.h"
#include "node_port.h"
#include "node_board.h"
#include "tx_api.h"
#if CAN_NODE_GPS
#include "gps.h"
#endif
#if CAN_NODE_IMU
#include "imu.h"
#endif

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
#define APP_STUCK_MS            2000U
#define RX_RING_LEN             16U
#define LOG_MAGIC               0x4C4F4731U
#define LOG_SIZE                2048U           /* power of two */
#define LOG_LINE_MAX            119U            /* node_log cuts at this length */
#define I2C_TIMEOUT_MS          50U
#define I2C_TIMING              0x90F6687CUL    /* 100 kHz, PRESC 9 at 250 MHz: derivation in Core/Src/imu.c */
#define SPI_HZ                  300000U
#define COUNTER_MAX_GAP_US      500000U
#define COUNTER_LONG_MS         1000U           /* an edge this long after the last one is never "too close" */
#define COUNTER_ZERO_MS         2000U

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
    bool was_in = in_user;

    in_user = false;
    if (ms == 0U) {
        tx_thread_relinquish();
    } else {
        tx_thread_sleep(MS_TO_TICKS(ms));
    }
    if (was_in) {
        user_enter();
    }
}

/* ISR: a message the app listens for. Only the exact 8 byte frames of the app channels are of interest. */
void node_board_can_rx_isr(uint32_t id, uint32_t dlc, const uint8_t *d)
{
    uint32_t type = can_data_type(id);
    uint32_t head = rx_head;
    uint32_t next = (head + 1U) % RX_RING_LEN;

    if (dlc != 8U || type < CAN_DATA_USER_FIRST || type > CAN_DATA_USER_LAST) {
        return;
    }
    if (next == rx_tail) {
        rx_drops++;
        return;
    }
    rx_ring[head].from_node = (uint8_t)can_data_node(id);
    rx_ring[head].channel = (uint8_t)(type - CAN_DATA_USER_FIRST);
    for (uint32_t i = 0; i < 8U; i++) {
        rx_ring[head].data[i] = d[i];
    }
    __DMB();                                    /* the data must be written before the app sees the new head */
    rx_head = next;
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

static void delay_cycles(uint32_t n)
{
    uint32_t t0 = DWT->CYCCNT;

    while ((uint32_t)(DWT->CYCCNT - t0) < n) {
    }
}

void node_app_create(void)
{
    dwt_init();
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

void node_port_can_send(uint32_t channel, const uint8_t data[8], char layout)
{
    (void)layout;
    can_if_put(CAN_DATA_USER_FIRST + channel, data);
}

void node_port_telemetry_send(uint32_t type, const uint8_t data[8])
{
    can_if_put(type, data);
}

bool node_can_listen(uint32_t from_node, uint32_t channel)
{
    if (from_node > CAN_NODE_ID_MAX || channel >= NODE_CAN_CHANNELS) {
        node_log("node_can_listen: node must be 0..15 and channel 0..5");
        return false;
    }
    if (from_node == CAN_NODE_ID) {
        node_log("node_can_listen: node %u is this node: you cannot listen to yourself", (unsigned)from_node);
        return false;
    }
    if (!can_if_listen_add(can_data_id(CAN_DATA_USER_FIRST + channel, from_node))) {
        node_log("node_can_listen: at most %u channels", (unsigned)NODE_CAN_LISTEN_MAX);
        return false;
    }
    return true;
}

/* ---- GPS and IMU ---- */

bool node_gps_read(struct node_gps *out)
{
#if CAN_NODE_GPS
    struct gps_fix_snapshot s;

    gps_get_snapshot(&s);
    if (!s.fix_valid || !s.have_fix_ever || (uint32_t)(node_millis() - s.last_fix_ms) >= 3000U) {
        return false;
    }
    out->lat_deg = (double)s.lat_e7 / 1e7;
    out->lon_deg = (double)s.lon_e7 / 1e7;
    out->altitude_m = (float)s.alt_cm / 100.0f;
    out->speed_mps = (float)s.speed_mmps / 1000.0f;
    out->course_deg = (float)s.course_x100 / 100.0f;
    out->satellites = s.satellites;
    return true;
#else
    (void)out;
    return false;
#endif
}

bool node_imu_read(struct node_imu *out)
{
#if CAN_NODE_IMU
    struct imu_snapshot s;

    imu_get_snapshot(&s);
    if (s.state != IMU_STATE_RUNNING || s.accel_count == 0U) {
        return false;
    }
    for (uint32_t i = 0; i < 3U; i++) {
        out->accel[i] = (float)s.accel[i] * 0.01f;
        out->linear_accel[i] = (float)s.lin[i] * 0.01f;
        out->gyro[i] = (float)s.gyro[i] * 0.1f;
    }
    return true;
#else
    (void)out;
    return false;
#endif
}

/* ---- Pins PB3..PB8 on header J4 ---- */

enum pin_use { USE_NONE, USE_COUNTER, USE_SPI };

static const struct {
    uint16_t    bit;
    const char *name;
    const char *owner;                          /* which enabled driver owns the pin, or NULL */
} pin_tab[NODE_PIN_COUNT] = {
    { GPIO_PIN_3, "PIN_SCK",  NULL },
    { GPIO_PIN_4, "PIN_MISO", CAN_NODE_IMU ? "the IMU driver: set APP_USE_IMU OFF in app.cmake" : NULL },
    { GPIO_PIN_5, "PIN_MOSI", CAN_NODE_IMU ? "the IMU driver: set APP_USE_IMU OFF in app.cmake" : NULL },
    { GPIO_PIN_6, "PIN_CS0",  CAN_NODE_GPS ? "the GPS driver: set APP_USE_GPS OFF in app.cmake" : NULL },
    { GPIO_PIN_7, "PIN_CS1",  CAN_NODE_GPS ? "the GPS driver: set APP_USE_GPS OFF in app.cmake" : NULL },
    { GPIO_PIN_8, "PIN_CS2",  NULL },
};

static struct {
    uint8_t configured;                         /* node_pin_mode() or a counter / SPI claimed it */
    uint8_t output;
    uint8_t use;
} pin_st[NODE_PIN_COUNT];
static uint32_t pin_warned;                     /* bit per pin: its read / write complaint has been logged */
static bool bad_pin_warned;

#define PIN_PORT    GPIOB

static bool pin_valid(uint32_t pin)
{
    if (pin < NODE_PIN_COUNT) {
        return true;
    }
    if (!bad_pin_warned) {
        bad_pin_warned = true;
        node_log("bad pin number %u", (unsigned)pin);
    }
    return false;
}

static void pin_warn_once(uint32_t pin, const char *what)
{
    if ((pin_warned & (1UL << pin)) == 0U) {
        pin_warned |= 1UL << pin;
        if (pin_tab[pin].owner != NULL) {
            node_log("%s is used by %s", pin_tab[pin].name, pin_tab[pin].owner);
        } else {
            node_log("%s: %s", pin_tab[pin].name, what);
        }
    }
}

/* Can the app take this pin for `use`? Logs why not. */
static bool pin_claim_ok(uint32_t pin, enum pin_use use)
{
    if (pin_tab[pin].owner != NULL) {
        node_log("%s is used by %s", pin_tab[pin].name, pin_tab[pin].owner);
        return false;
    }
    if (pin_st[pin].use != USE_NONE && pin_st[pin].use != use) {
        node_log("%s is already used by a %s", pin_tab[pin].name, pin_st[pin].use == USE_SPI ? "SPI bus" : "pulse counter");
        return false;
    }
    return true;
}

static void pin_config(uint32_t pin, uint32_t mode, uint32_t pull)
{
    GPIO_InitTypeDef g = {0};

    __HAL_RCC_GPIOB_CLK_ENABLE();
    g.Pin = pin_tab[pin].bit;
    g.Mode = mode;
    g.Pull = pull;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(PIN_PORT, &g);
}

static void pin_set(uint32_t pin, bool high)
{
    PIN_PORT->BSRR = high ? (uint32_t)pin_tab[pin].bit : ((uint32_t)pin_tab[pin].bit << 16);
}

bool node_pin_mode(enum node_pin pin, enum node_pin_mode mode)
{
    if (!pin_valid((uint32_t)pin)) {
        return false;
    }
    if (!pin_claim_ok((uint32_t)pin, USE_NONE)) {          /* also refuses a pin a counter or SPI is using */
        return false;
    }
    switch (mode) {
    case NODE_INPUT:
        pin_config(pin, GPIO_MODE_INPUT, GPIO_NOPULL);
        break;
    case NODE_INPUT_PULLUP:
        pin_config(pin, GPIO_MODE_INPUT, GPIO_PULLUP);
        break;
    case NODE_INPUT_PULLDOWN:
        pin_config(pin, GPIO_MODE_INPUT, GPIO_PULLDOWN);
        break;
    case NODE_OUTPUT:
        pin_config(pin, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL);
        break;
    default:
        node_log("%s: unknown pin mode", pin_tab[pin].name);
        return false;
    }
    pin_st[pin].configured = 1;
    pin_st[pin].output = (mode == NODE_OUTPUT);
    return true;
}

void node_pin_write(enum node_pin pin, bool high)
{
    if (!pin_valid((uint32_t)pin)) {
        return;
    }
    if (pin_tab[pin].owner != NULL || !pin_st[pin].output || pin_st[pin].use != USE_NONE) {
        pin_warn_once((uint32_t)pin, "write ignored, call node_pin_mode(pin, NODE_OUTPUT) first");
        return;
    }
    pin_set((uint32_t)pin, high);
}

bool node_pin_read(enum node_pin pin)
{
    if (!pin_valid((uint32_t)pin)) {
        return false;
    }
    if (pin_tab[pin].owner != NULL || !pin_st[pin].configured) {
        pin_warn_once((uint32_t)pin, "read gives false, call node_pin_mode() first");
        return false;
    }
    return (PIN_PORT->IDR & pin_tab[pin].bit) != 0U;
}

/* ---- Pulse counter: EXTI lines 3..8 = PB3..PB8, falling edge, timestamps from the cycle counter ---- */

static struct {
    volatile uint32_t edges;                    /* accepted edges since begin */
    volatile uint32_t first_t, first_ms;        /* the first edge */
    volatile uint32_t last_t, last_ms;          /* the latest edge: DWT cycles and HAL ms */
    uint32_t gap_cycles;                        /* edges closer than this are bounce */
    uint32_t ref_edges, ref_t, ref_ms;          /* node_counter_hz(): the edge the last call ended on */
    bool     ref_valid;
    float    hz;                                /* last measured rate */
} ctr[NODE_PIN_COUNT];

static void counter_edge(uint32_t pin)
{
    uint32_t bit = 1UL << (pin + 3U);
    uint32_t t, ms;

    if ((EXTI->FPR1 & bit) == 0U) {
        return;
    }
    EXTI->FPR1 = bit;
    t = DWT->CYCCNT;
    ms = HAL_GetTick();
    /* The cycle counter wraps every 17 s: after a long pause only the ms count can tell this edge is not bounce. */
    if (ctr[pin].edges != 0U && (uint32_t)(ms - ctr[pin].last_ms) < COUNTER_LONG_MS &&
        (uint32_t)(t - ctr[pin].last_t) < ctr[pin].gap_cycles) {
        return;
    }
    if (ctr[pin].edges == 0U) {
        ctr[pin].first_t = t;
        ctr[pin].first_ms = ms;
    }
    ctr[pin].last_t = t;
    ctr[pin].last_ms = ms;
    ctr[pin].edges++;
}

void EXTI3_IRQHandler(void) { counter_edge(0); }
void EXTI4_IRQHandler(void) { counter_edge(1); }
#if !CAN_NODE_IMU
void EXTI5_IRQHandler(void) { counter_edge(2); }        /* with the IMU on, imu.c owns this one (INT) */
#endif
void EXTI6_IRQHandler(void) { counter_edge(3); }
void EXTI7_IRQHandler(void) { counter_edge(4); }
void EXTI8_IRQHandler(void) { counter_edge(5); }

bool node_counter_begin(enum node_pin pin, uint32_t min_gap_us)
{
    IRQn_Type irq;

    if (!pin_valid((uint32_t)pin) || !pin_claim_ok((uint32_t)pin, USE_COUNTER)) {
        return false;
    }
    if (min_gap_us > COUNTER_MAX_GAP_US) {
        node_log("node_counter_begin: min_gap_us can be at most %u", (unsigned)COUNTER_MAX_GAP_US);
        return false;
    }
    irq = (IRQn_Type)((uint32_t)EXTI3_IRQn + (uint32_t)pin);
    HAL_NVIC_DisableIRQ(irq);
    for (uint32_t i = 0; i < sizeof(ctr[0]); i++) {
        ((volatile uint8_t *)&ctr[pin])[i] = 0;
    }
    ctr[pin].gap_cycles = min_gap_us * (SystemCoreClock / 1000000U);
    pin_config((uint32_t)pin, GPIO_MODE_IT_FALLING, GPIO_PULLUP);
    EXTI->FPR1 = 1UL << ((uint32_t)pin + 3U);
    HAL_NVIC_SetPriority(irq, 7, 0);
    HAL_NVIC_EnableIRQ(irq);
    pin_st[pin].use = USE_COUNTER;
    pin_st[pin].configured = 1;
    pin_st[pin].output = 0;
    return true;
}

static bool counter_active(enum node_pin pin, const char *fn)
{
    if (!pin_valid((uint32_t)pin)) {
        return false;
    }
    if (pin_st[pin].use != USE_COUNTER) {
        pin_warn_once((uint32_t)pin, fn);
        return false;
    }
    return true;
}

uint32_t node_counter_read(enum node_pin pin)
{
    if (!counter_active(pin, "node_counter_begin() first")) {
        return 0;
    }
    return ctr[pin].edges;
}

float node_counter_hz(enum node_pin pin)
{
    uint32_t e, lt, lms, ft, fms, now_t, now_ms, de;
    float f = (float)SystemCoreClock;
    TX_INTERRUPT_SAVE_AREA

    if (!counter_active(pin, "node_counter_begin() first")) {
        return 0.0f;
    }
    TX_DISABLE
    e = ctr[pin].edges;
    lt = ctr[pin].last_t;
    lms = ctr[pin].last_ms;
    ft = ctr[pin].first_t;
    fms = ctr[pin].first_ms;
    now_t = DWT->CYCCNT;
    now_ms = HAL_GetTick();
    TX_RESTORE

    if (e == 0U) {
        return 0.0f;
    }
    if (!ctr[pin].ref_valid) {                  /* measure from the first edge: one edge alone says nothing */
        ctr[pin].ref_valid = true;
        ctr[pin].ref_edges = 1U;
        ctr[pin].ref_t = ft;
        ctr[pin].ref_ms = fms;
    }
    de = e - ctr[pin].ref_edges;
    if (de != 0U) {
        /* de intervals between the last edge of the previous call and the last edge now */
        uint32_t dms = lms - ctr[pin].ref_ms;
        uint32_t dt = lt - ctr[pin].ref_t;

        if (dms >= 8000U) {                     /* too long for the cycle counter: use ms */
            ctr[pin].hz = (float)de * 1000.0f / (float)dms;
        } else if (dt != 0U) {
            ctr[pin].hz = (float)de * f / (float)dt;
        }
        ctr[pin].ref_edges = e;
        ctr[pin].ref_t = lt;
        ctr[pin].ref_ms = lms;
    }
    if ((uint32_t)(now_ms - lms) >= COUNTER_ZERO_MS) {
        return 0.0f;
    }
    {   /* without a new edge the rate cannot be higher than one pulse per time since the last one */
        uint32_t since = now_t - lt;
        float limit = (since != 0U) ? f / (float)since : ctr[pin].hz;

        return (ctr[pin].hz < limit) ? ctr[pin].hz : limit;
    }
}

/* ---- SPI: bit-banged, mode 0, MSB first, SCK PB3, MISO PB4, MOSI PB5 ---- */

static bool spi_ready;
static uint32_t spi_cs_mask;

bool node_spi_begin(enum node_pin cs)
{
    if (!pin_valid((uint32_t)cs)) {
        return false;
    }
    if (CAN_NODE_IMU) {
        node_log("SPI needs PIN_MISO and PIN_MOSI: set APP_USE_IMU OFF in app.cmake");
        return false;
    }
    if (cs == PIN_SCK || cs == PIN_MISO || cs == PIN_MOSI) {
        node_log("%s is an SPI data pin: use PIN_CS0, PIN_CS1 or PIN_CS2 as chip select", pin_tab[cs].name);
        return false;
    }
    if (!pin_claim_ok((uint32_t)cs, USE_SPI) || !pin_claim_ok(PIN_SCK, USE_SPI) ||
        !pin_claim_ok(PIN_MISO, USE_SPI) || !pin_claim_ok(PIN_MOSI, USE_SPI)) {
        return false;
    }
    if (!spi_ready) {
        pin_set(PIN_SCK, false);
        pin_set(PIN_MOSI, false);
        pin_config(PIN_SCK, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL);
        pin_config(PIN_MOSI, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL);
        pin_config(PIN_MISO, GPIO_MODE_INPUT, GPIO_NOPULL);
        for (uint32_t p = PIN_SCK; p <= PIN_MOSI; p++) {
            pin_st[p].use = USE_SPI;
            pin_st[p].configured = 1;
            pin_st[p].output = (p != PIN_MISO);
        }
        spi_ready = true;
    }
    pin_set((uint32_t)cs, true);                /* chip select idles high */
    pin_config((uint32_t)cs, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL);
    pin_st[cs].use = USE_SPI;
    pin_st[cs].configured = 1;
    pin_st[cs].output = 1;
    spi_cs_mask |= 1UL << (uint32_t)cs;
    return true;
}

bool node_spi_transfer(enum node_pin cs, const uint8_t *tx, uint8_t *rx, size_t len)
{
    uint32_t half = SystemCoreClock / (2U * SPI_HZ);

    if (!pin_valid((uint32_t)cs)) {
        return false;
    }
    if ((spi_cs_mask & (1UL << (uint32_t)cs)) == 0U) {
        node_log("node_spi_transfer: call node_spi_begin(%s) first", pin_tab[cs].name);
        return false;
    }
    pin_set((uint32_t)cs, false);
    delay_cycles(half);
    for (size_t i = 0; i < len; i++) {
        uint32_t out = (tx != NULL) ? tx[i] : 0U;
        uint32_t in = 0;

        for (int bit = 7; bit >= 0; bit--) {
            pin_set(PIN_MOSI, ((out >> bit) & 1U) != 0U);
            delay_cycles(half);                 /* data setup while SCK is low */
            pin_set(PIN_SCK, true);
            delay_cycles(half);
            in = (in << 1) | ((PIN_PORT->IDR & pin_tab[PIN_MISO].bit) != 0U ? 1U : 0U);
            pin_set(PIN_SCK, false);
        }
        if (rx != NULL) {
            rx[i] = (uint8_t)in;
        }
    }
    delay_cycles(half);
    pin_set((uint32_t)cs, true);
    return true;
}

/* ---- I2C2 on header J5 (only when the IMU driver, which owns the bus, is off) ---- */

#if !CAN_NODE_IMU
void HAL_I2C_MspInit(I2C_HandleTypeDef *h)
{
    if (h->Instance == I2C2) {
        GPIO_InitTypeDef gpio = {0};

        __HAL_RCC_I2C2_CLK_ENABLE();
        IMU_I2C_GPIO_CLK_ENABLE();
        gpio.Pin = IMU_I2C_SCL_PIN | IMU_I2C_SDA_PIN;
        gpio.Mode = GPIO_MODE_AF_OD;
        gpio.Pull = GPIO_NOPULL;                /* pull-ups are on the board */
        gpio.Speed = GPIO_SPEED_FREQ_LOW;
        gpio.Alternate = IMU_I2C_AF;
        HAL_GPIO_Init(IMU_I2C_PORT, &gpio);
    }
}

static I2C_HandleTypeDef hi2c;
static bool i2c_ready;
static bool i2c_nobegin_warned;
static bool i2c_warned;
static uint32_t i2c_warn_ms;

/* At most one I2C complaint per second. */
static bool i2c_may_warn(void)
{
    if (i2c_warned && (uint32_t)(node_millis() - i2c_warn_ms) < 1000U) {
        return false;
    }
    i2c_warned = true;
    i2c_warn_ms = node_millis();
    return true;
}

static void delay_us(uint32_t us)
{
    delay_cycles(us * (SystemCoreClock / 1000000U));
}

/* A slave that lost count of the clocks can hold SDA low for ever: clock it out (up to 9 SCL pulses), then STOP. */
static void i2c_bus_release(void)
{
    GPIO_InitTypeDef gpio = {0};

    IMU_I2C_GPIO_CLK_ENABLE();
    HAL_GPIO_WritePin(IMU_I2C_PORT, IMU_I2C_SCL_PIN | IMU_I2C_SDA_PIN, GPIO_PIN_SET);
    gpio.Pin = IMU_I2C_SCL_PIN | IMU_I2C_SDA_PIN;
    gpio.Mode = GPIO_MODE_OUTPUT_OD;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(IMU_I2C_PORT, &gpio);
    delay_us(5);
    for (uint32_t i = 0; i < 9U && HAL_GPIO_ReadPin(IMU_I2C_PORT, IMU_I2C_SDA_PIN) == GPIO_PIN_RESET; i++) {
        HAL_GPIO_WritePin(IMU_I2C_PORT, IMU_I2C_SCL_PIN, GPIO_PIN_RESET);
        delay_us(5);
        HAL_GPIO_WritePin(IMU_I2C_PORT, IMU_I2C_SCL_PIN, GPIO_PIN_SET);
        delay_us(5);
    }
    HAL_GPIO_WritePin(IMU_I2C_PORT, IMU_I2C_SDA_PIN, GPIO_PIN_RESET);      /* STOP: SDA rises while SCL is high */
    delay_us(5);
    HAL_GPIO_WritePin(IMU_I2C_PORT, IMU_I2C_SCL_PIN, GPIO_PIN_SET);
    delay_us(5);
    HAL_GPIO_WritePin(IMU_I2C_PORT, IMU_I2C_SDA_PIN, GPIO_PIN_SET);
    delay_us(5);
}

static bool i2c_start(void)
{
    RCC_PeriphCLKInitTypeDef pclk = {0};

    if (i2c_ready) {
        (void)HAL_I2C_DeInit(&hi2c);
        i2c_ready = false;
    }
    i2c_bus_release();
    pclk.PeriphClockSelection = RCC_PERIPHCLK_I2C2;
    pclk.I2c2ClockSelection = RCC_I2C2CLKSOURCE_PCLK1;
    if (HAL_RCCEx_PeriphCLKConfig(&pclk) != HAL_OK) {
        return false;
    }
    hi2c.Instance = I2C2;
    hi2c.Init.Timing = I2C_TIMING;
    hi2c.Init.OwnAddress1 = 0;
    hi2c.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    hi2c.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c.Init.OwnAddress2 = 0;
    hi2c.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
    hi2c.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
    if (HAL_I2C_Init(&hi2c) != HAL_OK ||
        HAL_I2CEx_ConfigAnalogFilter(&hi2c, I2C_ANALOGFILTER_ENABLE) != HAL_OK ||
        HAL_I2CEx_ConfigDigitalFilter(&hi2c, 0) != HAL_OK) {
        return false;
    }
    i2c_ready = true;
    return true;
}

bool node_i2c_begin(void)
{
    if (!i2c_start()) {
        node_log("I2C: could not start the bus");
        return false;
    }
    return true;
}

static bool i2c_check(uint8_t addr, size_t len)
{
    if (!i2c_ready) {
        if (!i2c_nobegin_warned) {
            i2c_nobegin_warned = true;
            node_log("I2C: call node_i2c_begin() first");
        }
        return false;
    }
    if (addr > 0x7FU || len > 0xFFFFU) {
        if (i2c_may_warn()) {
            node_log("I2C: the address is 7 bits (0..0x7F) and at most 65535 bytes at a time");
        }
        return false;
    }
    return true;
}

/* A NACK just means nobody is there; anything else leaves the bus in doubt, so reset it. */
static bool i2c_done(HAL_StatusTypeDef rc, uint8_t addr)
{
    uint32_t err;

    if (rc == HAL_OK) {
        return true;
    }
    err = hi2c.ErrorCode;
    if (rc == HAL_ERROR && (err & HAL_I2C_ERROR_AF) != 0U && (err & ~HAL_I2C_ERROR_AF) == 0U) {
        if (i2c_may_warn()) {
            node_log("I2C: no answer from address 0x%02x", (unsigned)addr);
        }
    } else {
        if (i2c_may_warn()) {
            node_log("I2C: bus error talking to 0x%02x, bus reset", (unsigned)addr);
        }
        (void)i2c_start();
    }
    return false;
}

bool node_i2c_write(uint8_t addr, const uint8_t *data, size_t len)
{
    if (!i2c_check(addr, len)) {
        return false;
    }
    if (len == 0U) {                            /* address only: is anybody there? */
        return i2c_done(HAL_I2C_IsDeviceReady(&hi2c, (uint16_t)(addr << 1), 1, I2C_TIMEOUT_MS), addr);
    }
    return i2c_done(HAL_I2C_Master_Transmit(&hi2c, (uint16_t)(addr << 1), (uint8_t *)(uintptr_t)data, (uint16_t)len,
                                            I2C_TIMEOUT_MS), addr);
}

bool node_i2c_read(uint8_t addr, uint8_t *data, size_t len)
{
    if (!i2c_check(addr, len) || len == 0U) {
        return false;
    }
    return i2c_done(HAL_I2C_Master_Receive(&hi2c, (uint16_t)(addr << 1), data, (uint16_t)len, I2C_TIMEOUT_MS), addr);
}

bool node_i2c_write_reg(uint8_t addr, uint8_t reg, uint8_t value)
{
    uint8_t buf[2] = { reg, value };

    return node_i2c_write(addr, buf, sizeof(buf));
}

bool node_i2c_read_regs(uint8_t addr, uint8_t first_reg, uint8_t *data, size_t len)
{
    if (!i2c_check(addr, len) || len == 0U) {
        return false;
    }
    return i2c_done(HAL_I2C_Mem_Read(&hi2c, (uint16_t)(addr << 1), first_reg, I2C_MEMADD_SIZE_8BIT, data,
                                     (uint16_t)len, I2C_TIMEOUT_MS), addr);
}

#else   /* IMU on: it owns I2C2 */

static bool i2c_warned;

bool node_i2c_begin(void)
{
    node_log("I2C needs the IMU driver off: set APP_USE_IMU OFF in app.cmake");
    return false;
}

static bool i2c_refuse(void)
{
    if (!i2c_warned) {
        i2c_warned = true;
        node_log("I2C: call node_i2c_begin() first (it needs APP_USE_IMU OFF)");
    }
    return false;
}

bool node_i2c_write(uint8_t addr, const uint8_t *data, size_t len)
{
    (void)addr; (void)data; (void)len;
    return i2c_refuse();
}

bool node_i2c_read(uint8_t addr, uint8_t *data, size_t len)
{
    (void)addr; (void)data; (void)len;
    return i2c_refuse();
}

bool node_i2c_write_reg(uint8_t addr, uint8_t reg, uint8_t value)
{
    (void)addr; (void)reg; (void)value;
    return i2c_refuse();
}

bool node_i2c_read_regs(uint8_t addr, uint8_t first_reg, uint8_t *data, size_t len)
{
    (void)addr; (void)first_reg; (void)data; (void)len;
    return i2c_refuse();
}
#endif
