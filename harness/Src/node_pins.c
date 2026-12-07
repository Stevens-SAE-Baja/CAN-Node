/*
 * Header J4 on the board: pins PB3..PB8 (node_pin_*), the pulse counter and SPI (bit-banged). The UART takes
 * PIN_CS0 / PIN_CS1 in node_bus.c, PWM takes pins in node_pwm.c. A pin has one use at a time (enum node_pin_use in node_board.h): the pin calls
 * claim it, so two features never fight over one pin, and the log says who has it.
 */
#include "main.h"
#include "node_api.h"
#include "node_board.h"
#include "tx_api.h"

#define COUNTER_MAX_GAP_US      500000U
#define COUNTER_LONG_MS         1000U           /* an edge this long after the last one is never "too close" */
#define COUNTER_ZERO_MS         2000U
#define SPI_HZ_MIN              10000U
#define SPI_HZ_MAX              1000000U

#define PIN_PORT    GPIOB

static const struct {
    uint16_t    bit;
    const char *name;
} pin_tab[NODE_PIN_COUNT] = {
    { GPIO_PIN_3, "PIN_SCK" },
    { GPIO_PIN_4, "PIN_MISO" },
    { GPIO_PIN_5, "PIN_MOSI" },
    { GPIO_PIN_6, "PIN_CS0" },
    { GPIO_PIN_7, "PIN_CS1" },
    { GPIO_PIN_8, "PIN_CS2" },
};

static const char *const use_name[] = { "nothing", "node_pin_mode()", "the pulse counter", "SPI", "the UART", "PWM" };

static struct {
    uint8_t use;                                /* enum node_pin_use */
    uint8_t configured;                         /* node_pin_mode() or SPI set it up: reading is allowed */
    uint8_t output;
} pin_st[NODE_PIN_COUNT];
static uint32_t pin_warned;                     /* bit per pin: its read / write complaint has been logged */
static bool bad_pin_warned;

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
        node_log("%s: %s", pin_tab[pin].name, what);
    }
}

/* Is the pin free for `use`? Logs why not. Does not take it. */
static bool pin_usable(uint32_t pin, enum node_pin_use use)
{
    if (pin_st[pin].use != PIN_FREE && pin_st[pin].use != use) {
        node_log("%s is already used by %s", pin_tab[pin].name, use_name[pin_st[pin].use]);
        return false;
    }
    return true;
}

bool node_pin_claim(enum node_pin pin, enum node_pin_use use)
{
    if (!pin_valid((uint32_t)pin) || !pin_usable((uint32_t)pin, use)) {
        return false;
    }
    pin_st[pin].use = (uint8_t)use;
    return true;
}

void node_pin_release(enum node_pin pin, enum node_pin_use use)
{
    if ((uint32_t)pin < NODE_PIN_COUNT && pin_st[pin].use == (uint8_t)use) {
        pin_st[pin].use = PIN_FREE;
    }
}

const char *node_pin_name(enum node_pin pin)
{
    return ((uint32_t)pin < NODE_PIN_COUNT) ? pin_tab[pin].name : "bad pin";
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
    if (!pin_valid((uint32_t)pin) || !pin_usable((uint32_t)pin, PIN_GPIO)) {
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
    pin_st[pin].use = PIN_GPIO;
    pin_st[pin].configured = 1;
    pin_st[pin].output = (mode == NODE_OUTPUT);
    return true;
}

void node_pin_write(enum node_pin pin, bool high)
{
    if (!pin_valid((uint32_t)pin)) {
        return;
    }
    if (pin_st[pin].use != PIN_GPIO || !pin_st[pin].output) {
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
    if (!pin_st[pin].configured) {
        pin_warn_once((uint32_t)pin, "read gives false, call node_pin_mode() first");
        return false;
    }
    return (PIN_PORT->IDR & pin_tab[pin].bit) != 0U;
}

bool node_pin_wait(enum node_pin pin, bool high, uint32_t timeout_ms)
{
    uint32_t t0 = node_millis();

    if (!pin_valid((uint32_t)pin)) {
        return false;
    }
    if (!pin_st[pin].configured) {
        pin_warn_once((uint32_t)pin, "wait gives false, call node_pin_mode() first");
        return false;
    }
    for (;;) {
        if (node_pin_read(pin) == high) {
            return true;
        }
        if ((uint32_t)(node_millis() - t0) >= timeout_ms) {
            return false;
        }
        node_sleep_ms(1U);
    }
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
void EXTI5_IRQHandler(void) { counter_edge(2); }
void EXTI6_IRQHandler(void) { counter_edge(3); }
void EXTI7_IRQHandler(void) { counter_edge(4); }
void EXTI8_IRQHandler(void) { counter_edge(5); }

bool node_counter_begin(enum node_pin pin, uint32_t min_gap_us)
{
    IRQn_Type irq;

    if (!pin_valid((uint32_t)pin) || !pin_usable((uint32_t)pin, PIN_COUNTER)) {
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
    pin_st[pin].use = PIN_COUNTER;
    pin_st[pin].configured = 1;
    pin_st[pin].output = 0;
    return true;
}

static bool counter_active(enum node_pin pin, const char *fn)
{
    if (!pin_valid((uint32_t)pin)) {
        return false;
    }
    if (pin_st[pin].use != PIN_COUNTER) {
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

/* ---- SPI: bit-banged, MSB first, SCK PB3, MISO PB4, MOSI PB5, one chip select per device ---- */

static TX_MUTEX spi_mutex;
static bool spi_bus_ready;
static struct {
    uint32_t half;                              /* cycle counts per half clock period, rounded up: hz is a maximum */
    uint8_t  mode;                              /* CPOL << 1 | CPHA */
    bool     begun;
} spi_dev[NODE_PIN_COUNT];

void node_pins_create(void)
{
    if (tx_mutex_create(&spi_mutex, "spi", TX_INHERIT) != TX_SUCCESS) {
        Error_Handler();
    }
}

bool node_spi_begin(enum node_pin cs, uint32_t hz, uint32_t mode)
{
    if (!pin_valid((uint32_t)cs)) {
        return false;
    }
    if (cs == PIN_SCK || cs == PIN_MISO || cs == PIN_MOSI) {
        node_log("%s is an SPI data pin: use PIN_CS0, PIN_CS1 or PIN_CS2 as chip select", pin_tab[cs].name);
        return false;
    }
    if (hz < SPI_HZ_MIN || hz > SPI_HZ_MAX || mode > 3U) {
        node_log("node_spi_begin: hz must be %u..%u and mode 0..3", (unsigned)SPI_HZ_MIN, (unsigned)SPI_HZ_MAX);
        return false;
    }
    if (!pin_usable((uint32_t)cs, PIN_SPI) || !pin_usable(PIN_SCK, PIN_SPI) || !pin_usable(PIN_MISO, PIN_SPI) ||
        !pin_usable(PIN_MOSI, PIN_SPI)) {
        return false;
    }
    (void)tx_mutex_get(&spi_mutex, TX_WAIT_FOREVER);
    if (!spi_bus_ready) {
        pin_set(PIN_SCK, (mode & 2U) != 0U);    /* the idle level of the first device; every transfer sets its own */
        pin_set(PIN_MOSI, false);
        pin_config(PIN_SCK, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL);
        pin_config(PIN_MOSI, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL);
        pin_config(PIN_MISO, GPIO_MODE_INPUT, GPIO_NOPULL);
        for (uint32_t p = PIN_SCK; p <= PIN_MOSI; p++) {
            pin_st[p].use = PIN_SPI;
            pin_st[p].configured = 1;
            pin_st[p].output = (p != PIN_MISO);
        }
        spi_bus_ready = true;
    }
    pin_set((uint32_t)cs, true);                /* chip select idles high */
    pin_config((uint32_t)cs, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL);
    pin_st[cs].use = PIN_SPI;
    pin_st[cs].configured = 1;
    pin_st[cs].output = 1;
    spi_dev[cs].half = (SystemCoreClock + 2U * hz - 1U) / (2U * hz);
    spi_dev[cs].mode = (uint8_t)mode;
    spi_dev[cs].begun = true;
    (void)tx_mutex_put(&spi_mutex);
    return true;
}

bool node_spi_transfer(enum node_pin cs, const uint8_t *tx, uint8_t *rx, size_t len)
{
    uint32_t half, cpol, cpha;

    if (!pin_valid((uint32_t)cs)) {
        return false;
    }
    if (!spi_dev[cs].begun) {
        node_log("node_spi_transfer: call node_spi_begin(%s) first", pin_tab[cs].name);
        return false;
    }
    half = spi_dev[cs].half;
    cpol = (spi_dev[cs].mode >> 1) & 1U;
    cpha = spi_dev[cs].mode & 1U;

    (void)tx_mutex_get(&spi_mutex, TX_WAIT_FOREVER);
    pin_set(PIN_SCK, cpol != 0U);               /* the clock must idle at this device's level before it is selected */
    node_delay_cycles(half);
    pin_set((uint32_t)cs, false);
    node_delay_cycles(half);
    for (size_t i = 0; i < len; i++) {
        uint32_t out = (tx != NULL) ? tx[i] : 0U;
        uint32_t in = 0;

        for (int bit = 7; bit >= 0; bit--) {
            bool o = ((out >> bit) & 1U) != 0U;

            if (cpha == 0U) {
                /* Data is out before the leading edge; the device sets its bit after the trailing edge, so reading
                 * just before the trailing edge is safe. */
                pin_set(PIN_MOSI, o);
                node_delay_cycles(half);
                pin_set(PIN_SCK, cpol == 0U);
                node_delay_cycles(half);
            } else {
                /* Both sides change their bit on the leading edge and read it on the trailing edge. */
                pin_set(PIN_SCK, cpol == 0U);
                pin_set(PIN_MOSI, o);
                node_delay_cycles(half);
            }
            in = (in << 1) | ((PIN_PORT->IDR & pin_tab[PIN_MISO].bit) != 0U ? 1U : 0U);
            pin_set(PIN_SCK, cpol != 0U);
            if (cpha != 0U) {
                node_delay_cycles(half);
            }
        }
        if (rx != NULL) {
            rx[i] = (uint8_t)in;
        }
    }
    node_delay_cycles(half);
    pin_set((uint32_t)cs, true);
    (void)tx_mutex_put(&spi_mutex);
    return true;
}
