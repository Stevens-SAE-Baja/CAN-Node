/*
 * GPS receiver on USART1 (see gps.h). 9600 8N1, PCLK2 kernel clock, FIFO mode off. PB6 = TX, PB7 = RX (AF7).
 *
 * ISR -> thread: USART1_IRQHandler drains RDR into a single-producer / single-consumer byte ring (ISR writes
 * head, thread writes tail) and counts line errors. The ISR never calls ThreadX services. The thread is the only
 * TX context, assembles and decodes NMEA, and publishes the result into g_gps in a TX_DISABLE section.
 */
#include "gps.h"
#include "tx_api.h"

#define GPS_THREAD_STACK_SIZE   2048U
#define GPS_THREAD_PRIORITY     11U

#define GPS_IRQ_PRIORITY        6U
#define GPS_BAUD                9600U
#define RX_RING_SIZE            512U    /* power of two */
#define LINE_MAX_LEN            96U
#define MAX_FIELDS              24U
#define BOOT_DELAY_MS           1000U
#define POLL_MS                 10U
#define SILENT_MS               5000U
#define CFG_RESEND_MS           30000U
#define TX_TIMEOUT_MS           100U

#define MS_TO_TICKS(ms)  ((ULONG)(((ms) * TX_TIMER_TICKS_PER_SECOND) / 1000UL))

volatile struct gps_status g_gps = { .magic = GPS_STATUS_MAGIC };

static UART_HandleTypeDef huart;

static volatile uint32_t last_fix_ms;       /* uptime ms of the last RMC with a valid fix (written in TX_DISABLE) */
static volatile uint32_t have_fix_ever;

static uint8_t rx_ring[RX_RING_SIZE];
static volatile uint16_t ring_head;         /* written by the ISR */
static volatile uint16_t ring_tail;         /* written by the thread */

static TX_THREAD gps_thread;
static ULONG gps_thread_stack[GPS_THREAD_STACK_SIZE / sizeof(ULONG)];

void HAL_UART_MspInit(UART_HandleTypeDef *h)
{
    if (h->Instance == USART1) {
        GPIO_InitTypeDef gpio = {0};

        __HAL_RCC_USART1_CLK_ENABLE();
        GPS_UART_GPIO_CLK_ENABLE();

        gpio.Pin = GPS_UART_TX_PIN;
        gpio.Mode = GPIO_MODE_AF_PP;
        gpio.Pull = GPIO_NOPULL;
        gpio.Speed = GPIO_SPEED_FREQ_LOW;
        gpio.Alternate = GPS_UART_AF;
        HAL_GPIO_Init(GPS_UART_PORT, &gpio);

        gpio.Pin = GPS_UART_RX_PIN;         /* line idles high; keeps it defined if the GPS is unplugged */
        gpio.Pull = GPIO_PULLUP;
        HAL_GPIO_Init(GPS_UART_PORT, &gpio);
    }
}

static uint32_t uptime_ms(void)
{
    ULONG t = tx_time_get();

    return (uint32_t)(t / TX_TIMER_TICKS_PER_SECOND) * 1000U +
           (uint32_t)(t % TX_TIMER_TICKS_PER_SECOND) * 1000U / TX_TIMER_TICKS_PER_SECOND;
}

/* ---- RX interrupt ---- */

void USART1_IRQHandler(void)
{
    uint32_t isr = USART1->ISR;
    uint32_t err = isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE);

    if (err != 0U) {
        uint32_t icr = 0;

        if ((err & USART_ISR_ORE) != 0U) {
            icr |= USART_ICR_ORECF;
            g_gps.ore_errors++;
        }
        if ((err & USART_ISR_FE) != 0U) {
            icr |= USART_ICR_FECF;
            g_gps.fe_errors++;
        }
        if ((err & USART_ISR_NE) != 0U) {
            icr |= USART_ICR_NECF;
            g_gps.ne_errors++;
        }
        if ((err & USART_ISR_PE) != 0U) {
            icr |= USART_ICR_PECF;
        }
        USART1->ICR = icr;
    }

    while ((USART1->ISR & USART_ISR_RXNE_RXFNE) != 0U) {
        uint8_t b = (uint8_t)USART1->RDR;       /* reading RDR clears RXNE */
        uint16_t head = ring_head;
        uint16_t next = (uint16_t)((head + 1U) & (RX_RING_SIZE - 1U));

        g_gps.rx_bytes++;
        if (next == ring_tail) {
            g_gps.ring_drops++;
            continue;
        }
        rx_ring[head] = b;
        __DMB();
        ring_head = next;
    }
}

/* ---- configuration ---- */

static uint32_t gps_init(void)
{
    RCC_PeriphCLKInitTypeDef pclk = {0};

    pclk.PeriphClockSelection = RCC_PERIPHCLK_USART1;
    pclk.Usart1ClockSelection = RCC_USART1CLKSOURCE_PCLK2;
    if (HAL_RCCEx_PeriphCLKConfig(&pclk) != HAL_OK) {
        return GPS_INIT_ERR_CLOCK;
    }

    huart.Instance = USART1;
    huart.Init.BaudRate = GPS_BAUD;
    huart.Init.WordLength = UART_WORDLENGTH_8B;
    huart.Init.StopBits = UART_STOPBITS_1;
    huart.Init.Parity = UART_PARITY_NONE;
    huart.Init.Mode = UART_MODE_TX_RX;
    huart.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart.Init.OverSampling = UART_OVERSAMPLING_16;
    huart.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
    huart.Init.ClockPrescaler = UART_PRESCALER_DIV1;
    if (HAL_UART_Init(&huart) != HAL_OK || HAL_UARTEx_DisableFifoMode(&huart) != HAL_OK) {
        return GPS_INIT_ERR_HAL;
    }

    HAL_NVIC_SetPriority(USART1_IRQn, GPS_IRQ_PRIORITY, 0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
    SET_BIT(USART1->CR3, USART_CR3_EIE);
    SET_BIT(USART1->CR1, USART_CR1_RXNEIE_RXFNEIE);
    return GPS_INIT_OK;
}

/* Send "$<body>*XX\r\n" (thread context only). */
static void send_pmtk(const char *body)
{
    static const char hex[] = "0123456789ABCDEF";
    uint8_t buf[LINE_MAX_LEN];
    uint32_t n = 0;
    uint8_t cs = 0;

    buf[n++] = '$';
    while (*body != '\0' && n < LINE_MAX_LEN - 6U) {
        cs ^= (uint8_t)*body;
        buf[n++] = (uint8_t)*body++;
    }
    buf[n++] = '*';
    buf[n++] = (uint8_t)hex[cs >> 4];
    buf[n++] = (uint8_t)hex[cs & 0xFU];
    buf[n++] = '\r';
    buf[n++] = '\n';
    (void)HAL_UART_Transmit(&huart, buf, (uint16_t)n, TX_TIMEOUT_MS);
}

static void send_config(void)
{
    /* GLL 0, RMC 1, VTG 0, GGA 1, GSA 0, GSV 0, rest 0 */
    send_pmtk("PMTK314,0,1,0,1,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0");
    send_pmtk("PMTK220,1000");
}

/* ---- NMEA parsing (integer only) ---- */

/* "[-]ddd[.fff]" -> value * 10^scale_digits (extra fraction digits truncated). 0 on empty / invalid. */
static int parse_fixed(const char *s, uint32_t scale_digits, int32_t *out)
{
    int64_t v = 0;
    uint32_t frac = 0;
    int neg = 0, digits = 0;

    if (*s == '-') {
        neg = 1;
        s++;
    }
    while (*s >= '0' && *s <= '9') {
        v = v * 10 + (*s++ - '0');
        digits++;
        if (v > 0x7FFFFFFFLL) {
            return 0;
        }
    }
    if (*s == '.') {
        s++;
        while (*s >= '0' && *s <= '9') {
            if (frac < scale_digits) {
                v = v * 10 + (*s - '0');
                frac++;
            }
            s++;
            digits++;
        }
    }
    if (digits == 0 || *s != '\0') {
        return 0;
    }
    for (; frac < scale_digits; frac++) {
        v *= 10;
    }
    if (v > 0x7FFFFFFFLL) {
        return 0;
    }
    *out = neg ? -(int32_t)v : (int32_t)v;
    return 1;
}

/* "dddmm.mmmm" (deg_digits = 2 or 3) + hemisphere letter -> degrees * 1e7. 0 on empty / invalid. */
static int parse_coord(const char *s, uint32_t deg_digits, char hemi, int32_t *out)
{
    int64_t whole = 0, frac = 0, minutes_e7, deg, e7;
    uint32_t nint = 0, nfrac = 0;

    while (*s >= '0' && *s <= '9') {
        whole = whole * 10 + (*s++ - '0');
        nint++;
    }
    if (nint != deg_digits + 2U) {
        return 0;
    }
    if (*s == '.') {
        s++;
        while (*s >= '0' && *s <= '9') {
            if (nfrac < 7U) {                   /* 1e-7 minute resolution is far below GPS accuracy */
                frac = frac * 10 + (*s - '0');
                nfrac++;
            }
            s++;
        }
    }
    if (*s != '\0') {
        return 0;
    }
    for (; nfrac < 7U; nfrac++) {
        frac *= 10;
    }
    deg = whole / 100;
    minutes_e7 = (whole % 100) * 10000000LL + frac;
    if (minutes_e7 >= 600000000LL || deg > ((deg_digits == 2U) ? 90 : 180)) {
        return 0;
    }
    e7 = deg * 10000000LL + minutes_e7 / 60;
    if (hemi == 'S' || hemi == 'W') {
        e7 = -e7;
    } else if (hemi != 'N' && hemi != 'E') {
        return 0;
    }
    *out = (int32_t)e7;
    return 1;
}

static int hex_val(char c)
{
    if (c >= '0' && c <= '9') {
        return c - '0';
    }
    if (c >= 'A' && c <= 'F') {
        return c - 'A' + 10;
    }
    if (c >= 'a' && c <= 'f') {
        return c - 'a' + 10;
    }
    return -1;
}

static void handle_rmc(char *const *f, uint32_t nf, uint32_t now)
{
    int32_t t = 0, lat = 0, lon = 0, spd = 0, crs = 0, date = 0;
    int have_t, have_pos, have_spd, have_crs, have_date, active;
    TX_INTERRUPT_SAVE_AREA

    if (nf < 10U) {
        return;
    }
    active = (f[2][0] == 'A');
    have_t = parse_fixed(f[1], 3, &t);
    have_pos = parse_coord(f[3], 2, f[4][0], &lat) && parse_coord(f[5], 3, f[6][0], &lon);
    have_spd = parse_fixed(f[7], 3, &spd);          /* knots * 1000 */
    have_crs = parse_fixed(f[8], 2, &crs);
    have_date = parse_fixed(f[9], 0, &date);

    TX_DISABLE
    g_gps.rmc_count++;
    g_gps.last_rx_ms = now;
    g_gps.fix_valid = active ? 1U : 0U;
    if (have_t) {
        g_gps.utc_hhmmss = (uint32_t)(t / 1000);
        g_gps.utc_ms = (uint32_t)(t % 1000);
    }
    if (have_date) {
        g_gps.date_ddmmyy = (uint32_t)date;
    }
    if (active) {
        if (have_pos) {
            g_gps.lat_e7 = lat;
            g_gps.lon_e7 = lon;
        }
        if (have_spd) {                             /* 1 knot = 514.444 mm/s */
            g_gps.speed_mmps = (int32_t)(((int64_t)spd * 514444LL) / 1000000LL);
        }
        if (have_crs) {
            g_gps.course_x100 = (uint32_t)crs;
        }
        g_gps.fix_updates++;
        last_fix_ms = now;
        have_fix_ever = 1U;
    }
    TX_RESTORE
}

void gps_get_snapshot(struct gps_fix_snapshot *s)
{
    TX_INTERRUPT_SAVE_AREA

    TX_DISABLE
    s->fix_valid = g_gps.fix_valid;
    s->fix_quality = g_gps.fix_quality;
    s->satellites = g_gps.satellites;
    s->hdop_x100 = g_gps.hdop_x100;
    s->lat_e7 = g_gps.lat_e7;
    s->lon_e7 = g_gps.lon_e7;
    s->alt_cm = g_gps.alt_cm;
    s->speed_mmps = g_gps.speed_mmps;
    s->course_x100 = g_gps.course_x100;
    s->utc_hhmmss = g_gps.utc_hhmmss;
    s->utc_ms = g_gps.utc_ms;
    s->date_ddmmyy = g_gps.date_ddmmyy;
    s->fix_updates = g_gps.fix_updates;
    s->rmc_count = g_gps.rmc_count;
    s->last_fix_ms = last_fix_ms;
    s->have_fix_ever = have_fix_ever;
    TX_RESTORE
}

static void handle_gga(char *const *f, uint32_t nf, uint32_t now)
{
    int32_t t = 0, lat = 0, lon = 0, q = 0, sats = 0, hdop = 0, alt = 0;
    int have_t, have_pos, have_q, have_sats, have_hdop, have_alt;
    TX_INTERRUPT_SAVE_AREA

    if (nf < 10U) {
        return;
    }
    have_t = parse_fixed(f[1], 3, &t);
    have_pos = parse_coord(f[2], 2, f[3][0], &lat) && parse_coord(f[4], 3, f[5][0], &lon);
    have_q = parse_fixed(f[6], 0, &q);
    have_sats = parse_fixed(f[7], 0, &sats);
    have_hdop = parse_fixed(f[8], 2, &hdop);
    have_alt = parse_fixed(f[9], 2, &alt);

    TX_DISABLE
    g_gps.gga_count++;
    g_gps.last_rx_ms = now;
    g_gps.fix_quality = have_q ? (uint32_t)q : 0U;
    g_gps.satellites = have_sats ? (uint32_t)sats : 0U;
    if (have_hdop) {
        g_gps.hdop_x100 = (uint32_t)hdop;
    }
    if (have_t) {
        g_gps.utc_hhmmss = (uint32_t)(t / 1000);
        g_gps.utc_ms = (uint32_t)(t % 1000);
    }
    if (have_q && q > 0) {
        if (have_pos) {
            g_gps.lat_e7 = lat;
            g_gps.lon_e7 = lon;
        }
        if (have_alt) {
            g_gps.alt_cm = alt;
        }
    }
    TX_RESTORE
}

/* line[0] = '$', NUL terminated, len = strlen. Validates the checksum and dispatches. */
static void process_line(char *line, uint32_t len)
{
    char *fields[MAX_FIELDS];
    uint32_t nf = 0, star = 0, i;
    uint8_t cs = 0;
    int h1, h2;
    uint32_t now = uptime_ms();

    for (i = 1; i < len && line[i] != '*'; i++) {
        cs ^= (uint8_t)line[i];
    }
    star = i;
    if (star + 3U != len || (h1 = hex_val(line[star + 1U])) < 0 || (h2 = hex_val(line[star + 2U])) < 0 ||
        cs != (uint8_t)((h1 << 4) | h2)) {
        g_gps.checksum_bad++;
        return;
    }
    line[star] = '\0';
    g_gps.sentences_ok++;

    /* split on ',' in place, keeping empty fields */
    fields[nf++] = &line[1];
    for (i = 1; i < star && nf < MAX_FIELDS; i++) {
        if (line[i] == ',') {
            line[i] = '\0';
            fields[nf++] = &line[i + 1U];
        }
    }

    /* fields[0] = talker (2 chars) + type (3 chars) */
    if (fields[0][0] == '\0' || fields[0][1] == '\0' || fields[0][2] == '\0' || fields[0][3] == '\0' ||
        fields[0][4] == '\0' || fields[0][5] != '\0') {
        g_gps.last_rx_ms = now;
        return;
    }
    if (fields[0][2] == 'R' && fields[0][3] == 'M' && fields[0][4] == 'C') {
        handle_rmc(fields, nf, now);
    } else if (fields[0][2] == 'G' && fields[0][3] == 'G' && fields[0][4] == 'A') {
        handle_gga(fields, nf, now);
    } else {
        g_gps.last_rx_ms = now;
    }
}

/* ---- thread ---- */

static void gps_thread_entry(ULONG arg)
{
    char line[LINE_MAX_LEN];
    uint32_t line_len = 0;
    uint32_t in_line = 0;
    uint32_t last_cfg;

    (void)arg;
    g_gps.init_result = gps_init();
    if (g_gps.init_result != GPS_INIT_OK) {
        for (;;) {
            tx_thread_sleep(MS_TO_TICKS(1000U));
        }
    }

    tx_thread_sleep(MS_TO_TICKS(BOOT_DELAY_MS));
    send_config();
    last_cfg = uptime_ms();

    for (;;) {
        uint32_t now;

        while (ring_tail != ring_head) {
            uint16_t tail = ring_tail;
            char c;

            __DMB();
            c = (char)rx_ring[tail];
            ring_tail = (uint16_t)((tail + 1U) & (RX_RING_SIZE - 1U));

            if (c == '$') {
                line[0] = '$';
                line_len = 1;
                in_line = 1;
            } else if (!in_line) {
                continue;
            } else if (c == '\n' || c == '\r') {
                in_line = 0;
                if (line_len > 1U) {
                    line[line_len] = '\0';
                    process_line(line, line_len);
                }
            } else if (line_len >= LINE_MAX_LEN - 1U) {
                g_gps.line_overflow++;
                in_line = 0;
            } else {
                line[line_len++] = c;
            }
        }

        now = uptime_ms();
        if ((now - g_gps.last_rx_ms) >= SILENT_MS && (now - last_cfg) >= CFG_RESEND_MS) {
            send_config();
            last_cfg = now;
        }

        tx_thread_sleep(MS_TO_TICKS(POLL_MS));
    }
}

void gps_create(void)
{
    if (tx_thread_create(&gps_thread, "gps", gps_thread_entry, 0,
                         gps_thread_stack, sizeof(gps_thread_stack),
                         GPS_THREAD_PRIORITY, GPS_THREAD_PRIORITY,
                         TX_NO_TIME_SLICE, TX_AUTO_START) != TX_SUCCESS) {
        Error_Handler();
    }
}
