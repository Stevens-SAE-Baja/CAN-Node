/*
 * Code shared by the board and the PC simulator: log formatting, CAN packing, unpacking.
 * Nothing here touches hardware, so it builds with arm-none-eabi-gcc and with the host gcc.
 */
#include <float.h>
#include <stdarg.h>
#include <string.h>

#include "node_port.h"
#include "node_telemetry.h"

#define LOG_LINE_MAX    120U
#define FIELD_WIDTH_MAX 255U            /* wider fields are cut: keeps a bad format from stalling the app */
#define FLOAT_PREC_MAX  9U              /* 10^9 still fits comfortably in 32 bits */
#define FLOAT_INT_MAX   1e18            /* integer part must fit in a uint64_t */

/* ---- node_vformat ---- */

struct out {
    char   *buf;
    size_t  size;
    size_t  len;                        /* characters stored, never more than size - 1 */
};

struct spec {
    bool     left;                      /* '-' */
    bool     zero;                      /* '0' */
    uint32_t width;
    int32_t  prec;                      /* -1 = not given */
};

static void out_ch(struct out *o, char c)
{
    if (o->len + 1U < o->size) {
        o->buf[o->len] = c;
        o->len++;
    }
}

static void out_rep(struct out *o, char c, size_t n)
{
    while (n-- > 0U) {
        out_ch(o, c);
    }
}

/* One padded field: sign, extra zeros (precision), body. A '0' flag pads with zeros between sign and body. */
static void out_field(struct out *o, const struct spec *s, const char *sign, size_t extra_zeros, const char *body,
                      size_t n, bool zero_ok)
{
    size_t sign_len = strlen(sign);
    size_t total = sign_len + extra_zeros + n;
    size_t pad = (s->width > total) ? (s->width - total) : 0U;

    if (!s->left && !(s->zero && zero_ok)) {
        out_rep(o, ' ', pad);
        pad = 0U;
    }
    for (size_t i = 0; i < sign_len; i++) {
        out_ch(o, sign[i]);
    }
    if (!s->left && s->zero && zero_ok) {
        out_rep(o, '0', pad);
        pad = 0U;
    }
    out_rep(o, '0', extra_zeros);
    for (size_t i = 0; i < n; i++) {
        out_ch(o, body[i]);
    }
    out_rep(o, ' ', pad);               /* only left-justified fields still have padding to add */
}

static void fmt_integer(struct out *o, const struct spec *s, unsigned long mag, bool negative, uint32_t base,
                        bool upper)
{
    char tmp[24];
    size_t n = 0;
    const char *digits = upper ? "0123456789ABCDEF" : "0123456789abcdef";

    while (mag != 0UL) {
        tmp[sizeof(tmp) - 1U - n] = digits[mag % base];
        mag /= base;
        n++;
    }
    /* The value 0 prints as "0", except "%.0d" which prints nothing (same as printf). */
    if (n == 0U && s->prec != 0) {
        tmp[sizeof(tmp) - 1U] = '0';
        n = 1U;
    }
    size_t zeros = ((int32_t)n < s->prec) ? ((size_t)s->prec - n) : 0U;
    out_field(o, s, negative ? "-" : "", zeros, &tmp[sizeof(tmp) - n], n, s->prec < 0);
}

/*
 * %f without libm. A double is m * 2^-shift (m has 53 bits). The fraction r = m mod 2^shift is multiplied by 10^prec
 * with exact integer arithmetic (a 128 bit product done by hand) and shifted down, so rounding is exact like
 * printf's: half to even on exact ties (2.5 -> "2"), and 0.15 is below the tie because the double is really
 * 0.1499999999999999944...
 */
static void fmt_double(struct out *o, const struct spec *s, double v)
{
    char tmp[48];
    size_t n;
    const char *sign = "";

    if (v != v) {
        out_field(o, s, "", 0U, "nan", 3U, false);
        return;
    }
    if (__builtin_signbit(v)) {
        sign = "-";
        v = -v;
    }
    if (v > FLOAT_INT_MAX) {
        bool is_inf = v > DBL_MAX;
        out_field(o, s, is_inf ? sign : "", 0U, is_inf ? "inf" : "ovf", 3U, false);
        return;
    }

    uint32_t prec = (s->prec < 0) ? 6U : (uint32_t)s->prec;
    if (prec > FLOAT_PREC_MAX) {
        prec = FLOAT_PREC_MAX;
    }
    uint32_t scale = 1U;
    for (uint32_t i = 0; i < prec; i++) {
        scale *= 10U;
    }

    uint64_t bits;
    memcpy(&bits, &v, sizeof(bits));
    int32_t expo = (int32_t)((bits >> 52) & 0x7FFU);
    uint64_t m = bits & 0xFFFFFFFFFFFFFULL;
    if (expo != 0) {
        m |= 1ULL << 52;
    } else {
        expo = 1;                       /* subnormal */
    }
    int32_t shift = 1075 - expo;        /* v = m / 2^shift */

    uint64_t ip;
    uint64_t frac = 0;                  /* the digits after the point */
    bool round_up = false;
    if (shift <= 0) {
        ip = m << (uint32_t)(-shift);   /* v <= 1e18 < 2^60, so no bits fall off */
    } else {
        uint64_t r = m;
        ip = 0;
        if (shift < 64) {
            ip = m >> shift;
            r = m & ((1ULL << shift) - 1U);
        }
        if (shift < 84) {               /* from 84 on, r * scale < 2^83 is below one half: rounds down to 0 */
            uint64_t a = (r >> 32) * scale;
            uint64_t b = (r & 0xFFFFFFFFU) * scale;
            uint64_t low = (a << 32) + b;
            uint64_t high = (a >> 32) + ((low < (a << 32)) ? 1U : 0U);      /* product = high:low */
            uint32_t sh = (uint32_t)shift;
            uint32_t hb = sh - 1U;                                          /* position of the "one half" bit */
            bool half_bit;
            bool below;                                                     /* anything non-zero under that bit */

            frac = (sh < 64U) ? ((low >> sh) | (high << (64U - sh))) : (high >> (sh - 64U));
            if (hb < 64U) {
                half_bit = ((low >> hb) & 1U) != 0U;
                below = hb > 0U && (low & ((1ULL << hb) - 1U)) != 0U;
            } else {
                half_bit = ((high >> (hb - 64U)) & 1U) != 0U;
                below = low != 0U || (high & ((1ULL << (hb - 64U)) - 1U)) != 0U;
            }
            uint64_t last = (prec == 0U) ? ip : frac;                       /* the digit that decides "to even" */
            round_up = half_bit && (below || (last & 1U) != 0U);
        }
    }
    if (round_up) {
        frac++;
        if (frac >= scale) {            /* 9.999 -> 10.00 */
            frac = 0U;
            ip++;
        }
    }

    char ibuf[24];
    size_t in = 0;
    do {
        ibuf[sizeof(ibuf) - 1U - in] = (char)('0' + (ip % 10U));
        ip /= 10U;
        in++;
    } while (ip != 0U);
    memcpy(tmp, &ibuf[sizeof(ibuf) - in], in);
    n = in;
    if (prec > 0U) {
        tmp[n++] = '.';
        for (uint32_t i = prec; i > 0U; i--) {
            tmp[n + i - 1U] = (char)('0' + (frac % 10U));
            frac /= 10U;
        }
        n += prec;
    }
    out_field(o, s, sign, 0U, tmp, n, true);
}

size_t node_vformat(char *buf, size_t size, const char *fmt, va_list ap)
{
    struct out o = { buf, size, 0 };

    while (*fmt != '\0') {
        if (*fmt != '%') {
            out_ch(&o, *fmt++);
            continue;
        }
        const char *start = fmt++;
        struct spec s = { false, false, 0U, -1 };

        for (;; fmt++) {
            if (*fmt == '-') {
                s.left = true;
            } else if (*fmt == '0') {
                s.zero = true;
            } else {
                break;
            }
        }
        while (*fmt >= '0' && *fmt <= '9') {
            s.width = s.width * 10U + (uint32_t)(*fmt++ - '0');
            if (s.width > FIELD_WIDTH_MAX) {
                s.width = FIELD_WIDTH_MAX;
            }
        }
        if (*fmt == '.') {
            fmt++;
            s.prec = 0;
            while (*fmt >= '0' && *fmt <= '9') {
                s.prec = s.prec * 10 + (*fmt++ - '0');
                if (s.prec > 255) {
                    s.prec = 255;
                }
            }
        }
        bool is_long = false;
        if (*fmt == 'l') {
            is_long = true;
            fmt++;
        }

        char conv = *fmt;
        if (conv == '\0') {             /* format ends inside a conversion: print what we saw */
            for (const char *p = start; *p != '\0'; p++) {
                out_ch(&o, *p);
            }
            break;
        }
        fmt++;

        switch (conv) {
        case 'd':
        case 'i': {
            long v = is_long ? va_arg(ap, long) : (long)va_arg(ap, int);
            bool neg = v < 0;
            fmt_integer(&o, &s, neg ? 0UL - (unsigned long)v : (unsigned long)v, neg, 10U, false);
            break;
        }
        case 'u':
        case 'x':
        case 'X': {
            unsigned long v = is_long ? va_arg(ap, unsigned long) : (unsigned long)va_arg(ap, unsigned int);
            fmt_integer(&o, &s, v, false, (conv == 'u') ? 10U : 16U, conv == 'X');
            break;
        }
        case 'c': {
            char c = (char)va_arg(ap, int);
            out_field(&o, &s, "", 0U, &c, 1U, false);
            break;
        }
        case 's': {
            const char *str = va_arg(ap, const char *);
            if (str == NULL) {
                str = "(null)";
            }
            size_t n = strlen(str);
            if (s.prec >= 0 && n > (size_t)s.prec) {
                n = (size_t)s.prec;
            }
            out_field(&o, &s, "", 0U, str, n, false);
            break;
        }
        case 'f':
            fmt_double(&o, &s, va_arg(ap, double));
            break;
        case '%':
            out_ch(&o, '%');
            break;
        default:                        /* unknown: show it, so the mistake is visible in the log */
            for (const char *p = start; p < fmt; p++) {
                out_ch(&o, *p);
            }
            break;
        }
    }
    if (size > 0U) {
        buf[o.len] = '\0';
    }
    return o.len;
}

/* ---- Log ---- */

void node_log(const char *fmt, ...)
{
    char line[LOG_LINE_MAX];
    va_list ap;

    va_start(ap, fmt);
    size_t n = node_vformat(line, sizeof(line), fmt, ap);
    va_end(ap);
    node_port_log_line(line, n);
}

/* ---- CAN send: all values little endian, packed byte by byte so it does not depend on the CPU ---- */

static void put_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16);
    p[3] = (uint8_t)(v >> 24);
}

static void put_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

static uint32_t get_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

/* A send in a fast loop with a bad argument would fill the log: say it once per second. */
static bool complain_now(void)
{
    static uint32_t last_ms;
    static bool said;
    uint32_t now = node_millis();

    if (said && (uint32_t)(now - last_ms) < 1000U) {
        return false;
    }
    said = true;
    last_ms = now;
    return true;
}

static bool channel_ok(uint32_t channel)
{
    if (channel >= NODE_CAN_CHANNELS) {
        if (complain_now()) {
            node_log("CAN send: channel %u does not exist, use 0..%u", (unsigned)channel,
                     (unsigned)(NODE_CAN_CHANNELS - 1U));
        }
        return false;
    }
    return true;
}

bool node_can_send_f32(uint32_t channel, float a, float b)
{
    uint8_t d[8];
    uint32_t bits;

    if (!channel_ok(channel)) {
        return false;
    }
    memcpy(&bits, &a, sizeof(bits));
    put_u32(&d[0], bits);
    memcpy(&bits, &b, sizeof(bits));
    put_u32(&d[4], bits);
    node_port_can_send(channel, d, 'f');
    return true;
}

bool node_can_send_i32(uint32_t channel, int32_t a, int32_t b)
{
    uint8_t d[8];

    if (!channel_ok(channel)) {
        return false;
    }
    put_u32(&d[0], (uint32_t)a);
    put_u32(&d[4], (uint32_t)b);
    node_port_can_send(channel, d, 'i');
    return true;
}

bool node_can_send_i16(uint32_t channel, int16_t a, int16_t b, int16_t c, int16_t e)
{
    uint8_t d[8];

    if (!channel_ok(channel)) {
        return false;
    }
    put_u16(&d[0], (uint16_t)a);
    put_u16(&d[2], (uint16_t)b);
    put_u16(&d[4], (uint16_t)c);
    put_u16(&d[6], (uint16_t)e);
    node_port_can_send(channel, d, 'h');
    return true;
}

bool node_can_send_bytes(uint32_t channel, const void *data, size_t len)
{
    uint8_t d[8] = { 0 };

    if (!channel_ok(channel)) {
        return false;
    }
    if (len > sizeof(d) || (len > 0U && data == NULL)) {
        if (complain_now()) {
            node_log("CAN send: %u bytes do not fit in one message (0..8)", (unsigned)len);
        }
        return false;
    }
    if (len > 0U) {
        memcpy(d, data, len);
    }
    node_port_can_send(channel, d, 'b');
    return true;
}

bool node_telemetry_send(uint32_t type, const uint8_t data[8])
{
    if (type < CAN_DATA_GPS_POS || type > CAN_DATA_IMU_STAT || data == NULL) {
        if (complain_now()) {
            node_log("telemetry send: type %u is not a GPS or IMU frame (1..9)", (unsigned)type);
        }
        return false;
    }
    node_port_telemetry_send(type, data);
    return true;
}

/* ---- CAN receive: unpack ---- */

float node_get_f32(const uint8_t data[8], uint32_t index)
{
    float f;
    uint32_t bits;

    if (data == NULL || index > 1U) {
        return 0.0f;
    }
    bits = get_u32(&data[index * 4U]);
    memcpy(&f, &bits, sizeof(f));
    return f;
}

int32_t node_get_i32(const uint8_t data[8], uint32_t index)
{
    if (data == NULL || index > 1U) {
        return 0;
    }
    return (int32_t)get_u32(&data[index * 4U]);
}

int16_t node_get_i16(const uint8_t data[8], uint32_t index)
{
    if (data == NULL || index > 3U) {
        return 0;
    }
    return (int16_t)((uint16_t)data[index * 2U] | ((uint16_t)data[index * 2U + 1U] << 8));
}
