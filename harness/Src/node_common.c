/*
 * Code shared by the board and the PC simulator: log formatting, CAN packing, unpacking.
 * Nothing here touches hardware, so it builds with arm-none-eabi-gcc and with the host gcc.
 */
#include <float.h>
#include <math.h>
#include <stdarg.h>
#include <string.h>

#include "node_port.h"

#define LOG_LINE_MAX    120U
#define FIELD_WIDTH_MAX 255U            /* wider fields are cut: keeps a bad format from stalling the app */
#define FLOAT_PREC_MAX  9U              /* 10^9 still fits comfortably in 32 bits */
#define FLOAT_INT_MAX   1e18f           /* integer part must fit in a uint64_t */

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
 * %f without libm and without any double arithmetic. A float is m * 2^-shift (m has 24 bits). The fraction
 * r = m mod 2^shift is multiplied by 10^prec with exact integer arithmetic (r < 2^24 and 10^prec < 2^30, so the
 * product fits in 64 bits) and shifted down, so rounding is exact like printf's: half to even on exact ties
 * (2.5 -> "2"), and 0.15f is below the tie because the float is really 0.1500000059604644775...
 */
static void fmt_float(struct out *o, const struct spec *s, float v)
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
        bool is_inf = v > FLT_MAX;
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

    uint32_t bits;
    memcpy(&bits, &v, sizeof(bits));
    int32_t expo = (int32_t)((bits >> 23) & 0xFFU);
    uint64_t m = bits & 0x7FFFFFU;
    if (expo != 0) {
        m |= 1ULL << 23;
    } else {
        expo = 1;                       /* subnormal */
    }
    int32_t shift = 150 - expo;         /* v = m / 2^shift */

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
        if (shift < 63) {               /* from 63 on, r * scale < 2^54 is below one half: rounds down to 0 */
            uint64_t p = r * scale;
            uint32_t sh = (uint32_t)shift;
            uint32_t hb = sh - 1U;      /* position of the "one half" bit */
            bool half_bit = ((p >> hb) & 1U) != 0U;
            bool below = hb > 0U && (p & ((1ULL << hb) - 1U)) != 0U;       /* anything non-zero under that bit */

            frac = p >> sh;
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
            /* C passes a float to "..." as a double. Take it as that and drop to float at once: the only double
             * routine linked is the conversion, no double arithmetic. */
            fmt_float(&o, &s, (float)va_arg(ap, double));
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

/* ---- App channels: registering and sending ---- */

_Static_assert((uint32_t)NODE_F32 == (uint32_t)CAN_CH_F32 && (uint32_t)NODE_I32 == (uint32_t)CAN_CH_I32 &&
               (uint32_t)NODE_U32 == (uint32_t)CAN_CH_U32 && (uint32_t)NODE_I16 == (uint32_t)CAN_CH_I16 &&
               (uint32_t)NODE_U16 == (uint32_t)CAN_CH_U16 && (uint32_t)NODE_I8 == (uint32_t)CAN_CH_I8 &&
               (uint32_t)NODE_U8 == (uint32_t)CAN_CH_U8, "enum node_type must equal enum can_ch_type");
_Static_assert(NODE_CHANNELS == CAN_CH_COUNT, "NODE_CHANNELS must equal CAN_CH_COUNT");

/*
 * The registry keeps only pointers to the caller's static tables: 12 bytes per channel. A channel is written once,
 * before its bit is set in reg_mask, and never changes, so readers (the CAN thread) need no lock.
 */
struct reg {
    const char              *name;
    const struct node_field *fields;
    uint8_t                  count;
};

static struct reg registry[NODE_CHANNELS];
static volatile uint32_t reg_mask;
static volatile uint32_t reg_gen;

uint32_t node_channels_registered(void)
{
    return reg_mask;
}

uint32_t node_channels_generation(void)
{
    return reg_gen;
}

/* A mistake in a fast loop would fill the log: a key (see below) complains at most once per second. Registering and
 * sending have their own keys per channel, so a mistake in user_setup() never hides one in user_loop(). Channels do
 * not hide each other's complaints either. The last key of each kind stands for "no valid channel" (and for the
 * receive side). */
#define KEYS_PER_KIND   (NODE_CHANNELS + 1U)
#define REG_KEY(ch)     (((ch) < NODE_CHANNELS) ? (ch) : NODE_CHANNELS)

static bool complain_now(uint32_t key)
{
    static uint32_t last_ms[2U * KEYS_PER_KIND];
    static uint8_t said[2U * KEYS_PER_KIND];
    uint32_t now = node_millis();

    if (said[key] != 0U && (uint32_t)(now - last_ms[key]) < 1000U) {
        return false;
    }
    said[key] = 1U;
    last_ms[key] = now;
    return true;
}

static void complain(bool send, uint32_t channel, const char *fmt, ...) __attribute__((format(printf, 3, 4)));

static void complain(bool send, uint32_t channel, const char *fmt, ...)
{
    char line[LOG_LINE_MAX];
    va_list ap;

    if (!complain_now((send ? KEYS_PER_KIND : 0U) + REG_KEY(channel))) {
        return;
    }
    va_start(ap, fmt);
    size_t n = node_vformat(line, sizeof(line), fmt, ap);
    va_end(ap);
    node_port_log_line(line, n);
}

static void copy_str(char *dst, size_t size, const char *src)
{
    size_t i = 0;

    while (i + 1U < size && src != NULL && src[i] != '\0') {
        dst[i] = src[i];
        i++;
    }
    dst[i] = '\0';
}

/* A table as a can_ch_desc. The strings are copied and cut to what fits (they were checked on registration). */
static void build_desc(struct can_ch_desc *d, const char *name, const struct node_field *fields, size_t count)
{
    memset(d, 0, sizeof(*d));
    copy_str(d->name, sizeof(d->name), name);
    d->fields = (uint8_t)count;
    for (size_t i = 0; i < count && i < CAN_CH_FIELDS_MAX; i++) {
        copy_str(d->field[i].name, sizeof(d->field[i].name), fields[i].name);
        copy_str(d->field[i].unit, sizeof(d->field[i].unit), fields[i].unit);
        d->field[i].type = (uint8_t)fields[i].type;
        d->field[i].scale = fields[i].scale;
    }
}

bool node_channel_desc(uint32_t channel, struct can_ch_desc *d)
{
    if (channel >= NODE_CHANNELS || ((reg_mask >> channel) & 1U) == 0U) {
        memset(d, 0, sizeof(*d));
        return false;
    }
    build_desc(d, registry[channel].name, registry[channel].fields, registry[channel].count);
    return true;
}

/* Bytes of a field type, 0 for a number that is no type. */
static uint32_t type_size(enum node_type t)
{
    return ((uint32_t)t < (uint32_t)CAN_CH_TYPES) ? can_ch_type_size((uint32_t)t) : 0U;
}

enum text_problem { TEXT_OK, TEXT_LONG, TEXT_EMPTY, TEXT_BAD_CHAR };

/* Looks at most max + 1 characters, so an unterminated array cannot be overrun. */
static enum text_problem text_check(const char *s, uint32_t max, uint32_t min, uint32_t *where)
{
    uint32_t i = 0;

    for (; i <= max && s[i] != '\0'; i++) {
        uint8_t c = (uint8_t)s[i];

        if (c < 0x20U || c > 0x7EU || c == (uint8_t)'"' || c == (uint8_t)'\\') {
            *where = i;
            return TEXT_BAD_CHAR;
        }
    }
    if (i > max) {
        return TEXT_LONG;
    }
    return (i < min) ? TEXT_EMPTY : TEXT_OK;
}

#define NO_FIELD 0xFFU

/* Says what is wrong with a name or a unit. what = "channel name", "name" or "unit"; field = its number or NO_FIELD. */
static void text_complain(uint32_t channel, enum text_problem p, uint32_t max, uint32_t where, const char *what,
                          uint32_t field)
{
    char label[40];
    size_t n = 0;

    for (const char *t = "the "; *t != '\0'; t++) {
        label[n++] = *t;
    }
    for (const char *t = what; *t != '\0' && n < 24U; t++) {
        label[n++] = *t;
    }
    if (field != NO_FIELD) {
        for (const char *t = " of field "; *t != '\0'; t++) {
            label[n++] = *t;
        }
        label[n++] = (char)('0' + field % 10U);
    }
    label[n] = '\0';
    if (p == TEXT_LONG) {
        complain(false, channel, "node_channel %u: %s is longer than %u characters", (unsigned)channel, label,
                 (unsigned)max);
    } else if (p == TEXT_EMPTY) {
        complain(false, channel, "node_channel %u: %s is empty", (unsigned)channel, label);
    } else {
        complain(false, channel, "node_channel %u: %s has a character that is not allowed (position %u). Use printable "
                 "ASCII, no \" and no \\", (unsigned)channel, label, (unsigned)where);
    }
}

/* "speed 4 + pulses 4 + temp 2" for the log; cut when it gets long. */
static void size_list(char *out, size_t size, const struct can_ch_desc *d)
{
    size_t n = 0;

    for (uint32_t i = 0; i < d->fields && n + 1U < size; i++) {
        if (i != 0U) {
            for (const char *t = " + "; *t != '\0' && n + 1U < size; t++) {
                out[n++] = *t;
            }
        }
        for (const char *t = d->field[i].name; *t != '\0' && n + 1U < size; t++) {
            out[n++] = *t;
        }
        if (n + 3U < size) {
            out[n++] = ' ';
            out[n++] = (char)('0' + can_ch_type_size(d->field[i].type));
        }
    }
    out[n] = '\0';
}

/* The registered channel has exactly the content of d (names, units, types, scales). */
static bool reg_matches(const struct reg *r, const struct can_ch_desc *d)
{
    if (r->count != d->fields || strcmp(r->name, d->name) != 0) {
        return false;
    }
    for (uint32_t i = 0; i < d->fields; i++) {
        const struct node_field *f = &r->fields[i];

        if (strcmp(f->name, d->field[i].name) != 0 || strcmp(f->unit != NULL ? f->unit : "", d->field[i].unit) != 0 ||
            (uint8_t)f->type != d->field[i].type || f->scale != d->field[i].scale) {
            return false;
        }
    }
    return true;
}

/* All the checks of node_channel(). Fills d. Returns false after telling the app what is wrong. */
static bool channel_check(uint32_t channel, const char *name, const struct node_field *fields, size_t count,
                          struct can_ch_desc *d)
{
    enum text_problem p;
    uint32_t where = 0, bytes = 0;
    const char *why;

    if (channel >= NODE_CHANNELS) {
        complain(false, channel, "node_channel: channel %u does not exist, use 0 to %u", (unsigned)channel,
                 (unsigned)(NODE_CHANNELS - 1U));
        return false;
    }
    if (name == NULL || fields == NULL) {
        complain(false, channel, "node_channel %u: %s is NULL", (unsigned)channel,
                 name == NULL ? "the name" : "the field table");
        return false;
    }
    if (count < 1U || count > CAN_CH_FIELDS_MAX) {
        complain(false, channel, "node_channel %u: a channel needs 1 to %u fields, you gave %u", (unsigned)channel,
                 (unsigned)CAN_CH_FIELDS_MAX, (unsigned)count);
        return false;
    }
    if (!node_port_is_static(name, 1U)) {
        complain(false, channel, "node_channel %u: the name is not in static memory (on the stack?). "
                 "Use a string literal like \"wheel\"", (unsigned)channel);
        return false;
    }
    if (!node_port_is_static(fields, count * sizeof(fields[0]))) {
        complain(false, channel, "node_channel %u: the field table is not static (on the stack?). Declare it "
                 "\"static const struct node_field fields[]\"", (unsigned)channel);
        return false;
    }
    p = text_check(name, CAN_CH_NAME_MAX, 1U, &where);
    if (p != TEXT_OK) {
        text_complain(channel, p, CAN_CH_NAME_MAX, where, "channel name", NO_FIELD);
        return false;
    }
    memset(d, 0, sizeof(*d));
    copy_str(d->name, sizeof(d->name), name);
    d->fields = (uint8_t)count;
    for (uint32_t i = 0; i < count; i++) {
        const struct node_field *f = &fields[i];
        const char *unit = (f->unit != NULL) ? f->unit : "";
        uint32_t size = type_size(f->type);

        if (f->name == NULL || !node_port_is_static(f->name, 1U) || !node_port_is_static(unit, 1U)) {
            complain(false, channel, "node_channel %u: the name or the unit of field %u is NULL or not static "
                     "(on the stack?). Use string literals", (unsigned)channel, (unsigned)i);
            return false;
        }
        p = text_check(f->name, CAN_CH_FIELD_NAME_MAX, 1U, &where);
        if (p != TEXT_OK) {
            text_complain(channel, p, CAN_CH_FIELD_NAME_MAX, where, "name", i);
            return false;
        }
        p = text_check(unit, CAN_CH_UNIT_MAX, 0U, &where);
        if (p != TEXT_OK) {
            text_complain(channel, p, CAN_CH_UNIT_MAX, where, "unit", i);
            return false;
        }
        if (size == 0U) {
            complain(false, channel, "node_channel %u: field %u (%s) has no valid type. Use NODE_F32, NODE_I16 ...",
                     (unsigned)channel, (unsigned)i, f->name);
            return false;
        }
        if (!(f->scale > -INFINITY && f->scale < INFINITY)) {           /* also catches NaN */
            complain(false, channel, "node_channel %u: the scale of field %u (%s) is not a number", (unsigned)channel,
                     (unsigned)i, f->name);
            return false;
        }
        copy_str(d->field[i].name, sizeof(d->field[i].name), f->name);
        copy_str(d->field[i].unit, sizeof(d->field[i].unit), unit);
        d->field[i].type = (uint8_t)f->type;
        d->field[i].scale = f->scale;
        for (uint32_t k = 0; k < i; k++) {
            if (strcmp(d->field[k].name, d->field[i].name) == 0) {
                complain(false, channel, "node_channel %u: two fields are called \"%s\". Field names must differ",
                         (unsigned)channel, f->name);
                return false;
            }
        }
        bytes += size;
    }
    if (bytes > 8U) {
        char list[80];

        size_list(list, sizeof(list), d);
        complain(false, channel, "node_channel %u: the fields need %u bytes, 8 fit. Use i16 or i8 with a scale. "
                 "Sizes: %s", (unsigned)channel, (unsigned)bytes, list);
        return false;
    }
    why = can_ch_check(d);                                  /* the shared rules once more, as a safety net */
    if (why != NULL) {
        complain(false, channel, "node_channel %u: %s", (unsigned)channel, why);
        return false;
    }
    return true;
}

bool node_channel(uint32_t channel, const char *name, const struct node_field *fields, size_t count)
{
    struct can_ch_desc d;
    uint32_t lock, other = 0;
    int result = 0;                                         /* 0 new, 1 same again, 2 other content, 3 name taken */

    if (!channel_check(channel, name, fields, count, &d)) {
        return false;
    }
    lock = node_port_lock();
    if (((reg_mask >> channel) & 1U) != 0U) {
        result = reg_matches(&registry[channel], &d) ? 1 : 2;
    } else {
        for (uint32_t c = 0; c < NODE_CHANNELS && result == 0; c++) {
            if (((reg_mask >> c) & 1U) != 0U && strcmp(registry[c].name, d.name) == 0) {
                result = 3;
                other = c;
            }
        }
        if (result == 0) {
            registry[channel].name = name;
            registry[channel].fields = fields;
            registry[channel].count = (uint8_t)count;
            reg_gen++;
            reg_mask |= (uint32_t)1U << channel;
        }
    }
    node_port_unlock(lock);
    if (result == 2) {
        complain(false, channel, "node_channel %u: this channel is already registered as \"%s\" with other fields. Use "
                 "another channel number", (unsigned)channel, registry[channel].name);
    } else if (result == 3) {
        complain(false, channel, "node_channel %u: the name \"%s\" is already used by channel %u. Names must differ",
                 (unsigned)channel, name, (unsigned)other);
    } else if (result == 0) {
        node_port_channel_added(channel);
    }
    return result <= 1;
}

/* The checks node_send_values() and node_send_raw_values() share. true: d is the channel's description. */
static bool send_check(uint32_t channel, size_t count, const void *values, struct can_ch_desc *d, const char *what)
{
    if (channel >= NODE_CHANNELS) {
        complain(true, channel, "%s: channel %u does not exist, use 0 to %u", what, (unsigned)channel,
                 (unsigned)(NODE_CHANNELS - 1U));
        return false;
    }
    if (!node_channel_desc(channel, d)) {
        complain(true, channel, "%s(%u): channel %u is not registered. Call node_channel(%u, ...) in "
                 "user_setup() first", what, (unsigned)channel, (unsigned)channel, (unsigned)channel);
        return false;
    }
    if (count != d->fields || values == NULL) {
        complain(true, channel, "%s(%u): %u values given but channel %u (%s) has %u fields", what, (unsigned)channel,
                 (unsigned)count, (unsigned)channel, d->name, (unsigned)d->fields);
        return false;
    }
    return true;
}

bool node_send_values(uint32_t channel, const float *values, size_t count)
{
    struct can_ch_desc d;
    uint8_t frame[8];

    if (!send_check(channel, count, values, &d, "node_send")) {
        return false;
    }
    can_ch_pack(&d, values, frame);
    node_port_can_send(channel, frame);
    return true;
}

bool node_send_raw_values(uint32_t channel, const int64_t *raw, size_t count)
{
    struct can_ch_desc d;
    uint8_t frame[8];

    if (!send_check(channel, count, raw, &d, "node_send_raw")) {
        return false;
    }
    can_ch_pack_raw(&d, raw, frame);
    node_port_can_send(channel, frame);
    return true;
}

/* ---- CAN receive: unpack ---- */

static uint32_t get_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

/* Check a field table and build the description the unpack functions need. false: bad arguments (logged). */
static bool get_desc(const struct node_field *fields, size_t count, const uint8_t data[8], size_t index,
                     const char *what, struct can_ch_desc *d)
{
    uint32_t bytes = 0;

    if (fields == NULL || data == NULL || count < 1U || count > CAN_CH_FIELDS_MAX || index >= count) {
        complain(true, NODE_CHANNELS, "%s: index %u is not a field of this table (%u fields)", what, (unsigned)index,
                 (unsigned)count);
        return false;
    }
    memset(d, 0, sizeof(*d));                       /* only the types and scales matter for unpacking */
    d->fields = (uint8_t)count;
    for (size_t i = 0; i < count; i++) {
        uint32_t size = type_size(fields[i].type);

        bytes += size;
        if (size == 0U || bytes > 8U) {
            complain(true, NODE_CHANNELS, "%s: the field table is not valid (a bad type, or more than 8 bytes)", what);
            return false;
        }
        d->field[i].type = (uint8_t)fields[i].type;
        d->field[i].scale = fields[i].scale;
    }
    return true;
}

float node_get(const struct node_field *fields, size_t count, const uint8_t data[8], size_t index)
{
    struct can_ch_desc d;

    if (!get_desc(fields, count, data, index, "node_get", &d)) {
        return 0.0f;
    }
    return can_ch_unpack(&d, data, (uint32_t)index);
}

int64_t node_get_raw(const struct node_field *fields, size_t count, const uint8_t data[8], size_t index)
{
    struct can_ch_desc d;

    if (!get_desc(fields, count, data, index, "node_get_raw", &d)) {
        return 0;
    }
    return can_ch_unpack_raw(&d, data, (uint32_t)index);
}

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
