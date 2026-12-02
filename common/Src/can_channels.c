/*
 * App channels: description coding and value packing (see can_channels.h, which has the wire format).
 * Shared by the CAN-Node and ECU repos; this file and Inc/can_channels.h must stay identical in both.
 * Portable C11: no HAL, no heap, no printf. Every decode treats its input as hostile and stays inside its buffers.
 */
#include "can_channels.h"

#include <float.h>
#include <math.h>
#include <string.h>

#define DESC_MIN_LEN  14U   /* version, count, 1 char name + NUL, one field of 1 type + 4 scale + 1 char name + NUL + NUL, CRC */

/* ---- small helpers ---- */

static uint16_t crc16(const uint8_t *p, size_t n)       /* CCITT-FALSE: 0x1021, start 0xFFFF, check("123456789") = 0x29B1 */
{
    uint16_t crc = 0xFFFFU;

    while (n-- != 0U) {
        crc = (uint16_t)(crc ^ ((uint16_t)*p++ << 8));
        for (uint32_t i = 0; i < 8U; i++) {
            crc = (uint16_t)((crc & 0x8000U) != 0U ? (uint16_t)((crc << 1) ^ 0x1021U) : (uint16_t)(crc << 1));
        }
    }
    return crc;
}

static uint32_t get_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void put_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16);
    p[3] = (uint8_t)(v >> 24);
}

static float u32_to_float(uint32_t v)
{
    float f;

    memcpy(&f, &v, sizeof(f));
    return f;
}

static uint32_t float_to_u32(float f)
{
    uint32_t v;

    memcpy(&v, &f, sizeof(v));
    return v;
}

static bool char_ok(uint8_t c)
{
    return c >= 0x20U && c <= 0x7EU && c != (uint8_t)'"' && c != (uint8_t)'\\';
}

/* Length of the string in a buffer of `size` bytes, or SIZE_MAX if there is no NUL or a bad character before it. */
static size_t str_len(const char *s, size_t size)
{
    for (size_t i = 0; i < size; i++) {
        if (s[i] == '\0') {
            return i;
        }
        if (!char_ok((uint8_t)s[i])) {
            return SIZE_MAX;
        }
    }
    return SIZE_MAX;
}

static float scale_of(const struct can_ch_field *f)     /* 0 and non-finite scales count as 1 */
{
    return (f->scale == 0.0f || !isfinite(f->scale)) ? 1.0f : f->scale;
}

uint32_t can_ch_type_size(uint32_t type)
{
    switch (type) {
    case CAN_CH_F32:
    case CAN_CH_I32:
    case CAN_CH_U32:
        return 4U;
    case CAN_CH_I16:
    case CAN_CH_U16:
        return 2U;
    case CAN_CH_I8:
    case CAN_CH_U8:
        return 1U;
    default:
        return 0U;
    }
}

/* ---- checking, encoding, decoding ---- */

const char *can_ch_check(const struct can_ch_desc *d)
{
    size_t n;
    uint32_t total = 0;

    if (d == NULL) {
        return "no description";
    }
    n = str_len(d->name, sizeof(d->name));
    if (n == SIZE_MAX) {
        return "channel name not terminated or has a bad character";
    }
    if (n == 0U) {
        return "channel name is empty";
    }
    if (d->fields == 0U) {
        return "no fields";
    }
    if (d->fields > CAN_CH_FIELDS_MAX) {
        return "too many fields";
    }
    for (uint32_t i = 0; i < d->fields; i++) {
        const struct can_ch_field *f = &d->field[i];
        uint32_t sz = can_ch_type_size(f->type);

        if (sz == 0U) {
            return "unknown field type";
        }
        if (!isfinite(f->scale)) {
            return "scale is not a finite number";
        }
        n = str_len(f->name, sizeof(f->name));
        if (n == SIZE_MAX) {
            return "field name not terminated or has a bad character";
        }
        if (n == 0U) {
            return "field name is empty";
        }
        if (str_len(f->unit, sizeof(f->unit)) == SIZE_MAX) {
            return "unit not terminated or has a bad character";
        }
        total += sz;
    }
    if (total > 8U) {
        return "fields need more than 8 bytes";
    }
    return NULL;
}

static size_t put_str(uint8_t *out, size_t pos, const char *s)
{
    size_t n = strlen(s);

    memcpy(out + pos, s, n);
    out[pos + n] = 0U;
    return pos + n + 1U;
}

size_t can_ch_encode(const struct can_ch_desc *d, uint8_t out[CAN_CH_DESC_MAX])
{
    size_t pos = 2;
    uint16_t crc;

    if (can_ch_check(d) != NULL || out == NULL) {
        return 0U;
    }
    out[0] = (uint8_t)CAN_CH_DESC_VER;
    out[1] = d->fields;
    pos = put_str(out, pos, d->name);
    for (uint32_t i = 0; i < d->fields; i++) {
        const struct can_ch_field *f = &d->field[i];

        out[pos++] = f->type;
        put_u32(out + pos, float_to_u32(f->scale));
        pos += 4U;
        pos = put_str(out, pos, f->name);
        pos = put_str(out, pos, f->unit);
    }
    crc = crc16(out, pos);
    out[pos++] = (uint8_t)crc;
    out[pos++] = (uint8_t)(crc >> 8);
    return pos;
}

/* Copy the NUL terminated string at in[pos] (it must end before `end`) into dst. Returns the position after the NUL,
 * or 0 on error (too long, bad character, empty when min is 1, no NUL before end). */
static size_t get_str(char *dst, size_t max, size_t min, const uint8_t *in, size_t pos, size_t end)
{
    size_t i = 0;

    while (pos + i < end && in[pos + i] != 0U) {
        if (i >= max || !char_ok(in[pos + i])) {
            return 0U;
        }
        dst[i] = (char)in[pos + i];
        i++;
    }
    if (pos + i >= end || i < min) {
        return 0U;
    }
    dst[i] = '\0';
    return pos + i + 1U;
}

static bool decode_body(struct can_ch_desc *d, const uint8_t *in, size_t len)
{
    size_t pos = 2, end = len - 2U;
    uint32_t n = in[1], total = 0;

    if (in[0] != CAN_CH_DESC_VER || n < 1U || n > CAN_CH_FIELDS_MAX) {
        return false;
    }
    d->fields = (uint8_t)n;
    pos = get_str(d->name, CAN_CH_NAME_MAX, 1U, in, pos, end);
    if (pos == 0U) {
        return false;
    }
    for (uint32_t i = 0; i < n; i++) {
        struct can_ch_field *f = &d->field[i];
        uint32_t sz;

        if (pos + 5U > end) {
            return false;
        }
        f->type = in[pos];
        sz = can_ch_type_size(f->type);
        f->scale = u32_to_float(get_u32(in + pos + 1U));
        pos += 5U;
        total += sz;
        if (sz == 0U || total > 8U || !isfinite(f->scale)) {
            return false;
        }
        pos = get_str(f->name, CAN_CH_FIELD_NAME_MAX, 1U, in, pos, end);
        if (pos == 0U) {
            return false;
        }
        pos = get_str(f->unit, CAN_CH_UNIT_MAX, 0U, in, pos, end);
        if (pos == 0U) {
            return false;
        }
    }
    return pos == end;
}

bool can_ch_decode(struct can_ch_desc *d, const uint8_t *in, size_t len)
{
    bool ok;

    if (d == NULL) {
        return false;
    }
    memset(d, 0, sizeof(*d));
    if (in == NULL || len < DESC_MIN_LEN || len > CAN_CH_DESC_MAX) {
        return false;
    }
    if (crc16(in, len - 2U) != (uint16_t)((uint16_t)in[len - 2U] | (uint16_t)((uint16_t)in[len - 1U] << 8))) {
        return false;
    }
    ok = decode_body(d, in, len);
    if (!ok) {
        memset(d, 0, sizeof(*d));
    }
    return ok;
}

/* ---- pieces ---- */

uint32_t can_ch_pieces(size_t len)
{
    if (len == 0U || len > CAN_CH_DESC_MAX) {
        return 0U;
    }
    return (uint32_t)((len + CAN_CH_PIECE_BYTES - 1U) / CAN_CH_PIECE_BYTES);
}

void can_ch_make_piece(uint32_t channel, uint32_t k, const uint8_t *enc, size_t len, uint8_t frame[8])
{
    size_t from = (size_t)k * CAN_CH_PIECE_BYTES;

    memset(frame, 0, 8U);
    if (enc == NULL || k >= can_ch_pieces(len)) {
        return;
    }
    frame[0] = (uint8_t)channel;
    frame[1] = (uint8_t)k;
    frame[2] = (uint8_t)len;
    for (size_t i = 0; i < CAN_CH_PIECE_BYTES && from + i < len; i++) {
        frame[3U + i] = enc[from + i];
    }
}

/* ---- values ---- */

/* Round to nearest (halves away from zero) and limit to lo..hi; NaN gives 0. */
static int64_t to_int(double q, int64_t lo, int64_t hi)
{
    int64_t t;
    double frac;

    if (isnan(q)) {
        return 0;
    }
    if (q >= (double)hi) {
        return hi;
    }
    if (q <= (double)lo) {
        return lo;
    }
    t = (int64_t)q;                     /* |q| < 2^32 here, truncates toward zero */
    frac = q - (double)t;
    if (frac >= 0.5) {
        t++;
    } else if (frac <= -0.5) {
        t--;
    }
    return t < lo ? lo : (t > hi ? hi : t);
}

static float to_float(double v, double q)
{
    if (isnan(q)) {
        return u32_to_float(0x7FC00000UL);
    }
    if (isinf(q)) {
        if (isinf(v)) {
            return q > 0.0 ? u32_to_float(0x7F800000UL) : u32_to_float(0xFF800000UL);
        }
        return q > 0.0 ? FLT_MAX : -FLT_MAX;            /* finite value, scale too small for a float */
    }
    if (q > (double)FLT_MAX) {
        return FLT_MAX;
    }
    if (q < -(double)FLT_MAX) {
        return -FLT_MAX;
    }
    return (float)q;
}

void can_ch_pack(const struct can_ch_desc *d, const double *values, uint8_t frame[8])
{
    uint32_t off = 0;

    memset(frame, 0, 8U);
    if (d == NULL || values == NULL) {
        return;
    }
    for (uint32_t i = 0; i < d->fields && i < CAN_CH_FIELDS_MAX; i++) {
        const struct can_ch_field *f = &d->field[i];
        uint32_t sz = can_ch_type_size(f->type);
        double q = values[i] / (double)scale_of(f);
        uint32_t raw;

        if (sz == 0U || off + sz > 8U) {
            break;
        }
        switch (f->type) {
        case CAN_CH_F32:
            raw = float_to_u32(to_float(values[i], q));
            break;
        case CAN_CH_I32:
            raw = (uint32_t)(int32_t)to_int(q, INT32_MIN, INT32_MAX);
            break;
        case CAN_CH_U32:
            raw = (uint32_t)to_int(q, 0, (int64_t)UINT32_MAX);
            break;
        case CAN_CH_I16:
            raw = (uint32_t)(int32_t)to_int(q, INT16_MIN, INT16_MAX);
            break;
        case CAN_CH_U16:
            raw = (uint32_t)to_int(q, 0, UINT16_MAX);
            break;
        case CAN_CH_I8:
            raw = (uint32_t)(int32_t)to_int(q, INT8_MIN, INT8_MAX);
            break;
        default:
            raw = (uint32_t)to_int(q, 0, UINT8_MAX);
            break;
        }
        for (uint32_t b = 0; b < sz; b++) {
            frame[off + b] = (uint8_t)(raw >> (8U * b));
        }
        off += sz;
    }
}

double can_ch_unpack(const struct can_ch_desc *d, const uint8_t frame[8], uint32_t field)
{
    uint32_t off = 0, raw = 0, sz;
    double v;

    if (d == NULL || frame == NULL || field >= d->fields || field >= CAN_CH_FIELDS_MAX) {
        return (double)NAN;
    }
    for (uint32_t i = 0; i < field; i++) {
        off += can_ch_type_size(d->field[i].type);
    }
    sz = can_ch_type_size(d->field[field].type);
    if (sz == 0U || off + sz > 8U) {
        return (double)NAN;
    }
    for (uint32_t b = 0; b < sz; b++) {
        raw |= (uint32_t)frame[off + b] << (8U * b);
    }
    switch (d->field[field].type) {
    case CAN_CH_F32:
        v = (double)u32_to_float(raw);
        break;
    case CAN_CH_I32:
        v = (double)(int32_t)raw;
        break;
    case CAN_CH_U32:
        v = (double)raw;
        break;
    case CAN_CH_I16:
        v = (double)(int16_t)(uint16_t)raw;
        break;
    case CAN_CH_U16:
        v = (double)(uint16_t)raw;
        break;
    case CAN_CH_I8:
        v = (double)(int8_t)(uint8_t)raw;
        break;
    default:
        v = (double)(uint8_t)raw;
        break;
    }
    return v * (double)scale_of(&d->field[field]);
}
