/* Host test of common/Src/can_channels.c (includes the .c to reach the static CRC). Build and run: common/test/run.sh */
#include "../Src/can_channels.c"

#include "can_proto.h"

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>

static uint64_t rs = 0x123456789ABCDEFULL;
static uint32_t rnd(void)
{
    rs ^= rs << 13;
    rs ^= rs >> 7;
    rs ^= rs << 17;
    return (uint32_t)(rs >> 16);
}

static void rstr(char *dst, uint32_t max, uint32_t min)
{
    static const char ok[] = "abcXYZ019 _-./:%()[]";
    uint32_t n = min + rnd() % (max - min + 1U);

    for (uint32_t i = 0; i < n; i++) {
        dst[i] = ok[rnd() % (sizeof(ok) - 1U)];
    }
    dst[n] = '\0';
}

static void rand_desc(struct can_ch_desc *d)
{
    uint32_t left = 8;

    memset(d, 0, sizeof(*d));
    rstr(d->name, CAN_CH_NAME_MAX, 1);
    d->fields = (uint8_t)(1U + rnd() % CAN_CH_FIELDS_MAX);
    for (uint32_t i = 0; i < d->fields; i++) {
        struct can_ch_field *f = &d->field[i];
        uint32_t t;

        do {
            t = rnd() % CAN_CH_TYPES;
        } while (can_ch_type_size(t) > left);
        if (left < 4U && rnd() % 2U) {
            t = CAN_CH_U8;
        }
        if (can_ch_type_size(t) > left) {
            d->fields = (uint8_t)i;
            break;
        }
        left -= can_ch_type_size(t);
        f->type = (uint8_t)t;
        rstr(f->name, CAN_CH_FIELD_NAME_MAX, 1);
        rstr(f->unit, CAN_CH_UNIT_MAX, 0);
        f->scale = (rnd() % 4U == 0U) ? 0.0f : ((float)(int32_t)rnd() / 65536.0f);
        if (left == 0U) {
            d->fields = (uint8_t)(i + 1U);
            break;
        }
    }
    if (d->fields == 0U) {
        d->fields = 1;
        d->field[0].type = CAN_CH_U8;
        strcpy(d->field[0].name, "a");
    }
}

static void test_crc(void)
{
    assert(crc16((const uint8_t *)"123456789", 9) == 0x29B1);
    assert(crc16((const uint8_t *)"", 0) == 0xFFFF);
}

static void test_types(void)
{
    assert(can_ch_type_size(CAN_CH_F32) == 4 && can_ch_type_size(CAN_CH_I32) == 4 && can_ch_type_size(CAN_CH_U32) == 4);
    assert(can_ch_type_size(CAN_CH_I16) == 2 && can_ch_type_size(CAN_CH_U16) == 2);
    assert(can_ch_type_size(CAN_CH_I8) == 1 && can_ch_type_size(CAN_CH_U8) == 1);
    assert(can_ch_type_size(CAN_CH_TYPES) == 0 && can_ch_type_size(255) == 0);
    assert(can_ch_data_id(31, 15) == 0x5FF && can_ch_data_id(0, 0) == 0x400 && can_ch_desc_id(15) == 0x70F);
    assert(can_ch_is_data(0x5FF) && !can_ch_is_data(0x600) && !can_ch_is_data(0x3FF));
    assert(can_ch_is_desc(0x70F) && !can_ch_is_desc(0x710) && !can_ch_is_desc(0x6FF));
}

static void test_roundtrip_desc(void)
{
    for (int i = 0; i < 200000; i++) {
        struct can_ch_desc d, e;
        uint8_t enc[CAN_CH_DESC_MAX], enc2[CAN_CH_DESC_MAX];
        size_t n;

        rand_desc(&d);
        assert(can_ch_check(&d) == NULL);
        n = can_ch_encode(&d, enc);
        assert(n >= DESC_MIN_LEN && n <= CAN_CH_DESC_MAX);
        assert(can_ch_decode(&e, enc, n));
        assert(e.fields == d.fields && strcmp(e.name, d.name) == 0);
        assert(can_ch_encode(&e, enc2) == n && memcmp(enc, enc2, n) == 0);
        for (uint32_t k = 0; k < d.fields; k++) {
            assert(e.field[k].type == d.field[k].type && e.field[k].scale == d.field[k].scale);
            assert(strcmp(e.field[k].name, d.field[k].name) == 0 && strcmp(e.field[k].unit, d.field[k].unit) == 0);
        }
        /* any truncation or extension fails */
        for (size_t m = 0; m < n; m++) {
            assert(!can_ch_decode(&e, enc, m));
        }
    }
}

static void test_limits(void)
{
    struct can_ch_desc d;
    uint8_t enc[CAN_CH_DESC_MAX];
    size_t n;

    memset(&d, 0, sizeof(d));
    memset(d.name, 'n', CAN_CH_NAME_MAX);
    d.fields = 8;
    for (int i = 0; i < 8; i++) {
        d.field[i].type = CAN_CH_U8;
        memset(d.field[i].name, 'f', CAN_CH_FIELD_NAME_MAX);
        memset(d.field[i].unit, 'u', CAN_CH_UNIT_MAX);
        d.field[i].scale = -1.5f;
    }
    assert(can_ch_check(&d) == NULL);
    n = can_ch_encode(&d, enc);
    assert(n == CAN_CH_DESC_MAX);
    assert(can_ch_pieces(n) == CAN_CH_PIECES_MAX);
    /* each violation */
    struct can_ch_desc b = d;
    b.fields = 9;                       assert(can_ch_check(&b) && !can_ch_encode(&b, enc));
    b = d; b.fields = 0;                assert(can_ch_check(&b));
    b = d; b.name[0] = 0;               assert(can_ch_check(&b));
    b = d; b.name[0] = '"';             assert(can_ch_check(&b));
    b = d; b.name[0] = '\\';            assert(can_ch_check(&b));
    b = d; b.name[0] = 0x7F;            assert(can_ch_check(&b));
    b = d; b.name[0] = 0x1F;            assert(can_ch_check(&b));
    b = d; b.name[0] = (char)0xC3;      assert(can_ch_check(&b));
    b = d; b.name[CAN_CH_NAME_MAX] = 'x';   assert(can_ch_check(&b));   /* not terminated */
    b = d; b.field[3].name[0] = 0;      assert(can_ch_check(&b));
    b = d; b.field[3].unit[CAN_CH_UNIT_MAX] = 'x';  assert(can_ch_check(&b));
    b = d; b.field[3].type = CAN_CH_TYPES;  assert(can_ch_check(&b));
    b = d; b.field[3].scale = NAN;      assert(can_ch_check(&b));
    b = d; b.field[3].scale = INFINITY; assert(can_ch_check(&b));
    b = d; b.field[0].type = CAN_CH_F32; assert(can_ch_check(&b));     /* 11 bytes */
    assert(can_ch_check(NULL));
    assert(can_ch_encode(NULL, enc) == 0);
    /* 4+4 and 4+2+1+1 are fine */
    b = d; b.fields = 2; b.field[0].type = b.field[1].type = CAN_CH_F32; assert(can_ch_check(&b) == NULL);
    b.field[1].type = CAN_CH_U32; assert(can_ch_check(&b) == NULL);
}

static void test_pieces(void)
{
    for (int i = 0; i < 20000; i++) {
        struct can_ch_desc d, e;
        uint8_t enc[CAN_CH_DESC_MAX], buf[CAN_CH_PIECES_MAX * CAN_CH_PIECE_BYTES], fr[8];
        size_t n;
        uint32_t np, order[CAN_CH_PIECES_MAX], ch = rnd() % 32U;

        rand_desc(&d);
        n = can_ch_encode(&d, enc);
        np = can_ch_pieces(n);
        assert(np == (n + 4) / 5 && np <= CAN_CH_PIECES_MAX);
        for (uint32_t k = 0; k < np; k++) {
            order[k] = k;
        }
        for (uint32_t k = np; k > 1; k--) {         /* shuffle: reordered pieces */
            uint32_t j = rnd() % k, t = order[k - 1];
            order[k - 1] = order[j];
            order[j] = t;
        }
        memset(buf, 0xEE, sizeof(buf));
        for (uint32_t q = 0; q < np; q++) {
            uint32_t k = order[q];
            can_ch_make_piece(ch, k, enc, n, fr);
            assert(fr[0] == ch && fr[1] == k && fr[2] == n);
            memcpy(buf + 5U * k, fr + 3, 5);
            if (k == np - 1U) {                     /* zero padding */
                for (size_t z = n; z < 5U * np; z++) {
                    assert(fr[3U + (z - 5U * k)] == 0);
                }
            }
        }
        assert(can_ch_decode(&e, buf, n));
    }
    uint8_t fr[8], enc[CAN_CH_DESC_MAX] = {1};
    can_ch_make_piece(3, 99, enc, 20, fr);
    for (int i = 0; i < 8; i++) {
        assert(fr[i] == 0);
    }
    assert(can_ch_pieces(0) == 0 && can_ch_pieces(CAN_CH_DESC_MAX + 1) == 0);
}

static void mk(struct can_ch_desc *d, uint32_t t, float scale)
{
    memset(d, 0, sizeof(*d));
    strcpy(d->name, "c");
    d->fields = 1;
    d->field[0].type = (uint8_t)t;
    strcpy(d->field[0].name, "v");
    d->field[0].scale = scale;
}

static double rt(uint32_t t, float scale, float v)
{
    struct can_ch_desc d;
    uint8_t fr[8];

    mk(&d, t, scale);
    can_ch_pack(&d, &v, fr);
    return (double)can_ch_unpack(&d, fr, 0);
}

/* Raw path: pack one raw value, return the raw value read back (exact). */
static int64_t rr(uint32_t t, int64_t v)
{
    struct can_ch_desc d;
    uint8_t fr[8];

    mk(&d, t, 0.5f);                    /* the scale must not matter */
    can_ch_pack_raw(&d, &v, fr);
    return can_ch_unpack_raw(&d, fr, 0);
}

static void test_raw(void)
{
    /* exact 32 bit integers: float cannot do this above 2^24 */
    assert(rr(CAN_CH_I32, 2147483647LL) == 2147483647LL && rr(CAN_CH_I32, -2147483647LL) == -2147483647LL);
    assert(rr(CAN_CH_I32, -2147483648LL) == -2147483648LL);
    assert(rr(CAN_CH_I32, 2147483648LL) == 2147483647LL && rr(CAN_CH_I32, -2147483649LL) == -2147483648LL);
    assert(rr(CAN_CH_U32, 4294967295LL) == 4294967295LL && rr(CAN_CH_U32, 4294967294LL) == 4294967294LL);
    assert(rr(CAN_CH_U32, 4294967296LL) == 4294967295LL && rr(CAN_CH_U32, -1) == 0 && rr(CAN_CH_U32, 16777217LL) == 16777217LL);
    assert(rr(CAN_CH_I32, 16777217LL) == 16777217LL && rr(CAN_CH_I32, INT64_MAX) == INT32_MAX && rr(CAN_CH_I32, INT64_MIN) == INT32_MIN);
    assert(rr(CAN_CH_I16, 40000) == 32767 && rr(CAN_CH_I16, -40000) == -32768 && rr(CAN_CH_I16, -2) == -2);
    assert(rr(CAN_CH_U16, 70000) == 65535 && rr(CAN_CH_U16, -1) == 0 && rr(CAN_CH_U16, 65535) == 65535);
    assert(rr(CAN_CH_I8, 200) == 127 && rr(CAN_CH_I8, -200) == -128 && rr(CAN_CH_I8, -128) == -128);
    assert(rr(CAN_CH_U8, 255) == 255 && rr(CAN_CH_U8, 256) == 255 && rr(CAN_CH_U8, -5) == 0);
    /* F32: the raw value is converted to float, read back truncated */
    assert(rr(CAN_CH_F32, 1234) == 1234 && rr(CAN_CH_F32, -77) == -77);
    {
        struct can_ch_desc d;
        uint8_t fr[8];
        float f = -2.75f;
        float back;

        mk(&d, CAN_CH_F32, 4.0f);
        can_ch_pack(&d, &f, fr);                    /* float -2.75 / 4 on the wire */
        assert(can_ch_unpack_raw(&d, fr, 0) == 0);  /* -0.6875 truncated */
        back = can_ch_unpack(&d, fr, 0);
        assert(back == -2.75f);
        f = 3.99f;
        mk(&d, CAN_CH_F32, 0);
        can_ch_pack(&d, &f, fr);
        assert(can_ch_unpack_raw(&d, fr, 0) == 3);
        f = NAN;
        can_ch_pack(&d, &f, fr);
        assert(can_ch_unpack_raw(&d, fr, 0) == 0);
        f = INFINITY;
        can_ch_pack(&d, &f, fr);
        assert(can_ch_unpack_raw(&d, fr, 0) == INT64_MAX);
        f = -1e30f;
        can_ch_pack(&d, &f, fr);
        assert(can_ch_unpack_raw(&d, fr, 0) == INT64_MIN);
    }
    /* the lat_e7 example: 4 bytes each, a position needs two I32 fields; the scale is 1e-7 degrees */
    {
        struct can_ch_desc d;
        uint8_t fr[8];
        int64_t e7[2] = { 473456789LL, -1223456789LL };     /* 47.3456789 N, 122.3456789 W */
        float deg[2] = { 47.3456789f, -122.3456789f };

        memset(&d, 0, sizeof(d));
        strcpy(d.name, "pos");
        d.fields = 2;
        d.field[0].type = CAN_CH_I32; strcpy(d.field[0].name, "lat"); d.field[0].scale = 1e-7f;
        d.field[1].type = CAN_CH_I32; strcpy(d.field[1].name, "lon"); d.field[1].scale = 1e-7f;
        can_ch_pack_raw(&d, e7, fr);
        assert(can_ch_unpack_raw(&d, fr, 0) == 473456789LL && can_ch_unpack_raw(&d, fr, 1) == -1223456789LL);
        assert(fabsf(can_ch_unpack(&d, fr, 0) - 47.3456789f) < 1e-5f && fabsf(can_ch_unpack(&d, fr, 1) + 122.3456789f) < 1e-4f);
        can_ch_pack(&d, deg, fr);                   /* the float path: only about 0.5 m, not exact */
        assert(llabs(can_ch_unpack_raw(&d, fr, 0) - 473456789LL) < 5000);
        assert(can_ch_unpack_raw(&d, fr, 2) == 0 && can_ch_unpack_raw(&d, fr, 99) == 0);
    }
    /* UTC ms of a day: 86 399 999 is not exact in a float, exact in the raw path */
    assert(rr(CAN_CH_U32, 86399999LL) == 86399999LL && rr(CAN_CH_U32, 86399999LL) != (int64_t)(float)86399999);
    /* the raw path takes NULL and bad descriptions without trouble */
    {
        uint8_t fr[8];
        int64_t v = 5;

        can_ch_pack_raw(NULL, &v, fr);
        assert(fr[0] == 0 && fr[7] == 0);
        assert(can_ch_unpack_raw(NULL, fr, 0) == 0);
    }
}

static void test_values(void)
{
    /* integer limits and rounding, scale 0 = 1 */
    assert(rt(CAN_CH_U8, 0, 255) == 255 && rt(CAN_CH_U8, 0, 256) == 255 && rt(CAN_CH_U8, 0, -1) == 0);
    assert(rt(CAN_CH_I8, 0, -128) == -128 && rt(CAN_CH_I8, 0, -1000) == -128 && rt(CAN_CH_I8, 0, 1e30f) == 127);
    assert(rt(CAN_CH_U16, 0, 65535) == 65535 && rt(CAN_CH_U16, 0, 1e9f) == 65535);
    assert(rt(CAN_CH_I16, 0, -32768) == -32768 && rt(CAN_CH_I16, 0, 32767.4f) == 32767 && rt(CAN_CH_I16, 0, -1e30f) == -32768);
    /* 32 bit integers come back as the nearest float (2^32 and 2^31): exact values need the raw functions */
    assert(rt(CAN_CH_U32, 0, 4294967295.0f) == 4294967296.0 && rt(CAN_CH_U32, 0, 1e30f) == 4294967296.0);
    assert(rt(CAN_CH_I32, 0, -2147483648.0f) == -2147483648.0 && rt(CAN_CH_I32, 0, 2147483647.0f) == 2147483648.0);
    assert(rt(CAN_CH_I32, 0, 3e9f) == 2147483648.0 && rt(CAN_CH_I32, 0, -3e9f) == -2147483648.0);
    assert(rt(CAN_CH_I32, 0, 1000000.0f) == 1000000.0 && rt(CAN_CH_U32, 0, 16777216.0f) == 16777216.0);
    assert(rt(CAN_CH_I16, 0, 1.4f) == 1 && rt(CAN_CH_I16, 0, 1.5f) == 2 && rt(CAN_CH_I16, 0, 1.6f) == 2);
    assert(rt(CAN_CH_I16, 0, -1.4f) == -1 && rt(CAN_CH_I16, 0, -1.5f) == -2 && rt(CAN_CH_I16, 0, -1.6f) == -2);
    assert(rt(CAN_CH_I16, 0, 0.49999997f) == 0);
    assert(rt(CAN_CH_U8, 0, 0.4f) == 0 && rt(CAN_CH_U8, 0, 0.5f) == 1);
    /* NaN and inf */
    assert(rt(CAN_CH_I16, 0, NAN) == 0 && rt(CAN_CH_U32, 0, NAN) == 0 && rt(CAN_CH_I8, 1, NAN) == 0);
    assert(rt(CAN_CH_I16, 0, INFINITY) == 32767 && rt(CAN_CH_I16, 0, -INFINITY) == -32768 && rt(CAN_CH_U16, 0, -INFINITY) == 0);
    assert(isnan(rt(CAN_CH_F32, 0, NAN)));
    assert(rt(CAN_CH_F32, 0, INFINITY) == INFINITY && rt(CAN_CH_F32, 0, -INFINITY) == -INFINITY);
    assert(rt(CAN_CH_F32, 0, FLT_MAX) == (double)FLT_MAX && rt(CAN_CH_F32, 0, -FLT_MAX) == -(double)FLT_MAX);
    assert(rt(CAN_CH_F32, 1e-30f, 1e30f) == (double)(FLT_MAX * 1e-30f));       /* division overflows to inf */
    assert(rt(CAN_CH_I32, 1e-30f, 1e30f) == (double)(2147483648.0f * 1e-30f));
    /* scale */
    assert(rt(CAN_CH_I16, 0.01f, 12.34f) == (double)((float)1234 * 0.01f));
    assert(rt(CAN_CH_U8, 0.5f, 100) == 100);
    assert(rt(CAN_CH_I16, -2.0f, 10) == 10);
    assert(rt(CAN_CH_I16, 0.1f, 1e6f) == (double)((float)32767 * 0.1f));
    assert(fabs(rt(CAN_CH_F32, 0.25f, 3.3f) - 3.3) < 1e-6);
    assert(fabs(rt(CAN_CH_F32, 0, 3.3f) - 3.3) < 1e-6);
    assert(rt(CAN_CH_F32, 0, 0.0f) == 0.0);
    /* raw extremes unpack: f32 of arbitrary bits never traps */
    for (int i = 0; i < 100000; i++) {
        struct can_ch_desc d;
        uint8_t fr[8];

        mk(&d, rnd() % CAN_CH_TYPES, (float)rnd() / 1000.0f);
        for (int b = 0; b < 8; b++) {
            fr[b] = (uint8_t)rnd();
        }
        (void)can_ch_unpack(&d, fr, 0);
        (void)can_ch_unpack_raw(&d, fr, 0);
    }
    /* multi field packing, layout */
    {
        struct can_ch_desc d;
        uint8_t fr[8];
        float v[3] = { 0x1234, -2, 200 };

        memset(&d, 0, sizeof(d));
        strcpy(d.name, "m");
        d.fields = 3;
        d.field[0].type = CAN_CH_U16; strcpy(d.field[0].name, "a");
        d.field[1].type = CAN_CH_I8;  strcpy(d.field[1].name, "b");
        d.field[2].type = CAN_CH_U8;  strcpy(d.field[2].name, "c");
        assert(can_ch_check(&d) == NULL);
        can_ch_pack(&d, v, fr);
        assert(fr[0] == 0x34 && fr[1] == 0x12 && fr[2] == 0xFE && fr[3] == 200 && fr[4] == 0 && fr[7] == 0);
        assert(can_ch_unpack(&d, fr, 0) == 0x1234 && can_ch_unpack(&d, fr, 1) == -2 && can_ch_unpack(&d, fr, 2) == 200);
        assert(isnan(can_ch_unpack(&d, fr, 3)) && isnan(can_ch_unpack(&d, fr, 200)));
    }
    /* random descriptions: pack/unpack agrees within quantisation */
    for (int i = 0; i < 100000; i++) {
        struct can_ch_desc d;
        float v[8];
        int64_t r[8];
        uint8_t fr[8];

        rand_desc(&d);
        for (uint32_t k = 0; k < d.fields; k++) {
            v[k] = ((float)(int32_t)rnd() / 1000.0f);
            r[k] = (int64_t)(int32_t)rnd();
        }
        can_ch_pack(&d, v, fr);
        for (uint32_t k = 0; k < d.fields; k++) {
            double s = d.field[k].scale == 0.0f ? 1.0 : (double)d.field[k].scale, u = (double)can_ch_unpack(&d, fr, k);
            if (d.field[k].type == CAN_CH_F32) {
                assert(fabs(u - v[k]) <= fabs(v[k]) * 1e-6 + 1e-30 || isinf(u / s));
            } else {
                assert(isfinite(u));
            }
        }
        can_ch_pack_raw(&d, r, fr);                 /* raw: exact where the type holds the value */
        for (uint32_t k = 0; k < d.fields; k++) {
            int64_t got = can_ch_unpack_raw(&d, fr, k);
            uint32_t t = d.field[k].type;

            if (t == CAN_CH_I32) {
                assert(got == r[k]);
            } else if (t == CAN_CH_U32) {
                assert(got == (r[k] < 0 ? 0 : r[k]));
            }
        }
    }
}

/* Fuzz: hostile bytes. Guard pages are not used; ASan catches overreads because the input sits in an exact heap block. */
static void fuzz_one(const uint8_t *in, size_t len)
{
    struct can_ch_desc d;
    uint8_t enc[CAN_CH_DESC_MAX];

    if (can_ch_decode(&d, in, len)) {
        size_t n;

        assert(can_ch_check(&d) == NULL);
        n = can_ch_encode(&d, enc);
        assert(n == len && memcmp(enc, in, len) == 0);      /* decode is the exact inverse */
    } else {
        for (size_t i = 0; i < sizeof(d); i++) {
            assert(((uint8_t *)&d)[i] == 0);
        }
    }
}

static void fix_crc(uint8_t *b, size_t n)
{
    uint16_t c = crc16(b, n - 2U);

    b[n - 2U] = (uint8_t)c;
    b[n - 1U] = (uint8_t)(c >> 8);
}

static void test_fuzz(void)
{
    uint32_t ok = 0, total = 0;

    for (int i = 0; i < 3000000; i++) {
        size_t len = rnd() % (CAN_CH_DESC_MAX + 6U);
        uint8_t *b = malloc(len ? len : 1U);

        if (rnd() % 3U == 0U) {                         /* pure noise, sometimes with a valid CRC */
            for (size_t k = 0; k < len; k++) {
                b[k] = (uint8_t)rnd();
            }
            if (len >= 2U && rnd() % 2U) {
                b[0] = 1;
                b[1] = (uint8_t)(1U + rnd() % 8U);
                fix_crc(b, len);
            }
        } else {                                        /* mutated valid description, CRC repaired half of the time */
            struct can_ch_desc d;
            uint8_t enc[CAN_CH_DESC_MAX];
            size_t n;

            rand_desc(&d);
            n = can_ch_encode(&d, enc);
            free(b);
            len = n;
            if (rnd() % 4U == 0U) {
                len = n > 1U ? n - 1U - rnd() % 3U : n;
                if (len > n) len = n;
            }
            b = malloc(len);
            memcpy(b, enc, len);
            for (uint32_t m = rnd() % 4U; m > 0 && len > 0; m--) {
                b[rnd() % len] = (uint8_t)(rnd() % 3U == 0U ? 0U : rnd());
            }
            if (len >= 2U && rnd() % 2U) {
                fix_crc(b, len);
            }
        }
        {
            struct can_ch_desc d;
            total++;
            ok += can_ch_decode(&d, b, len);
        }
        fuzz_one(b, len);
        free(b);
    }
    printf("fuzz: %u inputs, %u decoded\n", total, ok);
    assert(ok > 1000);
    /* fuzz of values: arbitrary descriptions structs (unchecked) must not trap */
    for (int i = 0; i < 1000000; i++) {
        struct can_ch_desc *d = malloc(sizeof(*d));
        float v[8];
        int64_t r[8];
        uint8_t fr[8];

        for (size_t k = 0; k < sizeof(*d); k++) {
            ((uint8_t *)d)[k] = (uint8_t)rnd();
        }
        for (int k = 0; k < 8; k++) {
            uint32_t m = rnd() % 8U;
            v[k] = m == 0 ? NAN : m == 1 ? INFINITY : m == 2 ? -INFINITY : m == 3 ? FLT_MAX : m == 4 ? 1e-45f : (float)(int32_t)rnd() * 1e5f;
            r[k] = (int64_t)(((uint64_t)rnd() << 32) | rnd());
        }
        (void)can_ch_check(d);
        can_ch_pack(d, v, fr);
        for (uint32_t k = 0; k < 10; k++) {
            (void)can_ch_unpack(d, fr, k);
            (void)can_ch_unpack_raw(d, fr, k);
        }
        can_ch_pack_raw(d, r, fr);
        for (uint32_t k = 0; k < 10; k++) {
            (void)can_ch_unpack_raw(d, fr, k);
        }
        free(d);
    }
}

static void test_node_commands(void)
{
    /* node commands (can_proto.h) */
    assert(can_cmd_id(0, 0) == 0x300 && can_cmd_id(15, 15) == 0x3FF && can_cmd_id(2, 5) == 0x325);
    assert(can_cmd_channel(0x325) == 2 && can_cmd_node(0x325) == 5);
    assert(can_is_cmd_id(0x300) && can_is_cmd_id(0x3FF) && !can_is_cmd_id(0x2FF) && !can_is_cmd_id(0x400));
    assert(!can_ch_is_data(0x300) && !can_is_data_id(0x300));
}

int main(void)
{
    test_crc();
    test_types();
    test_limits();
    test_roundtrip_desc();
    test_pieces();
    test_values();
    test_raw();
    test_fuzz();
    test_node_commands();
    puts("can_channels: all tests passed");
    return 0;
}
