/*
 * Host test for node_common.c: node_vformat against snprintf, and the channel registry (registering, the mistakes
 * that are refused, sending, node_get).
 * Build and run with "./node check", or by hand:
 *   gcc -std=gnu11 -Wall -Wextra -fsanitize=address,undefined -I harness/Inc -I common/Inc \
 *       harness/sim/test_common.c harness/Src/node_common.c common/Src/can_channels.c -lm -o /tmp/test_common
 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "node_port.h"

/* ---- what node_common.c needs from a port ---- */

static char last_line[256];
static uint8_t last_data[8];
static uint32_t last_channel;
static int sent_count;

static uint32_t fake_ms;
static int added_count;
static uint32_t last_added;
static bool pretend_stack;                  /* node_port_is_static() says no */

uint32_t node_millis(void)
{
    return fake_ms;
}

void node_port_log_line(const char *line, size_t len)
{
    assert(len < sizeof(last_line));
    memcpy(last_line, line, len);
    last_line[len] = '\0';
}

void node_port_can_send(uint32_t channel, const uint8_t data[8])
{
    last_channel = channel;
    memcpy(last_data, data, 8);
    sent_count++;
}

void node_port_channel_added(uint32_t channel)
{
    last_added = channel;
    added_count++;
}

bool node_port_is_static(const void *p, size_t len)
{
    (void)p;
    (void)len;
    return !pretend_stack;
}

uint32_t node_port_lock(void)
{
    return 0;
}

void node_port_unlock(uint32_t state)
{
    (void)state;
}

/* ---- node_vformat ---- */

static int checked;

static void fmt_into(char *buf, size_t size, const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    node_vformat(buf, size, fmt, ap);
    va_end(ap);
}

/* Both sides get the same arguments. The format is a macro argument so the compiler can check it. */
#define CHECK(fmt, ...)                                                                                          \
    do {                                                                                                         \
        char want[256], got[256];                                                                                \
        snprintf(want, sizeof(want), fmt, __VA_ARGS__);                                                          \
        fmt_into(got, sizeof(got), fmt, __VA_ARGS__);                                                            \
        if (strcmp(want, got) != 0) {                                                                            \
            printf("FAIL %s\n  printf: [%s]\n  node:   [%s]\n", fmt, want, got);                                 \
            exit(1);                                                                                             \
        }                                                                                                        \
        checked++;                                                                                               \
    } while (0)

#define CHECK_STR(want, fmt, ...)                                                                                \
    do {                                                                                                         \
        char got[256];                                                                                           \
        fmt_into(got, sizeof(got), fmt, __VA_ARGS__);                                                            \
        if (strcmp(want, got) != 0) {                                                                            \
            printf("FAIL %s\n  want: [%s]\n  node: [%s]\n", fmt, want, got);                                     \
            exit(1);                                                                                             \
        }                                                                                                        \
        checked++;                                                                                               \
    } while (0)

static void test_integers(void)
{
    static const int vals[] = { 0, 1, -1, 7, 42, -42, 99, 100, 12345, -12345, 2147483647, -2147483647 - 1 };
    static const unsigned uvals[] = { 0U, 1U, 255U, 4096U, 4294967295U, 0xDEADBEEFU };
    static const long lvals[] = { 0L, 5L, -5L, 123456789L, -123456789L };

    for (size_t i = 0; i < sizeof(vals) / sizeof(vals[0]); i++) {
        int v = vals[i];
        CHECK("%d", v);
        CHECK("%i", v);
        CHECK("%5d", v);
        CHECK("%-5d|", v);
        CHECK("%05d", v);
        CHECK("%.3d", v);
        CHECK("%8.3d", v);
        CHECK("%-8.3d|", v);
        CHECK("%.0d", v);
        CHECK("%2d", v);
        CHECK("a%db", v);
    }
    for (size_t i = 0; i < sizeof(uvals) / sizeof(uvals[0]); i++) {
        unsigned v = uvals[i];
        CHECK("%u", v);
        CHECK("%x", v);
        CHECK("%X", v);
        CHECK("%08x", v);
        CHECK("%8X", v);
        CHECK("%-8x|", v);
        CHECK("%.4x", v);
        CHECK("%10u", v);
        CHECK("%010u", v);
    }
    for (size_t i = 0; i < sizeof(lvals) / sizeof(lvals[0]); i++) {
        long v = lvals[i];
        CHECK("%ld", v);
        CHECK("%8ld", v);
        CHECK("%08li", v);
        CHECK("%lu", (unsigned long)v);
        CHECK("%lx", (unsigned long)v);
        CHECK("%lX", (unsigned long)v);
    }
    CHECK("%ld", 9223372036854775807L);
    CHECK("%lu", 18446744073709551615UL);
}

static void test_text(void)
{
    CHECK("%c", 'x');
    CHECK("%3c|", 'x');
    CHECK("%-3c|", 'x');
    CHECK("%s", "hello");
    CHECK("%10s|", "hello");
    CHECK("%-10s|", "hello");
    CHECK("%.2s", "hello");
    CHECK("%8.3s|", "hello");
    CHECK("%s", "");
    CHECK("%3s|", "toolong");
    CHECK("100%%%s", "!");
    CHECK("%s=%d (%x)", "id", 12, 255);
    CHECK_STR("(null)", "%s", (const char *)NULL);
    CHECK_STR("[ (null)]", "[%7s]", (const char *)NULL);
    CHECK_STR("%q", "%q", 1);
    CHECK_STR("%5k|", "%5k|", 1);
    CHECK_STR("50%", "50%", 1);
    CHECK_STR("a%", "a%%", 1);
    CHECK_STR("x%-", "x%-", 1);
}

static void test_floats(void)
{
    static const double vals[] = {
        0.0, -0.0, 1.0, -1.0, 0.5, -0.5, 0.25, 0.125, 1.5, 2.5, 3.5, 0.15, 0.25, 0.35, 2.675, 1.005, 9.999, 99.995,
        9.9999995, 0.0000004, 0.0000005, 0.0000015, 0.001, -0.001, -0.004, -0.006, 0.999999, 0.9999995, 0.99999949,
        123.456, -123.456, 3.14159265358979, 1e9, 1e10, 123456789.123456789, 4294967296.5, 9007199254740993.0, 1e15,
        1e17, 999999999999999999.0, 12.5, 41.5, 3.0, 1234.5678, 0.1, 0.2, 0.3, 100.0, 5.0e-7,
    };

    for (size_t i = 0; i < sizeof(vals) / sizeof(vals[0]); i++) {
        double v = (double)(float)vals[i];             /* %f takes a float: the same value for printf */
        CHECK("%f", v);
        CHECK("%.0f", v);
        CHECK("%.1f", v);
        CHECK("%.2f", v);
        CHECK("%.3f", v);
        CHECK("%.4f", v);
        CHECK("%.6f", v);
        CHECK("%.9f", v);
        CHECK("%8.2f|", v);
        CHECK("%-8.2f|", v);
        CHECK("%08.2f", v);
        CHECK("%12.3f", v);
        CHECK("%012.3f", v);
        CHECK("%5.0f|", v);
        CHECK("%lf", v);
    }

    CHECK_STR("nan", "%f", NAN);
    CHECK_STR("inf", "%f", INFINITY);
    CHECK_STR("-inf", "%f", -INFINITY);
    CHECK_STR("   nan|", "%6.2f|", NAN);
    CHECK_STR("ovf", "%f", 1e19);
    CHECK_STR("ovf", "%.2f", -1e30);
    CHECK_STR("10.00", "%.2f", 9.999);
    CHECK_STR("-0.00", "%.2f", -0.001);
    CHECK_STR("1.000000", "%f", 1.0);

    /* A float argument is promoted to double by the caller: same thing. */
    float f = 12.5f;
    CHECK("%.3f", (double)f);
    CHECK("%.1f", (double)0.1f);
    /* Float precision: 7 digits are real, a float is not a double. */
    CHECK_STR("0.100000", "%f", 0.1);                    /* the double 0.1 becomes the float 0.1f */
    CHECK_STR("16777216.00", "%.2f", 16777216.0);

    /* Random values over many magnitudes; precision 0..9. Compared digit for digit with the C library. */
    srand(12345);
    for (int i = 0; i < 200000; i++) {
        double mant = (double)rand() / RAND_MAX;
        int e = rand() % 25 - 8;                        /* 1e-8 .. 1e16 */
        double v = (double)(float)(mant * pow(10.0, e));
        if (rand() & 1) {
            v = -v;
        }
        switch (rand() % 10) {
        case 0: CHECK("%.0f", v); break;
        case 1: CHECK("%.1f", v); break;
        case 2: CHECK("%.2f", v); break;
        case 3: CHECK("%.3f", v); break;
        case 4: CHECK("%.4f", v); break;
        case 5: CHECK("%.5f", v); break;
        case 6: CHECK("%f", v); break;
        case 7: CHECK("%.7f", v); break;
        case 8: CHECK("%.8f", v); break;
        default: CHECK("%.9f", v); break;
        }
    }
    /* Values that are exact multiples of small fractions: ties and near ties. */
    for (int i = 0; i < 20000; i++) {
        double v = (double)(float)((double)(rand() % 100000) / 1024.0);
        CHECK("%.2f", v);
        CHECK("%.3f", v);
        CHECK("%.0f", v);
        v = (double)(float)((double)(rand() % 100000) / 1000.0);
        CHECK("%.1f", v);
        CHECK("%.2f", v);
    }
}

static void test_truncation(void)
{
    char buf[8];
    char big[300];

    fmt_into(buf, sizeof(buf), "%s", "0123456789");
    assert(strcmp(buf, "0123456") == 0);
    fmt_into(buf, 1, "%s", "abc");
    assert(buf[0] == '\0');
    fmt_into(buf, sizeof(buf), "%d", 12);
    assert(strcmp(buf, "12") == 0);
    checked += 3;

    /* The log line is cut to 119 characters. */
    memset(big, 'a', sizeof(big) - 1);
    big[sizeof(big) - 1] = '\0';
    node_log("%s", big);
    assert(strlen(last_line) == 119);
    node_log("v=%d f=%.2f s=%s", -7, 1.5, "ok");
    assert(strcmp(last_line, "v=-7 f=1.50 s=ok") == 0);
    checked += 2;
}

/* ---- channels ---- */

static const struct node_field wheel_fields[] = {
    { "speed", "km/h", NODE_F32, 0 },
    { "pulses", "Hz", NODE_F32, 0 },
};
static const struct node_field mixed_fields[] = {
    { "temp", "deg C", NODE_I16, 0.25f },
    { "count", "", NODE_U8, 0 },
    { "big", "m", NODE_I32, 0.001f },
};
static const struct node_field too_big_fields[] = {
    { "speed", "km/h", NODE_F32, 0 },
    { "pulses", "Hz", NODE_F32, 0 },
    { "temp", "deg C", NODE_I16, 0 },
};

#define COUNT(t) (sizeof(t) / sizeof((t)[0]))
#define LOG_HAS(text) (strstr(last_line, text) != NULL)

/* A refused registration: false, the log says why (text), nothing registered. */
static void refused(bool ok, const char *text)
{
    assert(!ok);
    if (!LOG_HAS(text)) {
        fprintf(stderr, "expected \"%s\" in the log, got \"%s\"\n", text, last_line);
        abort();
    }
    checked++;
}

/* Each call is a new mistake after more than a second: the complaint is not hidden by the rate limit. */
#define REFUSED(call, text) do { fake_ms += 1000; refused((call), (text)); } while (0)

static void test_register_and_send(void)
{
    struct can_ch_desc d;
    uint32_t gen;

    assert(node_channels_registered() == 0 && node_channels_generation() == 0);
    assert(!node_channel_desc(0, &d));
    assert(node_channel(0, "wheel", wheel_fields, COUNT(wheel_fields)));
    assert(node_channels_registered() == 1 && node_channels_generation() == 1);
    assert(added_count == 1 && last_added == 0);
    assert(node_channel_desc(0, &d) && strcmp(d.name, "wheel") == 0 && d.fields == 2 &&
           strcmp(d.field[1].name, "pulses") == 0 && strcmp(d.field[0].unit, "km/h") == 0 && d.field[0].type == CAN_CH_F32);

    /* f32: 12.5 = 0x41480000, little endian */
    assert(node_send(0, 12.5f, -1.0f));
    static const uint8_t f_expect[8] = { 0x00, 0x00, 0x48, 0x41, 0x00, 0x00, 0x80, 0xBF };
    assert(last_channel == 0 && memcmp(last_data, f_expect, 8) == 0);
    assert(node_get(wheel_fields, COUNT(wheel_fields), last_data, 0) == 12.5f);
    assert(node_get(wheel_fields, COUNT(wheel_fields), last_data, 1) == -1.0f);
    assert(node_get_f32(last_data, 1) == -1.0f);                    /* the raw getters still work */
    assert(node_send(0, 1, 2));                                     /* integers are fine as values */
    assert(node_get_f32(last_data, 0) == 1.0f);

    /* the same again is fine and changes nothing; the same with another table of equal content as well */
    gen = node_channels_generation();
    assert(node_channel(0, "wheel", wheel_fields, COUNT(wheel_fields)));
    assert(node_channels_generation() == gen && added_count == 1);

    /* mixed types and scales: i16 * 0.25, u8, i32 * 0.001; rounded to nearest, limited to the range */
    assert(node_channel(31, "mixed", mixed_fields, COUNT(mixed_fields)));
    assert(node_channels_registered() == 0x80000001U && last_added == 31 && added_count == 2);
    assert(node_send(31, -20.5f, 200, 1234.5678f));
    static const uint8_t m_expect[8] = { 0xAE, 0xFF, 200, 0x88, 0xD6, 0x12, 0x00, 0x00 };   /* -82, 200, 1234568 */
    assert(last_channel == 31 && memcmp(last_data, m_expect, 7) == 0 && last_data[7] == 0);
    assert(node_get(mixed_fields, COUNT(mixed_fields), last_data, 0) == -20.5f);
    assert(node_get(mixed_fields, COUNT(mixed_fields), last_data, 1) == 200.0f);
    assert(fabsf(node_get(mixed_fields, COUNT(mixed_fields), last_data, 2) - 1234.568f) < 1e-3f);
    assert(node_send(31, 1e9f, 300, -1e12f));                         /* limited to the range of each type */
    assert(node_get(mixed_fields, COUNT(mixed_fields), last_data, 0) == 8191.75f);
    assert(node_get(mixed_fields, COUNT(mixed_fields), last_data, 1) == 255.0f);
    assert(fabsf(node_get(mixed_fields, COUNT(mixed_fields), last_data, 2) + 2147483.648f) < 0.5f);
    assert(node_send(31, NAN, -5, 0.0f));                            /* NaN gives 0 in an integer, u8 stops at 0 */
    assert(node_get(mixed_fields, COUNT(mixed_fields), last_data, 0) == 0.0f);
    assert(node_get(mixed_fields, COUNT(mixed_fields), last_data, 1) == 0.0f);
    checked += 30;

    /* node_send_raw: exact integers, no scale; the limits are the type's; node_get_raw reads them back */
    assert(node_send_raw(31, -82, 200, 2147483647LL));
    assert(node_get_raw(mixed_fields, COUNT(mixed_fields), last_data, 0) == -82);
    assert(node_get_raw(mixed_fields, COUNT(mixed_fields), last_data, 1) == 200);
    assert(node_get_raw(mixed_fields, COUNT(mixed_fields), last_data, 2) == 2147483647LL);
    assert(node_send_raw(31, -40000, 300, -2147483648LL - 5));
    assert(node_get_raw(mixed_fields, COUNT(mixed_fields), last_data, 0) == -32768);
    assert(node_get_raw(mixed_fields, COUNT(mixed_fields), last_data, 1) == 255);
    assert(node_get_raw(mixed_fields, COUNT(mixed_fields), last_data, 2) == -2147483648LL);
    assert(node_send_raw(31, 1, 2, 16777217));                      /* 2^24 + 1: not a float */
    assert(node_get_raw(mixed_fields, COUNT(mixed_fields), last_data, 2) == 16777217);
    {
        static const struct node_field big[] = { { "ms", "ms", NODE_U32, 0 }, { "lat", "deg", NODE_I32, 1e-7f } };
        const int64_t v[2] = { 4294967295LL, 473456789LL };

        assert(node_channel(30, "big", big, 2));
        assert(node_send_raw_values(30, v, 2));
        assert(node_get_raw(big, 2, last_data, 0) == 4294967295LL && node_get_raw(big, 2, last_data, 1) == 473456789LL);
        assert(node_send_raw(30, 86399999U, -1223456789));
        assert(node_get_raw(big, 2, last_data, 0) == 86399999 && node_get_raw(big, 2, last_data, 1) == -1223456789LL);
        assert(fabsf(node_get(big, 2, last_data, 1) + 122.3456789f) < 1e-4f);
    }
    assert(node_send_raw(0, 3, -7));                                /* raw on a float field: converted to float */
    assert(node_get_f32(last_data, 0) == 3.0f && node_get_f32(last_data, 1) == -7.0f);
    assert(node_get_raw(wheel_fields, 2, last_data, 1) == -7);
    checked += 16;

    /* special floats survive in an f32 */
    assert(node_send(0, INFINITY, NAN));
    assert(isinf(node_get(wheel_fields, 2, last_data, 0)) && isnan(node_get(wheel_fields, 2, last_data, 1)));
    checked += 2;
}

static void test_refused(void)
{
    static const struct node_field ok1[] = { { "a", "", NODE_U8, 0 } };
    static const struct node_field dup_field[] = { { "a", "", NODE_U8, 0 }, { "a", "x", NODE_U8, 0 } };
    static const struct node_field quote[] = { { "a\"b", "", NODE_U8, 0 } };
    static const struct node_field ctl[] = { { "a", "m\n", NODE_U8, 0 } };
    static const struct node_field bad_type[] = { { "a", "", (enum node_type)9, 0 } };
    static const struct node_field nan_scale[] = { { "a", "", NODE_I16, NAN } };
    static const struct node_field long_field[] = { { "abcdefghijkl", "", NODE_U8, 0 } };
    static const struct node_field long_unit[] = { { "a", "kilometer", NODE_U8, 0 } };
    static const struct node_field empty_field[] = { { "", "", NODE_U8, 0 } };
    static const struct node_field null_field[] = { { NULL, "", NODE_U8, 0 } };
    static const struct node_field nine[9] = { { "a", "", NODE_U8, 0 } };
    static const struct node_field other[] = { { "a", "", NODE_U16, 0 } };
    uint32_t mask = node_channels_registered();
    int added = added_count;

    fake_ms = 100000;
    REFUSED(node_channel(32, "x", ok1, 1), "channel 32 does not exist");
    REFUSED(node_channel(5, NULL, ok1, 1), "the name is NULL");
    REFUSED(node_channel(5, "x", NULL, 1), "field table is NULL");
    REFUSED(node_channel(5, "x", ok1, 0), "needs 1 to 8 fields, you gave 0");
    REFUSED(node_channel(5, "x", nine, 9), "needs 1 to 8 fields, you gave 9");
    REFUSED(node_channel(5, "", ok1, 1), "channel name is empty");
    REFUSED(node_channel(5, "0123456789abcdef", ok1, 1), "channel name is longer than 15");
    REFUSED(node_channel(5, "a\"b", ok1, 1), "channel name has a character that is not allowed (position 1)");
    REFUSED(node_channel(5, "a\\b", ok1, 1), "channel name has a character that is not allowed");
    REFUSED(node_channel(5, "\x01", ok1, 1), "channel name has a character that is not allowed (position 0)");
    REFUSED(node_channel(5, "x", quote, 1), "name of field 0 has a character that is not allowed");
    REFUSED(node_channel(5, "x", ctl, 1), "unit of field 0 has a character that is not allowed (position 1)");
    REFUSED(node_channel(5, "x", long_field, 1), "name of field 0 is longer than 11");
    REFUSED(node_channel(5, "x", long_unit, 1), "unit of field 0 is longer than 7");
    REFUSED(node_channel(5, "x", empty_field, 1), "name of field 0 is empty");
    REFUSED(node_channel(5, "x", null_field, 1), "of field 0 is NULL or not static");
    REFUSED(node_channel(5, "x", bad_type, 1), "field 0 (a) has no valid type");
    REFUSED(node_channel(5, "x", nan_scale, 1), "scale of field 0 (a) is not a number");
    REFUSED(node_channel(5, "x", dup_field, 2), "two fields are called \"a\"");
    REFUSED(node_channel(5, "x", too_big_fields, COUNT(too_big_fields)),
            "the fields need 10 bytes, 8 fit. Use i16 or i8 with a scale. Sizes: speed 4 + pulses 4 + temp 2");
    pretend_stack = true;
    REFUSED(node_channel(5, "x", ok1, 1), "the name is not in static memory");
    pretend_stack = false;
    assert(node_channels_registered() == mask && added_count == added);

    /* channel 0 is taken: the same content is fine, other content is refused; names are unique on the node */
    assert(node_channel(0, "wheel", wheel_fields, COUNT(wheel_fields)));
    REFUSED(node_channel(0, "wheel", other, 1), "already registered as \"wheel\" with other fields");
    REFUSED(node_channel(0, "whee", wheel_fields, COUNT(wheel_fields)), "already registered as \"wheel\"");
    REFUSED(node_channel(7, "wheel", ok1, 1), "the name \"wheel\" is already used by channel 0");
    assert(node_channels_registered() == mask && added_count == added);

    /* a table that is not static is refused, also for a field's strings */
    pretend_stack = true;
    REFUSED(node_channel(6, "ok", ok1, 1), "not in static memory");
    pretend_stack = false;
    assert(node_channel(6, "ok", ok1, 1) && node_channels_registered() == (mask | 1U << 6));

    /* sending mistakes */
    int sent = sent_count;
    fake_ms += 5000;
    REFUSED(node_send(33, 1), "node_send: channel 33 does not exist");
    REFUSED(node_send(9, 1), "node_send(9): channel 9 is not registered. Call node_channel(9, ...)");
    REFUSED(node_send(0, 1), "node_send(0): 1 values given but channel 0 (wheel) has 2 fields");
    REFUSED(node_send(0, 1, 2, 3), "3 values given but channel 0 (wheel) has 2 fields");
    REFUSED(node_send_values(0, NULL, 2), "2 fields");
    REFUSED(node_send_raw_values(0, NULL, 2), "node_send_raw(0)");
    REFUSED(node_send_raw(0, 1), "node_send_raw(0): 1 values given but channel 0 (wheel) has 2 fields");
    assert(sent_count == sent);
    checked += 3;
}

static void test_rate_limit(void)
{
    fake_ms += 10000;
    last_line[0] = '\0';
    assert(!node_send(20, 1) && LOG_HAS("channel 20 is not registered"));     /* the first complaint is said */
    last_line[0] = '\0';
    fake_ms += 999;
    assert(!node_send(20, 1) && last_line[0] == '\0');                        /* the same again within 1 s: silent */
    assert(!node_send(20, 1, 2) && last_line[0] == '\0');                     /* also with another kind of mistake */
    assert(!node_send(21, 1) && LOG_HAS("channel 21 is not registered"));     /* another channel is not hidden */
    fake_ms += 1;
    assert(!node_send(20, 1) && LOG_HAS("channel 20 is not registered"));     /* and after a second it is said again */
    checked += 5;
}

static void test_get(void)
{
    uint8_t d[8] = { 0xFF, 0xFF, 0x10, 0x27, 0x80, 0, 0, 0 };

    assert(node_get(mixed_fields, COUNT(mixed_fields), d, 0) == -0.25f);         /* i16 -1 * 0.25 */
    assert(node_get(mixed_fields, COUNT(mixed_fields), d, 1) == 16.0f);          /* u8 0x10 */
    fake_ms += 5000;
    assert(node_get(mixed_fields, COUNT(mixed_fields), d, 3) == 0.0f && LOG_HAS("index 3"));
    assert(node_get(NULL, 2, d, 0) == 0.0f && node_get_raw(NULL, 2, d, 0) == 0);
    assert(node_get(wheel_fields, 2, NULL, 0) == 0.0f);
    assert(node_get(wheel_fields, 0, d, 0) == 0.0f);
    checked += 6;

    /* getters tolerate bad input */
    assert(node_get_f32(NULL, 0) == 0.0f && node_get_i32(NULL, 0) == 0 && node_get_i16(NULL, 0) == 0);
    assert(node_get_i32(d, 99) == 0);
    static const uint8_t h[8] = { 0xFF, 0xFF, 0x02, 0x01, 0x00, 0x80, 0xFF, 0x7F };
    assert(node_get_i16(h, 0) == -1 && node_get_i16(h, 1) == 258 && node_get_i16(h, 2) == -32768 &&
           node_get_i16(h, 3) == 32767 && node_get_i16(h, 4) == 0);
    assert(node_get_i32(h, 0) == 0x0102FFFF && node_get_i32(h, 1) == 0x7FFF8000);
    checked += 4;
}

int main(void)
{
    test_integers();
    test_text();
    test_floats();
    test_truncation();
    test_register_and_send();
    test_refused();
    test_rate_limit();
    test_get();
    printf("test_common: %d checks passed\n", checked);
    return 0;
}
