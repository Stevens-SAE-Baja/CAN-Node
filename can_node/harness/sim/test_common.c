/*
 * Host test for node_common.c: node_vformat against snprintf, and CAN packing round trips.
 * Build and run with "./node check", or by hand:
 *   gcc -std=gnu11 -Wall -Wextra -fsanitize=address,undefined -I can_node/harness/Inc \
 *       can_node/harness/sim/test_common.c can_node/harness/Src/node_common.c -o /tmp/test_common && /tmp/test_common
 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "node_port.h"
#include "node_telemetry.h"

/* ---- what node_common.c needs from a port ---- */

static char last_line[256];
static uint8_t last_data[8];
static uint32_t last_channel;
static char last_layout;
static int sent_count;

static uint32_t fake_ms;
static int telemetry_count;
static uint32_t last_type;

uint32_t node_millis(void)
{
    return fake_ms;
}

void node_port_telemetry_send(uint32_t type, const uint8_t data[8])
{
    last_type = type;
    memcpy(last_data, data, 8);
    telemetry_count++;
}

void node_port_log_line(const char *line, size_t len)
{
    assert(len < sizeof(last_line));
    memcpy(last_line, line, len);
    last_line[len] = '\0';
}

void node_port_can_send(uint32_t channel, const uint8_t data[8], char layout)
{
    last_channel = channel;
    memcpy(last_data, data, 8);
    last_layout = layout;
    sent_count++;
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

static void test_doubles(void)
{
    static const double vals[] = {
        0.0, -0.0, 1.0, -1.0, 0.5, -0.5, 0.25, 0.125, 1.5, 2.5, 3.5, 0.15, 0.25, 0.35, 2.675, 1.005, 9.999, 99.995,
        9.9999995, 0.0000004, 0.0000005, 0.0000015, 0.001, -0.001, -0.004, -0.006, 0.999999, 0.9999995, 0.99999949,
        123.456, -123.456, 3.14159265358979, 1e9, 1e10, 123456789.123456789, 4294967296.5, 9007199254740993.0, 1e15,
        1e17, 999999999999999999.0, 12.5, 41.5, 3.0, 1234.5678, 0.1, 0.2, 0.3, 100.0, 5.0e-7,
    };

    for (size_t i = 0; i < sizeof(vals) / sizeof(vals[0]); i++) {
        double v = vals[i];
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
    CHECK_STR("ovf", "%.2f", -1e300);
    CHECK_STR("10.00", "%.2f", 9.999);
    CHECK_STR("-0.00", "%.2f", -0.001);
    CHECK_STR("1.000000", "%f", 1.0);

    /* A float argument is promoted to double by the caller: same thing. */
    float f = 12.5f;
    CHECK("%.3f", f);
    CHECK("%.1f", 0.1f);

    /* Random values over many magnitudes; precision 0..9. Compared digit for digit with the C library. */
    srand(12345);
    for (int i = 0; i < 200000; i++) {
        double mant = (double)rand() / RAND_MAX;
        int e = rand() % 25 - 8;                        /* 1e-8 .. 1e16 */
        double v = mant * pow(10.0, e);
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
        double v = (double)(rand() % 100000) / 1024.0;
        CHECK("%.2f", v);
        CHECK("%.3f", v);
        CHECK("%.0f", v);
        v = (double)(rand() % 100000) / 1000.0;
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

/* ---- packing ---- */

static void test_packing(void)
{
    /* f32: 12.5 = 0x41480000, little endian */
    assert(node_can_send_f32(0, 12.5f, -1.0f));
    assert(last_channel == 0 && last_layout == 'f');
    static const uint8_t f_expect[8] = { 0x00, 0x00, 0x48, 0x41, 0x00, 0x00, 0x80, 0xBF };
    assert(memcmp(last_data, f_expect, 8) == 0);
    assert(node_get_f32(last_data, 0) == 12.5f);
    assert(node_get_f32(last_data, 1) == -1.0f);
    assert(node_get_f32(last_data, 2) == 0.0f);

    assert(node_can_send_i32(5, -2, 0x01020304));
    assert(last_channel == 5 && last_layout == 'i');
    static const uint8_t i_expect[8] = { 0xFE, 0xFF, 0xFF, 0xFF, 0x04, 0x03, 0x02, 0x01 };
    assert(memcmp(last_data, i_expect, 8) == 0);
    assert(node_get_i32(last_data, 0) == -2);
    assert(node_get_i32(last_data, 1) == 0x01020304);
    assert(node_get_i32(last_data, 2) == 0);

    assert(node_can_send_i16(3, -1, 258, -32768, 32767));
    assert(last_channel == 3 && last_layout == 'h');
    static const uint8_t h_expect[8] = { 0xFF, 0xFF, 0x02, 0x01, 0x00, 0x80, 0xFF, 0x7F };
    assert(memcmp(last_data, h_expect, 8) == 0);
    assert(node_get_i16(last_data, 0) == -1);
    assert(node_get_i16(last_data, 1) == 258);
    assert(node_get_i16(last_data, 2) == -32768);
    assert(node_get_i16(last_data, 3) == 32767);
    assert(node_get_i16(last_data, 4) == 0);

    static const uint8_t raw[3] = { 1, 2, 3 };
    assert(node_can_send_bytes(1, raw, 3));
    static const uint8_t b_expect[8] = { 1, 2, 3, 0, 0, 0, 0, 0 };
    assert(last_layout == 'b' && memcmp(last_data, b_expect, 8) == 0);
    assert(node_can_send_bytes(1, NULL, 0));
    assert(node_can_send_bytes(2, "12345678", 8));

    /* special floats survive */
    assert(node_can_send_f32(0, INFINITY, NAN));
    assert(isinf(node_get_f32(last_data, 0)) && isnan(node_get_f32(last_data, 1)));

    /* errors: nothing is sent, the reason is logged */
    int before = sent_count;
    fake_ms = 5000;
    assert(!node_can_send_f32(6, 1.0f, 2.0f));
    assert(strstr(last_line, "channel 6") != NULL);
    assert(!node_can_send_i32(100, 1, 2));
    assert(!node_can_send_i16(6, 1, 2, 3, 4));
    assert(!node_can_send_bytes(6, raw, 3));
    fake_ms += 1000;
    assert(!node_can_send_bytes(0, raw, 9));
    assert(strstr(last_line, "9 bytes") != NULL);
    assert(!node_can_send_bytes(0, NULL, 4));
    assert(sent_count == before);

    /* the complaint comes once per second, not on every call */
    fake_ms += 1000;
    last_line[0] = '\0';
    assert(!node_can_send_i32(7, 1, 2));
    assert(strstr(last_line, "channel 7") != NULL);
    last_line[0] = '\0';
    fake_ms += 999;
    assert(!node_can_send_i32(8, 1, 2) && last_line[0] == '\0');
    fake_ms += 1;
    assert(!node_can_send_i32(9, 1, 2) && strstr(last_line, "channel 9") != NULL);

    /* telemetry: only types 1..9 */
    static const uint8_t frame[8] = { 1, 2, 3, 4, 5, 6, 7, 8 };
    for (uint32_t type = CAN_DATA_GPS_POS; type <= CAN_DATA_IMU_STAT; type++) {
        assert(node_telemetry_send(type, frame) && last_type == type && memcmp(last_data, frame, 8) == 0);
    }
    before = telemetry_count;
    fake_ms += 1000;
    assert(!node_telemetry_send(CAN_DATA_HB, frame) && strstr(last_line, "type 0") != NULL);
    assert(!node_telemetry_send(CAN_DATA_USER_FIRST, frame));
    assert(!node_telemetry_send(1, NULL));
    assert(telemetry_count == before);

    /* getters tolerate bad input */
    assert(node_get_f32(NULL, 0) == 0.0f && node_get_i32(NULL, 0) == 0 && node_get_i16(NULL, 0) == 0);
    assert(node_get_i32(last_data, 99) == 0);
    checked += 40;
}

int main(void)
{
    test_integers();
    test_text();
    test_doubles();
    test_truncation();
    test_packing();
    printf("test_common: %d checks passed\n", checked);
    return 0;
}
