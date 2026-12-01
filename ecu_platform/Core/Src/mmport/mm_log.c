/*
 * RAM ring log plus the logging entry points morselib expects (mmosal_printf, mm_hexdump, mm_log_final,
 * mm_logging_init, mmhal_log_write / mmhal_log_flush).
 *
 * Written from the semantics of the MM-IoT-SDK shim mm_shims/mm_logging.c (Apache-2.0, Copyright Morse Micro);
 * the output goes to g_mm_log in RAM instead of a UART.
 */
#include "mm_log.h"
#include "main.h"
#include "mmhal_os.h"
#include "mmlog.h"
#include "mmosal.h"
#include "tx_api.h"
#include <stdio.h>
#include <string.h>

/* Zero-initialised (.bss, no 16 KB image in flash); the magic is stamped on the first write. */
volatile struct mm_log g_mm_log;

#define FMT_BUF_SIZE        384U
#define FMT_BUF_SMALL_SIZE  128U

static TX_MUTEX fmt_mutex;
static volatile int fmt_mutex_ready;
static char fmt_buf[FMT_BUF_SIZE];

static int in_isr(void)
{
    return __get_IPSR() != 0U;
}

void mm_log_write(const uint8_t *data, size_t len)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    g_mm_log.magic = MM_LOG_MAGIC;
    uint32_t head = g_mm_log.head;
    while (len > 0U) {
        uint32_t room = MM_LOG_BUF_SIZE - head;
        uint32_t n = (len < room) ? (uint32_t)len : room;

        memcpy((void *)&g_mm_log.buf[head], data, n);
        head += n;
        data += n;
        len -= n;
        if (head >= MM_LOG_BUF_SIZE) {
            head = 0;
            g_mm_log.wrapped = 1;
        }
    }
    g_mm_log.head = head;
    if (primask == 0U) {
        __enable_irq();
    }
}

static int format_and_write(char *buf, size_t size, const char *fmt, va_list ap)
{
    int len = vsnprintf(buf, size, fmt, ap);

    if (len < 0) {
        return len;
    }
    if ((size_t)len > size - 1U) {
        len = (int)(size - 1U);
    }
    mm_log_write((const uint8_t *)buf, (size_t)len);
    return len;
}

int mm_log_vprintf(const char *fmt, va_list ap)
{
    int ret;

    /* The shared buffer needs a thread that can block on the mutex; ISRs, tx_application_define and early boot use
     * a small on-stack buffer instead. */
    if (!fmt_mutex_ready || in_isr() || tx_thread_identify() == NULL) {
        char small[FMT_BUF_SMALL_SIZE];

        return format_and_write(small, sizeof(small), fmt, ap);
    }
    (void)tx_mutex_get(&fmt_mutex, TX_WAIT_FOREVER);
    ret = format_and_write(fmt_buf, sizeof(fmt_buf), fmt, ap);
    (void)tx_mutex_put(&fmt_mutex);
    return ret;
}

int mm_log_printf(const char *fmt, ...)
{
    va_list ap;
    int ret;

    va_start(ap, fmt);
    ret = mm_log_vprintf(fmt, ap);
    va_end(ap);
    return ret;
}

int mmosal_printf(const char *format, ...)
{
    va_list ap;
    int ret;

    va_start(ap, format);
    ret = mm_log_vprintf(format, ap);
    va_end(ap);
    return ret;
}

void mm_logging_init(void)
{
    g_mm_log.magic = MM_LOG_MAGIC;
    if (!fmt_mutex_ready) {
        if (tx_mutex_create(&fmt_mutex, "mmlog", TX_INHERIT) == TX_SUCCESS) {
            fmt_mutex_ready = 1;
        }
    }
}

int mm_log_final(const char *fmt, ...)
{
    va_list ap;
    char small[FMT_BUF_SMALL_SIZE];
    int ret;

    va_start(ap, fmt);
    ret = format_and_write(small, sizeof(small), fmt, ap);
    va_end(ap);
    return ret;
}

void mmhal_log_write(const uint8_t *data, size_t len)
{
    mm_log_write(data, len);
}

void mmhal_log_flush(void)
{
}

#define DUMP_INLINE_MAXLEN    8U
#define DUMP_OCTETS_PER_GROUP 8U
#define DUMP_OCTETS_PER_LINE  16U

void mm_hexdump(char level, const char *function, unsigned line_number, const char *title, const uint8_t *buf,
                size_t len)
{
    mm_log_printf("%c %s %s[%u] %s", level, mmosal_task_name(), function, line_number, title);
    if (len <= DUMP_INLINE_MAXLEN) {
        while (len-- > 0U) {
            mm_log_printf(" %02x", *buf++);
        }
        mm_log_printf("\n");
        return;
    }
    for (size_t i = 0; i < len; i++) {
        if ((i % DUMP_OCTETS_PER_LINE) == 0U) {
            mm_log_printf("\n");
        } else if ((i % DUMP_OCTETS_PER_GROUP) == 0U) {
            mm_log_printf(" ");
        }
        mm_log_printf(" %02x", buf[i]);
    }
    mm_log_printf("\n");
}
