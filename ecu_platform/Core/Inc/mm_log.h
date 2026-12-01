/*
 * RAM ring log, readable over SWD (MORSELIB radio stack). Usable from any context including ISRs.
 * gdb: x/s g_mm_log.buf (when wrapped == 0 the text is buf[0 .. head)); when wrapped != 0 the oldest byte is buf[head].
 */
#ifndef MM_LOG_H
#define MM_LOG_H

#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>

#define MM_LOG_MAGIC     0x106B0001UL
#define MM_LOG_BUF_SIZE  32768U

struct mm_log {
    uint32_t magic;     /* MM_LOG_MAGIC */
    uint32_t head;      /* index of the next byte to be written */
    uint32_t wrapped;   /* 1 once the ring has wrapped at least once */
    char     buf[MM_LOG_BUF_SIZE];
};

extern volatile struct mm_log g_mm_log;

void mm_log_write(const uint8_t *data, size_t len);
int  mm_log_printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
int  mm_log_vprintf(const char *fmt, va_list ap);

#endif /* MM_LOG_H */
