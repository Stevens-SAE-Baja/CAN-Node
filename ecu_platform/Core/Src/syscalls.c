/*
 * Minimal newlib stubs (nosys.specs covers the rest). _sbrk grows the heap
 * from _end up to the bottom of the reserved main stack.
 */
#include <errno.h>
#include <stddef.h>
#include <stdint.h>

#include "mm_log.h"

extern uint8_t _end;
extern uint8_t _estack;
extern uint32_t _Min_Stack_Size;

void *_sbrk(ptrdiff_t incr)
{
    static uint8_t *heap_end;
    const uint8_t *limit = &_estack - (uint32_t)&_Min_Stack_Size;

    if (heap_end == NULL) {
        heap_end = &_end;
    }
    if (heap_end + incr > limit) {
        errno = ENOMEM;
        return (void *)-1;
    }
    uint8_t *prev = heap_end;
    heap_end += incr;
    return prev;
}

/* newlib stdout / stderr go to the RAM log (g_mm_log, readable over SWD). */
int _write(int fd, const char *buf, int len)
{
    if ((fd != 1 && fd != 2) || len < 0) {
        errno = EBADF;
        return -1;
    }
    mm_log_write((const uint8_t *)buf, (size_t)len);
    return len;
}
