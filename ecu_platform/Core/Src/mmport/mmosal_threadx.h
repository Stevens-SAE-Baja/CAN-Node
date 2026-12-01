/*
 * ThreadX implementation of the Morse Micro OS abstraction layer (mmosal.h): extra, non-mmosal entry points.
 */
#ifndef MMOSAL_THREADX_H
#define MMOSAL_THREADX_H

#include <stdint.h>

#ifndef MMOSAL_HEAP_SIZE
#define MMOSAL_HEAP_SIZE 262144U
#endif

/* Scheduling parameters, see mmosal_threadx.c for the priority mapping. */
#define MMOSAL_TX_PRI_TIMER_SERVICE   3U

/* mmosal heap statistics (bytes). */
struct mmosal_heap_stats {
    uint32_t size;          /* total pool size */
    uint32_t in_use;        /* sum of live user allocation sizes */
    uint32_t free_now;      /* bytes currently available in the pool (includes fragmentation) */
    uint32_t min_free;      /* low-water mark of free_now */
    uint32_t alloc_count;   /* successful allocations since boot */
    uint32_t fail_count;    /* failed allocations since boot */
};

/* Last assert / failure record (also kept as a ring in g_mmosal_fail). */
struct mmosal_fail_record {
    uint32_t count;         /* failures logged so far */
    uint32_t pc;
    uint32_t lr;
    uint32_t fileid;
    uint32_t line;
    uint32_t platform_info[4];
};

extern volatile struct mmosal_fail_record g_mmosal_fail;

/* Create the heap and the timer service thread. Idempotent; call from tx_application_define or a thread. */
void mmosal_threadx_init(void);

void mmosal_heap_get_stats(struct mmosal_heap_stats *stats);

#endif /* MMOSAL_THREADX_H */
