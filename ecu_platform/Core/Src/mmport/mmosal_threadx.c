/*
 * mmosal (Morse Micro OS abstraction layer) on ThreadX for the STM32H563 ECU.
 *
 * Written against framework/morselib/include/mmosal.h with the semantics of the MM-IoT-SDK platform shims
 * (mm_shims/mmosal_shim_freertos.c, mmosal_shim_alloc.c, mmosal_shim_libc_stubs.c; Apache-2.0, Copyright Morse Micro),
 * re-implemented on ThreadX primitives.
 *
 * Notes
 *  - Heap: one TX_BYTE_POOL in .bss (MMOSAL_HEAP_SIZE). Every allocation carries an 8-byte header (user size + raw
 *    pointer) so the user pointer is 8-byte aligned and realloc works. newlib's malloc family is routed here too.
 *    ThreadX cannot release memory from an ISR, so allocation and free are refused in ISR context.
 *  - Task priorities (ThreadX: lower number = higher priority; led thread = 10, eth = 8, sd = 14):
 *        MMOSAL_TASK_PRI_HIGH -> 4    timer service thread -> 3
 *        MMOSAL_TASK_PRI_NORM -> 6
 *        MMOSAL_TASK_PRI_LOW  -> 8
 *        MMOSAL_TASK_PRI_MIN  -> 12   (below the led thread)
 *        MMOSAL_TASK_PRI_IDLE -> 15
 *    Stack sizes are given by morselib in 32-bit words (FreeRTOS usStackDepth), so bytes = words * 4.
 *  - Timers: TX_TIMER_PROCESS_IN_ISR runs ThreadX timer callbacks in the SysTick ISR. morselib callbacks expect task
 *    context (FreeRTOS timer daemon), so the ThreadX expiry only queues the timer for the "mmosal_tmr" thread, which
 *    invokes the user callback.
 *  - Queues: ring buffer + two counting semaphores, arbitrary item size (TX_QUEUE is limited to 16 words).
 */
#include "mmosal_threadx.h"
#include "main.h"
#include "mm_log.h"
#include "mmlog.h"
#include "mmosal.h"
#include "tx_api.h"
#include <errno.h>
#include <reent.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define NAME_LEN            16U
#define TASK_TIME_SLICE     10U
#define TMR_STACK_BYTES     6144U
#define TMR_IDLE_WAKE_MS    1000U
#define DEAD_TASK_GRACE_MS  500U
#define MAX_FOREIGN_TASKS   8U

static inline uint32_t irq_lock(void)
{
    uint32_t p = __get_PRIMASK();

    __disable_irq();
    return p;
}

static inline void irq_unlock(uint32_t p)
{
    if (p == 0U) {
        __enable_irq();
    }
}

static inline int in_isr(void)
{
    return __get_IPSR() != 0U;
}

static void copy_name(char *dst, const char *src)
{
    if (src == NULL) {
        src = "";
    }
    strncpy(dst, src, NAME_LEN - 1U);
    dst[NAME_LEN - 1U] = '\0';
}

static ULONG ms_to_ticks(uint32_t ms)
{
    uint64_t t = ((uint64_t)ms * TX_TIMER_TICKS_PER_SECOND + 999U) / 1000U;

    if (t == 0U && ms > 0U) {
        t = 1U;
    }
    if (t > 0xFFFFFFF0UL) {
        t = 0xFFFFFFF0UL;
    }
    return (ULONG)t;
}

/* Wait option for a ThreadX call: forever for UINT32_MAX, none outside a thread (ISR, tx_application_define). */
static ULONG wait_opt(uint32_t timeout_ms)
{
    if (in_isr() || tx_thread_identify() == NULL) {
        return TX_NO_WAIT;
    }
    if (timeout_ms == UINT32_MAX) {
        return TX_WAIT_FOREVER;
    }
    return ms_to_ticks(timeout_ms);
}

/* ------------------------------------------------------------------------------------------------------------- */
/* Failure logging and assert                                                                                    */
/* ------------------------------------------------------------------------------------------------------------- */

volatile struct mmosal_fail_record g_mmosal_fail;

void mmosal_log_failure_info(const struct mmosal_failure_info *info)
{
    char buf[112];
    int n;
    uint32_t p = irq_lock();

    g_mmosal_fail.count++;
    g_mmosal_fail.pc = info->pc;
    g_mmosal_fail.lr = info->lr;
    g_mmosal_fail.fileid = info->fileid;
    g_mmosal_fail.line = info->line;
    for (uint32_t i = 0; i < 4U; i++) {
        g_mmosal_fail.platform_info[i] = info->platform_info[i];
    }
    irq_unlock(p);

    /* No mutex: this can run with interrupts off or inside an ISR. */
    n = snprintf(buf, sizeof(buf), "MMOSAL failure pc 0x%08lx lr 0x%08lx file %lu line %lu\n",
                 (unsigned long)info->pc, (unsigned long)info->lr, (unsigned long)info->fileid,
                 (unsigned long)info->line);
    if (n > 0) {
        mm_log_write((const uint8_t *)buf, (size_t)n);
    }
}

void mmosal_impl_assert(void)
{
    static const char msg[] = "MMOSAL assert: halting\n";

    __disable_irq();
    mm_log_write((const uint8_t *)msg, sizeof(msg) - 1U);
    Error_Handler();     /* does not return: fast-blinks the status LED */
    for (;;) {
    }
}

/* ------------------------------------------------------------------------------------------------------------- */
/* Critical sections                                                                                             */
/* ------------------------------------------------------------------------------------------------------------- */

static volatile uint32_t crit_nest;
static volatile uint32_t crit_saved_primask;

void mmosal_task_enter_critical(void)
{
    uint32_t p = __get_PRIMASK();

    __disable_irq();
    if (crit_nest == 0U) {
        crit_saved_primask = p;
    }
    crit_nest++;
}

void mmosal_task_exit_critical(void)
{
    if (crit_nest == 0U) {
        return;
    }
    if (--crit_nest == 0U && crit_saved_primask == 0U) {
        __enable_irq();
    }
}

void mmosal_disable_interrupts(void)
{
    mmosal_task_enter_critical();
}

void mmosal_enable_interrupts(void)
{
    if (crit_nest == 0U) {
        __enable_irq();
    } else {
        mmosal_task_exit_critical();
    }
}

/* ------------------------------------------------------------------------------------------------------------- */
/* Heap                                                                                                          */
/* ------------------------------------------------------------------------------------------------------------- */

#define HDR_SIZE 8U

static TX_BYTE_POOL heap_pool;
static UCHAR heap_mem[MMOSAL_HEAP_SIZE] __attribute__((aligned(8)));
static volatile int heap_ready;
static volatile uint32_t heap_in_use;
static volatile uint32_t heap_min_free = MMOSAL_HEAP_SIZE;
static volatile uint32_t heap_alloc_count;
static volatile uint32_t heap_fail_count;

static void heap_ensure(void)
{
    if (!heap_ready) {
        uint32_t p = irq_lock();

        if (!heap_ready) {
            if (tx_byte_pool_create(&heap_pool, "mmosal", heap_mem, sizeof(heap_mem)) == TX_SUCCESS) {
                heap_ready = 1;
            }
        }
        irq_unlock(p);
    }
}

void mmosal_heap_get_stats(struct mmosal_heap_stats *s)
{
    uint32_t p = irq_lock();

    s->size = MMOSAL_HEAP_SIZE;
    s->in_use = heap_in_use;
    s->free_now = heap_ready ? (uint32_t)heap_pool.tx_byte_pool_available : MMOSAL_HEAP_SIZE;
    s->min_free = heap_min_free;
    s->alloc_count = heap_alloc_count;
    s->fail_count = heap_fail_count;
    irq_unlock(p);
}

void *mmosal_malloc_(size_t size)
{
    VOID *raw = NULL;
    uintptr_t user;
    uint32_t p;

    heap_ensure();
    if (!heap_ready || in_isr() || size > MMOSAL_HEAP_SIZE) {
        heap_fail_count++;
        return NULL;
    }
    if (size == 0U) {
        size = 1U;
    }
    if (tx_byte_allocate(&heap_pool, &raw, (ULONG)(size + HDR_SIZE + 7U), TX_NO_WAIT) != TX_SUCCESS) {
        heap_fail_count++;
        return NULL;
    }
    user = ((uintptr_t)raw + HDR_SIZE + 7U) & ~(uintptr_t)7U;
    ((uint32_t *)user)[-2] = (uint32_t)size;
    ((uint32_t *)user)[-1] = (uint32_t)(uintptr_t)raw;

    p = irq_lock();
    heap_in_use += (uint32_t)size;
    heap_alloc_count++;
    if ((uint32_t)heap_pool.tx_byte_pool_available < heap_min_free) {
        heap_min_free = (uint32_t)heap_pool.tx_byte_pool_available;
    }
    irq_unlock(p);
    return (void *)user;
}

void mmosal_free(void *ptr)
{
    uintptr_t user = (uintptr_t)ptr;
    uintptr_t raw;
    uint32_t size, p;

    if (ptr == NULL) {
        return;
    }
    if (in_isr()) {
        return;     /* cannot release from an ISR: leak rather than corrupt the pool */
    }
    size = ((uint32_t *)user)[-2];
    raw = ((uint32_t *)user)[-1];
    if (raw >= user || (user - raw) > (HDR_SIZE + 7U)) {
        MMOSAL_ASSERT(0);       /* heap corruption or foreign pointer */
    }
    p = irq_lock();
    heap_in_use -= size;
    irq_unlock(p);
    (void)tx_byte_release((VOID *)raw);
}

void *mmosal_calloc_(size_t nitems, size_t size)
{
    void *ptr;

    if (size != 0U && nitems > MMOSAL_HEAP_SIZE / size) {
        heap_fail_count++;
        return NULL;
    }
    ptr = mmosal_malloc_(nitems * size);
    if (ptr != NULL) {
        memset(ptr, 0, nitems * size);
    }
    return ptr;
}

void *mmosal_realloc_(void *ptr, size_t size)
{
    uint32_t old_size;
    void *n;

    if (ptr == NULL) {
        return mmosal_malloc_(size);
    }
    if (size == 0U) {
        mmosal_free(ptr);
        return NULL;
    }
    old_size = ((uint32_t *)ptr)[-2];
    n = mmosal_malloc_(size);
    if (n == NULL) {
        return NULL;
    }
    memcpy(n, ptr, (old_size < size) ? old_size : size);
    mmosal_free(ptr);
    return n;
}

void *mmosal_malloc_dbg(size_t size, const char *name, unsigned line_number)
{
    (void)name;
    (void)line_number;
    return mmosal_malloc_(size);
}

void *mmosal_calloc_dbg(size_t nitems, size_t size, const char *name, unsigned line_number)
{
    (void)name;
    (void)line_number;
    return mmosal_calloc_(nitems, size);
}

void *mmosal_realloc_dbg(void *ptr, size_t size, const char *name, unsigned line_number)
{
    (void)name;
    (void)line_number;
    return mmosal_realloc_(ptr, size);
}

/* newlib's malloc family, routed to the same pool (as the SDK's mmosal_shim_alloc.c does). */
void *_malloc_r(struct _reent *r, size_t size)
{
    void *ret = mmosal_malloc_(size);

    if (ret == NULL) {
        r->_errno = ENOMEM;
    }
    return ret;
}

void *_calloc_r(struct _reent *r, size_t nitems, size_t size)
{
    void *ret = mmosal_calloc_(nitems, size);

    if (ret == NULL) {
        r->_errno = ENOMEM;
    }
    return ret;
}

void *_realloc_r(struct _reent *r, void *bp, size_t size)
{
    void *ret = mmosal_realloc_(bp, size);

    if (ret == NULL && size != 0U) {
        r->_errno = ENOMEM;
    }
    return ret;
}

void _free_r(struct _reent *r, void *bp)
{
    (void)r;
    mmosal_free(bp);
}

/* ------------------------------------------------------------------------------------------------------------- */
/* Tasks                                                                                                         */
/* ------------------------------------------------------------------------------------------------------------- */

struct mmosal_task {
    TX_THREAD thread;               /* first member: a TX_THREAD created here is also a struct mmosal_task */
    TX_SEMAPHORE notify;
    mmosal_task_fn_t fn;
    void *arg;
    void *stack;
    TX_THREAD *foreign;             /* wrapper for a thread that was not created by mmosal_task_create() */
    struct mmosal_task *next_dead;
    uint32_t died_ms;
    volatile uint8_t finished;
    char name[NAME_LEN];
};

static struct mmosal_task *dead_list;
static struct mmosal_task *foreign_tasks[MAX_FOREIGN_TASKS];

static UINT tx_priority_for(enum mmosal_task_priority pri)
{
    switch (pri) {
    case MMOSAL_TASK_PRI_HIGH:  return 4U;
    case MMOSAL_TASK_PRI_NORM:  return 6U;
    case MMOSAL_TASK_PRI_LOW:   return 8U;
    case MMOSAL_TASK_PRI_MIN:   return 12U;
    case MMOSAL_TASK_PRI_IDLE:  return 15U;
    default:                    return 8U;
    }
}

static void task_entry(ULONG p);

static void reap_dead_tasks(void)
{
    struct mmosal_task *free_list = NULL;
    struct mmosal_task **pp;
    uint32_t now = mmosal_get_time_ms();
    uint32_t lk = irq_lock();

    pp = &dead_list;
    while (*pp != NULL) {
        struct mmosal_task *t = *pp;

        if ((int32_t)(now - t->died_ms) >= (int32_t)DEAD_TASK_GRACE_MS &&
            (t->thread.tx_thread_state == TX_TERMINATED || t->thread.tx_thread_state == TX_COMPLETED)) {
            *pp = t->next_dead;
            t->next_dead = free_list;
            free_list = t;
        } else {
            pp = &t->next_dead;
        }
    }
    irq_unlock(lk);

    while (free_list != NULL) {
        struct mmosal_task *t = free_list;

        free_list = t->next_dead;
        (void)tx_thread_delete(&t->thread);
        (void)tx_semaphore_delete(&t->notify);
        mmosal_free(t->stack);
        mmosal_free(t);
    }
}

struct mmosal_task *mmosal_task_create(mmosal_task_fn_t task_fn, void *argument, enum mmosal_task_priority priority,
                                       unsigned stack_size_u32, const char *name)
{
    struct mmosal_task *t;
    UINT pri = tx_priority_for(priority);
    ULONG stack_bytes = (ULONG)stack_size_u32 * 4UL;

    mmosal_threadx_init();
    reap_dead_tasks();
    if (task_fn == NULL || stack_bytes < 256U) {
        return NULL;
    }
    t = mmosal_calloc_(1, sizeof(*t));
    if (t == NULL) {
        return NULL;
    }
    t->stack = mmosal_malloc_(stack_bytes);
    if (t->stack == NULL) {
        mmosal_free(t);
        return NULL;
    }
    t->fn = task_fn;
    t->arg = argument;
    copy_name(t->name, name);
    if (tx_semaphore_create(&t->notify, t->name, 0) != TX_SUCCESS) {
        mmosal_free(t->stack);
        mmosal_free(t);
        return NULL;
    }
    if (tx_thread_create(&t->thread, t->name, task_entry, (ULONG)(uintptr_t)t, t->stack, stack_bytes, pri, pri,
                         TASK_TIME_SLICE, TX_AUTO_START) != TX_SUCCESS) {
        (void)tx_semaphore_delete(&t->notify);
        mmosal_free(t->stack);
        mmosal_free(t);
        return NULL;
    }
    return t;
}

static void task_entry(ULONG p)
{
    struct mmosal_task *t = (struct mmosal_task *)(uintptr_t)p;

    t->fn(t->arg);
    mmosal_task_delete(NULL);
}

void mmosal_task_delete(struct mmosal_task *task)
{
    TX_THREAD *cur = tx_thread_identify();

    if (task == NULL || (cur != NULL && (TX_THREAD *)task == cur)) {
        /* Self-delete: ThreadX cannot delete the running thread, so terminate it and let a later call reclaim it. */
        if (cur == NULL) {
            return;
        }
        if (cur->tx_thread_entry == task_entry) {
            struct mmosal_task *t = (struct mmosal_task *)cur;
            uint32_t lk = irq_lock();

            t->finished = 1;
            t->died_ms = mmosal_get_time_ms();
            t->next_dead = dead_list;
            dead_list = t;
            irq_unlock(lk);
        }
        (void)tx_thread_terminate(cur);
        for (;;) {
        }
    }
    if (task->foreign != NULL || task->finished) {
        return;
    }
    task->finished = 1;
    (void)tx_thread_terminate(&task->thread);
    (void)tx_thread_delete(&task->thread);
    (void)tx_semaphore_delete(&task->notify);
    mmosal_free(task->stack);
    mmosal_free(task);
}

void mmosal_task_join(struct mmosal_task *task)
{
    if (task == NULL || task->foreign != NULL) {
        return;
    }
    /* Dead tasks are only freed DEAD_TASK_GRACE_MS after they finish, so polling the flag is safe. */
    while (!task->finished ||
           (task->thread.tx_thread_state != TX_TERMINATED && task->thread.tx_thread_state != TX_COMPLETED)) {
        mmosal_task_sleep(1);
    }
}

struct mmosal_task *mmosal_task_get_active(void)
{
    TX_THREAD *cur = tx_thread_identify();
    struct mmosal_task *w;
    uint32_t lk;

    if (cur == NULL) {
        return NULL;
    }
    if (cur->tx_thread_entry == task_entry) {
        return (struct mmosal_task *)cur;
    }
    for (uint32_t i = 0; i < MAX_FOREIGN_TASKS; i++) {
        if (foreign_tasks[i] != NULL && foreign_tasks[i]->foreign == cur) {
            return foreign_tasks[i];
        }
    }
    w = mmosal_calloc_(1, sizeof(*w));
    if (w == NULL) {
        return NULL;
    }
    w->foreign = cur;
    if (tx_semaphore_create(&w->notify, "fnotify", 0) != TX_SUCCESS) {
        mmosal_free(w);
        return NULL;
    }
    lk = irq_lock();
    for (uint32_t i = 0; i < MAX_FOREIGN_TASKS; i++) {
        if (foreign_tasks[i] == NULL) {
            foreign_tasks[i] = w;
            irq_unlock(lk);
            return w;
        }
    }
    irq_unlock(lk);
    (void)tx_semaphore_delete(&w->notify);
    mmosal_free(w);
    return NULL;
}

void mmosal_task_yield(void)
{
    tx_thread_relinquish();
}

void mmosal_task_sleep(uint32_t duration_ms)
{
    if (duration_ms == 0U) {
        tx_thread_relinquish();
        return;
    }
    (void)tx_thread_sleep(ms_to_ticks(duration_ms));
}

const char *mmosal_task_name(void)
{
    TX_THREAD *cur = tx_thread_identify();

    if (cur == NULL) {
        return in_isr() ? "isr" : "init";
    }
    return (cur->tx_thread_name != NULL) ? cur->tx_thread_name : "??";
}

bool mmosal_task_wait_for_notification(uint32_t timeout_ms)
{
    struct mmosal_task *t = mmosal_task_get_active();

    if (t == NULL) {
        return false;
    }
    return tx_semaphore_get(&t->notify, wait_opt(timeout_ms)) == TX_SUCCESS;
}

void mmosal_task_notify(struct mmosal_task *task)
{
    if (task != NULL) {
        (void)tx_semaphore_ceiling_put(&task->notify, 1);
    }
}

void mmosal_task_notify_from_isr(struct mmosal_task *task)
{
    mmosal_task_notify(task);
}

/* ------------------------------------------------------------------------------------------------------------- */
/* Mutex                                                                                                         */
/* ------------------------------------------------------------------------------------------------------------- */

struct mmosal_mutex {
    TX_MUTEX m;
    char name[NAME_LEN];
};

struct mmosal_mutex *mmosal_mutex_create(const char *name)
{
    struct mmosal_mutex *mx = mmosal_calloc_(1, sizeof(*mx));

    if (mx == NULL) {
        return NULL;
    }
    copy_name(mx->name, name);
    if (tx_mutex_create(&mx->m, mx->name, TX_INHERIT) != TX_SUCCESS) {
        mmosal_free(mx);
        return NULL;
    }
    return mx;
}

void mmosal_mutex_delete(struct mmosal_mutex *mutex)
{
    if (mutex != NULL) {
        (void)tx_mutex_delete(&mutex->m);
        mmosal_free(mutex);
    }
}

bool mmosal_mutex_get(struct mmosal_mutex *mutex, uint32_t timeout_ms)
{
    if (mutex == NULL || in_isr()) {
        return false;
    }
    return tx_mutex_get(&mutex->m, wait_opt(timeout_ms)) == TX_SUCCESS;
}

bool mmosal_mutex_release(struct mmosal_mutex *mutex)
{
    if (mutex == NULL || in_isr()) {
        return false;
    }
    return tx_mutex_put(&mutex->m) == TX_SUCCESS;     /* TX_NOT_OWNED if the caller does not hold it */
}

bool mmosal_mutex_is_held_by_active_task(struct mmosal_mutex *mutex)
{
    TX_THREAD *cur = tx_thread_identify();

    return mutex != NULL && cur != NULL && mutex->m.tx_mutex_ownership_count != 0U &&
           mutex->m.tx_mutex_owner == cur;
}

/* ------------------------------------------------------------------------------------------------------------- */
/* Semaphores (counting and binary)                                                                              */
/* ------------------------------------------------------------------------------------------------------------- */

struct mmosal_sem {
    TX_SEMAPHORE s;
    ULONG max;
    char name[NAME_LEN];
};

static struct mmosal_sem *sem_create(unsigned max_count, unsigned initial_count, const char *name)
{
    struct mmosal_sem *s = mmosal_calloc_(1, sizeof(*s));

    if (s == NULL) {
        return NULL;
    }
    if (initial_count > max_count) {
        initial_count = max_count;
    }
    s->max = max_count;
    copy_name(s->name, name);
    if (tx_semaphore_create(&s->s, s->name, initial_count) != TX_SUCCESS) {
        mmosal_free(s);
        return NULL;
    }
    return s;
}

static bool sem_give(struct mmosal_sem *s)
{
    return s != NULL && tx_semaphore_ceiling_put(&s->s, s->max) == TX_SUCCESS;
}

struct mmosal_sem *mmosal_sem_create(unsigned max_count, unsigned initial_count, const char *name)
{
    return sem_create(max_count, initial_count, name);
}

void mmosal_sem_delete(struct mmosal_sem *sem)
{
    if (sem != NULL) {
        (void)tx_semaphore_delete(&sem->s);
        mmosal_free(sem);
    }
}

bool mmosal_sem_give(struct mmosal_sem *sem)
{
    return sem_give(sem);
}

bool mmosal_sem_give_from_isr(struct mmosal_sem *sem)
{
    return sem_give(sem);
}

bool mmosal_sem_wait(struct mmosal_sem *sem, uint32_t timeout_ms)
{
    return sem != NULL && tx_semaphore_get(&sem->s, wait_opt(timeout_ms)) == TX_SUCCESS;
}

uint32_t mmosal_sem_get_count(struct mmosal_sem *sem)
{
    return (sem != NULL) ? (uint32_t)sem->s.tx_semaphore_count : 0U;
}

/* Binary semaphores are counting semaphores with a ceiling of 1; struct mmosal_semb is the same object. */
struct mmosal_semb *mmosal_semb_create(const char *name)
{
    return (struct mmosal_semb *)sem_create(1, 0, name);
}

void mmosal_semb_delete(struct mmosal_semb *semb)
{
    mmosal_sem_delete((struct mmosal_sem *)semb);
}

bool mmosal_semb_give(struct mmosal_semb *semb)
{
    return sem_give((struct mmosal_sem *)semb);
}

bool mmosal_semb_give_from_isr(struct mmosal_semb *semb)
{
    return sem_give((struct mmosal_sem *)semb);
}

bool mmosal_semb_wait(struct mmosal_semb *semb, uint32_t timeout_ms)
{
    return mmosal_sem_wait((struct mmosal_sem *)semb, timeout_ms);
}

/* ------------------------------------------------------------------------------------------------------------- */
/* Queue                                                                                                         */
/* ------------------------------------------------------------------------------------------------------------- */

struct mmosal_queue {
    TX_SEMAPHORE items;         /* counts queued items */
    TX_SEMAPHORE slots;         /* counts free slots */
    uint32_t head;
    uint32_t tail;
    size_t num_items;
    size_t item_size;
    uint8_t *buf;
    char name[NAME_LEN];
};

struct mmosal_queue *mmosal_queue_create(size_t num_items, size_t item_size, const char *name)
{
    struct mmosal_queue *q;
    size_t hdr = (sizeof(*q) + 7U) & ~(size_t)7U;

    if (num_items == 0U || item_size == 0U || num_items > MMOSAL_HEAP_SIZE / item_size) {
        return NULL;
    }
    q = mmosal_calloc_(1, hdr + num_items * item_size);
    if (q == NULL) {
        return NULL;
    }
    q->buf = (uint8_t *)q + hdr;
    q->num_items = num_items;
    q->item_size = item_size;
    copy_name(q->name, name);
    if (tx_semaphore_create(&q->items, q->name, 0) != TX_SUCCESS) {
        mmosal_free(q);
        return NULL;
    }
    if (tx_semaphore_create(&q->slots, q->name, (ULONG)num_items) != TX_SUCCESS) {
        (void)tx_semaphore_delete(&q->items);
        mmosal_free(q);
        return NULL;
    }
    return q;
}

void mmosal_queue_delete(struct mmosal_queue *queue)
{
    if (queue != NULL) {
        (void)tx_semaphore_delete(&queue->items);
        (void)tx_semaphore_delete(&queue->slots);
        mmosal_free(queue);
    }
}

static bool queue_pop(struct mmosal_queue *q, void *item, ULONG wait)
{
    uint32_t lk;

    if (q == NULL || tx_semaphore_get(&q->items, wait) != TX_SUCCESS) {
        return false;
    }
    lk = irq_lock();
    memcpy(item, q->buf + (size_t)q->head * q->item_size, q->item_size);
    q->head = (q->head + 1U) % (uint32_t)q->num_items;
    irq_unlock(lk);
    (void)tx_semaphore_put(&q->slots);
    return true;
}

static bool queue_push(struct mmosal_queue *q, const void *item, ULONG wait)
{
    uint32_t lk;

    if (q == NULL || tx_semaphore_get(&q->slots, wait) != TX_SUCCESS) {
        return false;
    }
    lk = irq_lock();
    memcpy(q->buf + (size_t)q->tail * q->item_size, item, q->item_size);
    q->tail = (q->tail + 1U) % (uint32_t)q->num_items;
    irq_unlock(lk);
    (void)tx_semaphore_put(&q->items);
    return true;
}

bool mmosal_queue_pop(struct mmosal_queue *queue, void *item, uint32_t timeout_ms)
{
    return queue_pop(queue, item, wait_opt(timeout_ms));
}

bool mmosal_queue_push(struct mmosal_queue *queue, const void *item, uint32_t timeout_ms)
{
    return queue_push(queue, item, wait_opt(timeout_ms));
}

bool mmosal_queue_pop_from_isr(struct mmosal_queue *queue, void *item)
{
    return queue_pop(queue, item, TX_NO_WAIT);
}

bool mmosal_queue_push_from_isr(struct mmosal_queue *queue, const void *item)
{
    return queue_push(queue, item, TX_NO_WAIT);
}

/* ------------------------------------------------------------------------------------------------------------- */
/* Time                                                                                                          */
/* ------------------------------------------------------------------------------------------------------------- */

uint32_t mmosal_get_time_ms(void)
{
    return (uint32_t)(((uint64_t)tx_time_get() * 1000U) / TX_TIMER_TICKS_PER_SECOND);
}

uint32_t mmosal_get_time_ticks(void)
{
    return (uint32_t)tx_time_get();
}

uint32_t mmosal_ticks_per_second(void)
{
    return TX_TIMER_TICKS_PER_SECOND;
}

/* ------------------------------------------------------------------------------------------------------------- */
/* Timers                                                                                                        */
/* ------------------------------------------------------------------------------------------------------------- */

struct mmosal_timer {
    TX_TIMER t;
    timer_callback_t cb;
    void *arg;
    uint32_t period_ms;
    uint8_t auto_reload;
    volatile uint8_t queued;
    volatile uint8_t delete_pending;
    struct mmosal_timer *next;
    char name[NAME_LEN];
};

static TX_THREAD tmr_thread;
static ULONG tmr_stack[TMR_STACK_BYTES / sizeof(ULONG)];
static TX_SEMAPHORE tmr_sem;
static struct mmosal_timer *tmr_head;
static struct mmosal_timer *tmr_tail;
static struct mmosal_timer *tmr_running;
static volatile int tmr_ready;

/* Runs in the SysTick ISR (TX_TIMER_PROCESS_IN_ISR): only queue the timer and wake the service thread. */
static void tmr_expired(ULONG id)
{
    struct mmosal_timer *t = (struct mmosal_timer *)(uintptr_t)id;
    uint32_t lk = irq_lock();

    if (!t->queued) {
        t->queued = 1;
        t->next = NULL;
        if (tmr_tail != NULL) {
            tmr_tail->next = t;
        } else {
            tmr_head = t;
        }
        tmr_tail = t;
    }
    irq_unlock(lk);
    (void)tx_semaphore_ceiling_put(&tmr_sem, 1);
}

/* Remove t from the pending list (interrupts must be off). */
static void tmr_unqueue(struct mmosal_timer *t)
{
    struct mmosal_timer *prev = NULL;
    struct mmosal_timer *cur = tmr_head;

    if (!t->queued) {
        return;
    }
    while (cur != NULL && cur != t) {
        prev = cur;
        cur = cur->next;
    }
    if (cur == NULL) {
        t->queued = 0;
        return;
    }
    if (prev != NULL) {
        prev->next = t->next;
    } else {
        tmr_head = t->next;
    }
    if (tmr_tail == t) {
        tmr_tail = prev;
    }
    t->next = NULL;
    t->queued = 0;
}

static void tmr_destroy(struct mmosal_timer *t)
{
    (void)tx_timer_delete(&t->t);
    mmosal_free(t);
}

static void tmr_service_entry(ULONG unused)
{
    (void)unused;
    for (;;) {
        (void)tx_semaphore_get(&tmr_sem, ms_to_ticks(TMR_IDLE_WAKE_MS));
        for (;;) {
            struct mmosal_timer *t;
            uint32_t lk = irq_lock();

            t = tmr_head;
            if (t == NULL) {
                irq_unlock(lk);
                break;
            }
            tmr_head = t->next;
            if (tmr_head == NULL) {
                tmr_tail = NULL;
            }
            t->next = NULL;
            t->queued = 0;
            tmr_running = t;
            irq_unlock(lk);

            if (!t->delete_pending) {
                t->cb(t);
            }

            lk = irq_lock();
            tmr_running = NULL;
            irq_unlock(lk);
            if (t->delete_pending) {
                tmr_destroy(t);
            }
        }
        reap_dead_tasks();
    }
}

void mmosal_threadx_init(void)
{
    static volatile int started;
    uint32_t lk;

    if (started) {
        return;
    }
    lk = irq_lock();
    if (started) {
        irq_unlock(lk);
        return;
    }
    started = 1;
    irq_unlock(lk);

    heap_ensure();
    mm_logging_init();
    if (tx_semaphore_create(&tmr_sem, "mmtmr", 0) != TX_SUCCESS ||
        tx_thread_create(&tmr_thread, "mmosal_tmr", tmr_service_entry, 0, tmr_stack, sizeof(tmr_stack),
                         MMOSAL_TX_PRI_TIMER_SERVICE, MMOSAL_TX_PRI_TIMER_SERVICE, TX_NO_TIME_SLICE,
                         TX_AUTO_START) != TX_SUCCESS) {
        Error_Handler();
    }
    tmr_ready = 1;
}

struct mmosal_timer *mmosal_timer_create(const char *name, uint32_t timer_period_ms, bool auto_reload, void *arg,
                                         timer_callback_t callback)
{
    struct mmosal_timer *t;
    ULONG ticks = ms_to_ticks(timer_period_ms);

    mmosal_threadx_init();
    if (callback == NULL || !tmr_ready) {
        return NULL;
    }
    if (ticks == 0U) {
        ticks = 1U;
    }
    t = mmosal_calloc_(1, sizeof(*t));
    if (t == NULL) {
        return NULL;
    }
    t->cb = callback;
    t->arg = arg;
    t->period_ms = timer_period_ms;
    t->auto_reload = auto_reload ? 1U : 0U;
    copy_name(t->name, name);
    if (tx_timer_create(&t->t, t->name, tmr_expired, (ULONG)(uintptr_t)t, ticks, auto_reload ? ticks : 0U,
                        TX_NO_ACTIVATE) != TX_SUCCESS) {
        mmosal_free(t);
        return NULL;
    }
    return t;
}

void mmosal_timer_delete(struct mmosal_timer *timer)
{
    uint32_t lk;
    int running;

    if (timer == NULL) {
        return;
    }
    (void)tx_timer_deactivate(&timer->t);
    lk = irq_lock();
    tmr_unqueue(timer);
    running = (tmr_running == timer);
    if (running) {
        timer->delete_pending = 1;      /* the service thread frees it once the callback returns */
    }
    irq_unlock(lk);
    if (!running) {
        tmr_destroy(timer);
    }
}

bool mmosal_timer_start(struct mmosal_timer *timer)
{
    ULONG ticks;

    if (timer == NULL) {
        return false;
    }
    ticks = ms_to_ticks(timer->period_ms);
    if (ticks == 0U) {
        ticks = 1U;
    }
    /* FreeRTOS semantics: starting an active timer restarts its period. */
    (void)tx_timer_deactivate(&timer->t);
    if (tx_timer_change(&timer->t, ticks, timer->auto_reload ? ticks : 0U) != TX_SUCCESS) {
        return false;
    }
    return tx_timer_activate(&timer->t) == TX_SUCCESS;
}

bool mmosal_timer_stop(struct mmosal_timer *timer)
{
    uint32_t lk;

    if (timer == NULL) {
        return false;
    }
    (void)tx_timer_deactivate(&timer->t);
    lk = irq_lock();
    tmr_unqueue(timer);
    irq_unlock(lk);
    return true;
}

bool mmosal_timer_change_period(struct mmosal_timer *timer, uint32_t new_period)
{
    if (timer == NULL) {
        return false;
    }
    timer->period_ms = new_period;
    return mmosal_timer_start(timer);       /* like xTimerChangePeriod, this also starts a dormant timer */
}

void *mmosal_timer_get_arg(struct mmosal_timer *timer)
{
    return (timer != NULL) ? timer->arg : NULL;
}

bool mmosal_is_timer_active(struct mmosal_timer *timer)
{
    UINT active = TX_FALSE;

    if (timer == NULL) {
        return false;
    }
    (void)tx_timer_info_get(&timer->t, NULL, &active, NULL, NULL, NULL);
    return active == TX_TRUE;
}

/* ------------------------------------------------------------------------------------------------------------- */
/* Main                                                                                                          */
/* ------------------------------------------------------------------------------------------------------------- */

#define INIT_STACK_U32 1024U

static void init_task_main(void *arg)
{
    ((mmosal_app_init_cb_t)(uintptr_t)arg)();
}

/*
 * The ThreadX kernel is started by main(); here the optional init callback just runs in its own task, which is
 * deleted when the callback returns. Returns 0 instead of never returning.
 */
int mmosal_main(mmosal_app_init_cb_t app_init_cb)
{
    mmosal_threadx_init();
    if (app_init_cb != NULL &&
        mmosal_task_create(init_task_main, (void *)(uintptr_t)app_init_cb, MMOSAL_TASK_PRI_LOW, INIT_STACK_U32,
                           "init") == NULL) {
        return -1;
    }
    return 0;
}
