/*
 * Crash handling for the app harness. A fault (or a ThreadX stack overflow) writes what it knows into a .noinit
 * struct, which survives the reset, and resets the chip. At the next boot the struct (plus the IWDG reset flag) tells
 * whether the last run crashed. After NODE_CRASH_SAFE crashes in a row the app is not started any more ("safe mode"):
 * the base firmware (CAN, firmware update) keeps working, so the node can still be reflashed over CAN.
 */
#include <string.h>
#include "node_board.h"
#include "node_api.h"
#include "main.h"
#include "tx_api.h"

#define CRASH_MAGIC         0x43525348U
#define CRASH_PENDING       0x50454E44U
#define CRASH_SAFE          3U              /* crashes in a row that switch the app off */
#define CRASH_LONG_RUN_MS   30000U          /* a run this long was not a crash loop: start counting again */
#define RAM_BASE            0x20000000U
#define RAM_END             0x20008000U     /* 32 KB */
#define FLASH_BASE_ADDR     0x08000000U
#define FLASH_END_ADDR      0x08010000U     /* the image fits in the first 64 KB bank */

/* kinds: 2..6 come from the handlers (node_board.h), index into kind_name[] */
#define K_NONE              0U
#define K_WATCHDOG          1U
#define K_HARD              NODE_FAULT_HARD
#define K_STACK             7U
#define CFSR_STKOF          (1UL << 20)     /* UsageFault: stack limit (PSPLIM / MSPLIM) exceeded */

static const char *const kind_name[] = {
    "none", "watchdog", "HardFault", "MemManage", "BusFault", "UsageFault", "NMI", "stack overflow"
};

/* Lives in .noinit (linker script): not zeroed by the startup code. */
static struct {
    uint32_t magic;
    uint32_t pending;           /* CRASH_PENDING while the crash has not been looked at */
    uint32_t kind;
    uint32_t pc;
    uint32_t lr;
    uint32_t cfsr;
    char     thread[12];
    uint32_t count;             /* crashes in a row */
    uint32_t uptime_ms;         /* ms the run had lasted at the last led poll or at the crash */
} crash __attribute__((section(".noinit")));

/* A copy of the last crash for the log, taken at boot. */
static struct {
    uint32_t kind, pc, lr, cfsr;
    char     thread[12];
} last;

/* The app thread and the app's tasks have the app's stack rules; the base threads are ours. */
static bool is_app_thread(const char *name)
{
    static const char *const base[] = { "led", "can", "ota", "wdg" };

    for (uint32_t i = 0; i < sizeof(base) / sizeof(base[0]); i++) {
        if (strcmp(name, base[i]) == 0) {
            return false;
        }
    }
    return true;
}

static bool safe_mode;
static uint32_t safe_count;

static bool in_ram(const void *p)
{
    return (uintptr_t)p >= RAM_BASE && (uintptr_t)p < RAM_END;
}

static bool in_flash_or_ram(const void *p)
{
    return in_ram(p) || ((uintptr_t)p >= FLASH_BASE_ADDR && (uintptr_t)p < FLASH_END_ADDR);
}

/* Copy a thread name, trusting nothing (we may be here because memory is corrupt). */
static void copy_name(char out[12], const TX_THREAD *t)
{
    const char *n = in_ram(t) ? t->tx_thread_name : NULL;
    uint32_t i = 0;

    if (n != NULL && in_flash_or_ram(n)) {
        for (; i < 11U && n[i] >= 0x20 && n[i] < 0x7F; i++) {
            out[i] = n[i];
        }
    }
    out[i] = '\0';
}

static void record_and_reset(uint32_t kind, uint32_t pc, uint32_t lr, uint32_t cfsr, const char *name_src,
                             const TX_THREAD *thread)
{
    uint32_t i = 0;

    if (crash.magic != CRASH_MAGIC) {       /* crashed before node_fault_boot() ran */
        crash.magic = CRASH_MAGIC;
        crash.count = 0;
    }
    crash.kind = kind;
    crash.pc = pc;
    crash.lr = lr;
    crash.cfsr = cfsr;
    if (name_src != NULL) {
        for (; i < 11U && name_src[i] != '\0'; i++) {
            crash.thread[i] = name_src[i];
        }
        crash.thread[i] = '\0';
    } else {
        copy_name(crash.thread, thread);
    }
    crash.uptime_ms = HAL_GetTick();
    __DMB();
    crash.pending = CRASH_PENDING;

    /* With a debugger attached stay here (as the old handlers did) so it can look at the state. */
    if ((DCB->DHCSR & DCB_DHCSR_C_DEBUGEN_Msk) != 0U) {
        for (;;) {
        }
    }
    __DSB();
    NVIC_SystemReset();
}

/* Common part of the fault handlers: sp is the stack the fault frame was pushed on. */
void node_fault_main(uint32_t kind, const uint32_t *sp, uint32_t exc_return) __attribute__((used, noreturn));
void node_fault_main(uint32_t kind, const uint32_t *sp, uint32_t exc_return)
{
    uint32_t pc = 0, lr = 0;

    /* The M33 port sets PSPLIM: a thread stack overflow is a UsageFault with STKOF, usually before ThreadX's own
     * check. The stacked frame is not valid then (the push was refused), so no pc. */
    if ((SCB->CFSR & CFSR_STKOF) != 0U && (exc_return & 8U) != 0U) {
        record_and_reset(K_STACK, 0, 0, SCB->CFSR, NULL, tx_thread_identify());
    }
    /* Only read the frame if it lies inside RAM: after a stack overflow SP can point anywhere. */
    if (((uintptr_t)sp & 3U) == 0U && (uintptr_t)sp >= RAM_BASE && (uintptr_t)sp + 32U <= RAM_END) {
        lr = sp[5];
        pc = sp[6];
    }
    /* EXC_RETURN bit 3 = 0: the fault came from an interrupt handler, the current thread is not to blame. */
    record_and_reset(kind, pc, lr, SCB->CFSR, ((exc_return & 8U) == 0U) ? "irq" : NULL,
                     ((exc_return & 8U) == 0U) ? NULL : tx_thread_identify());
    for (;;) {
    }
}

/* Entry for all fault handlers: r0 = kind (set by the handler), r1 = the stack in use (MSP or PSP). */
__attribute__((naked, used)) void node_fault_entry(void)
{
    __asm volatile(
        "tst lr, #4\n"
        "ite eq\n"
        "mrseq r1, msp\n"
        "mrsne r1, psp\n"
        "mov r2, lr\n"
        "b node_fault_main\n");
}

static void stack_error(TX_THREAD *thread)
{
    record_and_reset(K_STACK, 0, 0, 0, NULL, thread);
}

void node_fault_register(void)
{
    (void)tx_thread_stack_error_notify(stack_error);
}

void node_fault_boot(void)
{
    uint32_t rsr = RCC->RSR;
    uint32_t prev_up;
    bool crashed;

    /* After a power-up the RAM is garbage; so is a struct from another firmware version. */
    if (crash.magic != CRASH_MAGIC || (rsr & RCC_RSR_BORRSTF) != 0U) {
        crash.magic = CRASH_MAGIC;
        crash.pending = 0;
        crash.count = 0;
        crash.uptime_ms = 0;
    }
    crashed = (crash.pending == CRASH_PENDING) || (rsr & RCC_RSR_IWDGRSTF) != 0U;
    if ((rsr & RCC_RSR_BORRSTF) != 0U) {
        crashed = false;
    }
    SET_BIT(RCC->RSR, RCC_RSR_RMVF);        /* nothing else reads the reset flags */

    prev_up = crash.uptime_ms;
    crash.uptime_ms = 0;
    last.kind = K_NONE;
    if (crashed) {
        if (crash.pending == CRASH_PENDING) {
            last.kind = (crash.kind >= K_HARD && crash.kind <= K_STACK) ? crash.kind : K_HARD;
            last.pc = crash.pc;
            last.lr = crash.lr;
            last.cfsr = crash.cfsr;
            for (uint32_t i = 0; i < sizeof(last.thread); i++) {
                last.thread[i] = crash.thread[i];
            }
            last.thread[sizeof(last.thread) - 1U] = '\0';
        } else {
            last.kind = K_WATCHDOG;
        }
        crash.count = (prev_up > CRASH_LONG_RUN_MS) ? 1U : crash.count + 1U;
    } else {
        crash.count = 0;
    }
    crash.pending = 0;
    safe_count = crash.count;
    safe_mode = crash.count >= CRASH_SAFE;
}

void node_fault_tick(void)
{
    crash.uptime_ms = HAL_GetTick();
}

bool node_fault_safe_mode(void)
{
    return safe_mode;
}

void node_fault_log_last(void)
{
    if (last.kind == K_WATCHDOG) {
        node_log("last reset: watchdog");
    } else if (last.kind == K_STACK) {
        node_log("last reset: %s in thread \"%s\"%s", kind_name[last.kind], last.thread,
                 is_app_thread(last.thread) ? ": make big local arrays static" : "");
    } else if (last.kind != K_NONE) {
        node_log("last reset: %s in thread \"%s\" pc=0x%08x lr=0x%08x cfsr=0x%08x", kind_name[last.kind],
                 last.thread, (unsigned)last.pc, (unsigned)last.lr, (unsigned)last.cfsr);
    }
    if (safe_mode) {
        node_log("SAFE MODE: the app crashed %u times in a row and is switched off. Fix it and flash again, "
                 "or press reset to retry.", (unsigned)safe_count);
    }
}
