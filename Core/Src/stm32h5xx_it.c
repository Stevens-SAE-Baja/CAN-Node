/*
 * Cortex-M33 exception handlers.
 * ThreadX supplies PendSV_Handler and SVC_Handler (tx_thread_schedule.S); do not define them here.
 */
#include "main.h"
#include "node_board.h"

extern void _tx_timer_interrupt(void);

/* Fault handlers: record the fault and reset (harness/Src/node_fault.c); stay in a loop if a debugger is attached. */
extern void node_fault_entry(void);
#define STR_(x) #x
#define STR(x) STR_(x)
#define FAULT_HANDLER(name, kind) \
    __attribute__((naked)) void name(void) { __asm volatile("movs r0, #" STR(kind) "\n b node_fault_entry\n"); }

FAULT_HANDLER(NMI_Handler, NODE_FAULT_NMI)

FAULT_HANDLER(HardFault_Handler, NODE_FAULT_HARD)

FAULT_HANDLER(MemManage_Handler, NODE_FAULT_MEM)

FAULT_HANDLER(BusFault_Handler, NODE_FAULT_BUS)

FAULT_HANDLER(UsageFault_Handler, NODE_FAULT_USAGE)

void DebugMon_Handler(void)
{
}

/*
 * One 1 kHz SysTick serves both the HAL tick (HAL_Delay and HAL timeouts work
 * before and after the kernel starts) and the ThreadX tick (only once
 * tx_application_define() has run, because the timer list is not set up before).
 */
void SysTick_Handler(void)
{
    HAL_IncTick();
    if (g_tx_kernel_running) {
        _tx_timer_interrupt();
    }
}
