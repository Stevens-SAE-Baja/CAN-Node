/*
 * ThreadX low-level init for the STM32H563 (Cortex-M33, GNU).
 * Adapted from threadx/ports/cortex_m33/gnu/src/tx_initialize_low_level.S.
 *
 * Differences from the generic port file:
 *  - SysTick is NOT programmed here. HAL_Init()/HAL_RCC_ClockConfig() already run it at
 *    1 kHz from the real SystemCoreClock, and SysTick_Handler (stm32h5xx_it.c) forwards
 *    to _tx_timer_interrupt(). TX_TIMER_TICKS_PER_SECOND must stay 1000.
 *  - Vector table is g_pfnVectors (CMSIS startup); first free RAM is _end (linker script).
 *  - Fault, SysTick and NMI handlers live in C.
 */
#ifdef TX_INCLUDE_USER_DEFINE_FILE
#include "tx_user.h"
#endif

    .syntax unified
    .thumb

    .section .text
    .balign 4
    .global  _tx_initialize_low_level
    .thumb_func
    .type _tx_initialize_low_level, function
_tx_initialize_low_level:
    CPSID   i                                   // Interrupts stay off until the scheduler starts

    LDR     r0, =_tx_initialize_unused_memory   // First unused RAM, passed to tx_application_define()
    LDR     r1, =_end
    ADD     r1, r1, #4
    STR     r1, [r0]

    MOV     r0, #0xE000E000                     // SCS base
    LDR     r1, =g_pfnVectors
    STR     r1, [r0, #0xD08]                    // VTOR

    LDR     r0, =0xE0001000                     // DWT_CTRL: enable cycle counter
    LDR     r1, [r0]
    ORR     r1, r1, #1
    STR     r1, [r0]

    LDR     r0, =_tx_thread_system_stack_ptr    // System stack = reset MSP
    LDR     r1, =g_pfnVectors
    LDR     r1, [r1]
    STR     r1, [r0]

    MOV     r0, #0xE000E000
    LDR     r1, =0x00000000                     // SHPR1: MemManage, BusFault, UsageFault = 0
    STR     r1, [r0, #0xD18]
    LDR     r1, =0xFF000000                     // SHPR2: SVCall lowest
    STR     r1, [r0, #0xD1C]
    LDR     r1, =0x40FF0000                     // SHPR3: SysTick 0x40 (prio 4), PendSV lowest
    STR     r1, [r0, #0xD20]

    BX      lr
    .size _tx_initialize_low_level, . - _tx_initialize_low_level

    .end
