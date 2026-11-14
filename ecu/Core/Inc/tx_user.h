/*
 * ThreadX user configuration for the Electronic Control Unit.
 * Included by ThreadX because TX_INCLUDE_USER_DEFINE_FILE is defined in CMakeLists.txt.
 */
#ifndef TX_USER_H
#define TX_USER_H

/* 1 kHz tick: SysTick drives both HAL_IncTick() and _tx_timer_interrupt(). */
#define TX_TIMER_TICKS_PER_SECOND       1000UL

/* Run timers from the SysTick ISR instead of a separate timer thread (saves RAM). */
#define TX_TIMER_PROCESS_IN_ISR

/* Fill stacks with a pattern and check it on context switch (debug aid). */
#define TX_ENABLE_STACK_CHECKING

#endif /* TX_USER_H */
