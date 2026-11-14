/*
 * Cortex-M33 exception handlers.
 * ThreadX supplies PendSV_Handler and SVC_Handler (tx_thread_schedule.S); do not define them here.
 */
#include "main.h"
#include "eth_if.h"

extern void _tx_timer_interrupt(void);

void NMI_Handler(void)
{
    for (;;) {
    }
}

void HardFault_Handler(void)
{
    for (;;) {
    }
}

void MemManage_Handler(void)
{
    for (;;) {
    }
}

void BusFault_Handler(void)
{
    for (;;) {
    }
}

void UsageFault_Handler(void)
{
    for (;;) {
    }
}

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

void ETH_IRQHandler(void)
{
    HAL_ETH_IRQHandler(&heth);
}
