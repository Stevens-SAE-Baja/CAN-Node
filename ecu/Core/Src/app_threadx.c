/*
 * ThreadX application: one thread blinks the status LED at 1 Hz
 * (500 ms on, 500 ms off); eth_if_create() adds the Ethernet thread and
 * radio_create() the radio (SDIO) probe thread,
 * sd_test_create() the SD card (FileX) directory listing test.
 */
#include "main.h"
#include "eth_if.h"
#include "radio.h"
#include "sd_test.h"
#include "tx_api.h"

#define LED_THREAD_STACK_SIZE   1024U
#define LED_THREAD_PRIORITY     10U
#define LED_HALF_PERIOD_MS      500U

#define MS_TO_TICKS(ms)  ((ULONG)(((ms) * TX_TIMER_TICKS_PER_SECOND) / 1000UL))

volatile int g_tx_kernel_running;

static TX_THREAD led_thread;
static ULONG led_thread_stack[LED_THREAD_STACK_SIZE / sizeof(ULONG)];

static void led_thread_entry(ULONG arg)
{
    (void)arg;
    for (;;) {
        HAL_GPIO_TogglePin(LED_STATUS_PORT, LED_STATUS_PIN);
        tx_thread_sleep(MS_TO_TICKS(LED_HALF_PERIOD_MS));
    }
}

void tx_application_define(void *first_unused_memory)
{
    (void)first_unused_memory;

    if (tx_thread_create(&led_thread, "led", led_thread_entry, 0,
                         led_thread_stack, sizeof(led_thread_stack),
                         LED_THREAD_PRIORITY, LED_THREAD_PRIORITY,
                         TX_NO_TIME_SLICE, TX_AUTO_START) != TX_SUCCESS) {
        Error_Handler();
    }

    eth_if_create();
    radio_create();
    sd_test_create();

    /* ThreadX timer structures are initialised now; let SysTick drive them. */
    g_tx_kernel_running = 1;
}
