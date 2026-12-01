/*
 * ThreadX application (shared ECU platform): the status LED thread, then the Ethernet, HaLow Wi-Fi (morselib) and
 * bridge threads, then the application's threads (ecu_app_create, ecu_app.h). The LED shows the radio link state:
 *   linked (STA connected / AP has an authorized station): mostly on (900 ms on, 100 ms off)
 *   not linked: 1 Hz, 50 %
 *   boot failure or morselib fatal error: 5 Hz
 */
#include "main.h"
#include "bridge.h"
#include "ecu_app.h"
#include "eth_if.h"
#include "ota.h"
#include "tx_api.h"
#include "wifi.h"

#define LED_THREAD_STACK_SIZE   1024U
#define LED_THREAD_PRIORITY     10U

#define MS_TO_TICKS(ms)  ((ULONG)(((ms) * TX_TIMER_TICKS_PER_SECOND) / 1000UL))

volatile int g_tx_kernel_running;

static TX_THREAD led_thread;
static ULONG led_thread_stack[LED_THREAD_STACK_SIZE / sizeof(ULONG)];

static void led_thread_entry(ULONG arg)
{
    (void)arg;
    for (;;) {
        uint32_t on_ms, off_ms;

        switch (wifi_led_state()) {
        case WIFI_LED_LINKED:
            on_ms = 900U;
            off_ms = 100U;
            break;
        case WIFI_LED_FATAL:
            on_ms = 100U;
            off_ms = 100U;
            break;
        default:
            on_ms = 500U;
            off_ms = 500U;
            break;
        }
        ota_watchdog_service();     /* IWDG refresh: proves the scheduler runs (and the TRIAL deadline, ota.h) */
        HAL_GPIO_WritePin(LED_STATUS_PORT, LED_STATUS_PIN, GPIO_PIN_SET);
        tx_thread_sleep(MS_TO_TICKS(on_ms));
        ota_watchdog_service();
        HAL_GPIO_WritePin(LED_STATUS_PORT, LED_STATUS_PIN, GPIO_PIN_RESET);
        tx_thread_sleep(MS_TO_TICKS(off_ms));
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
    wifi_create();
    bridge_create();
    ecu_app_create();
    ota_create();

    /* ThreadX timer structures are initialised now; let SysTick drive them. */
    g_tx_kernel_running = 1;
}
