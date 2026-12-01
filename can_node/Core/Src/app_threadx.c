/*
 * ThreadX application: the led thread owns the status LED: 1 Hz blink (500 ms on / 500 ms off) while the GPS has no
 * valid fix, mostly on (900 ms on / 100 ms off) with a valid fix, 5 Hz fast blink if CAN init failed.
 * can_if_create() adds the CAN thread (node data TX); ota_port_create() the ota thread (CAN firmware update, higher
 * priority) and wdg_create() the lowest priority watchdog / health thread (wdg.c); gps_create() adds the gps thread (USART1 NMEA receiver,
 * lowest priority); imu_create() adds the imu thread (BNO086 on I2C2, same priority) when built with NODE_IMU.
 */
#include "main.h"
#include "can_if.h"
#include "gps.h"
#include "imu.h"
#include "ota_port.h"
#include "wdg.h"
#include "tx_api.h"

#define LED_THREAD_STACK_SIZE   1024U
#define LED_THREAD_PRIORITY     10U
#define LED_NOFIX_HALF_MS       500U
#define LED_FIX_ON_MS           900U
#define LED_FIX_OFF_MS          100U
#define LED_FAULT_HALF_MS       100U

#define MS_TO_TICKS(ms)  ((ULONG)(((ms) * TX_TIMER_TICKS_PER_SECOND) / 1000UL))

volatile int g_tx_kernel_running;

static TX_THREAD led_thread;
static ULONG led_thread_stack[LED_THREAD_STACK_SIZE / sizeof(ULONG)];

static void led_set(int on)
{
    HAL_GPIO_WritePin(LED_STATUS_PORT, LED_STATUS_PIN, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void led_thread_entry(ULONG arg)
{
    struct gps_fix_snapshot snap;

    (void)arg;
    for (;;) {
        wdg_alive(WDG_LED);
        if (g_can_node.init_result != CAN_INIT_OK) {
            led_set(1);
            tx_thread_sleep(MS_TO_TICKS(LED_FAULT_HALF_MS));
            led_set(0);
            tx_thread_sleep(MS_TO_TICKS(LED_FAULT_HALF_MS));
            continue;
        }
        gps_get_snapshot(&snap);
        if (snap.fix_valid) {
            led_set(1);
            tx_thread_sleep(MS_TO_TICKS(LED_FIX_ON_MS));
            led_set(0);
            tx_thread_sleep(MS_TO_TICKS(LED_FIX_OFF_MS));
        } else {
            led_set(1);
            tx_thread_sleep(MS_TO_TICKS(LED_NOFIX_HALF_MS));
            led_set(0);
            tx_thread_sleep(MS_TO_TICKS(LED_NOFIX_HALF_MS));
        }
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

    can_if_create();
    ota_port_create();
    wdg_create();
    gps_create();
#if CAN_NODE_IMU
    imu_create();
#endif

    /* ThreadX timer structures are initialised now; let SysTick drive them. */
    g_tx_kernel_running = 1;
}
