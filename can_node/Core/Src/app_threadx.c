/*
 * ThreadX application: the led thread owns the status LED and polls every 50 ms, computing on/off from the tick:
 *   CAN init failed: 5 Hz fast blink; safe mode or app stuck: 3 short blinks, then a pause (2 s period);
 *   app owns the LED (node_led): the pin is not touched; otherwise the base pattern: with GPS 1 Hz while there is no
 *   fix and mostly on (900 ms on / 100 ms off) with a fix, without GPS (or with GPS off) 900 / 100 "running".
 * can_if_create() adds the CAN thread (heartbeat, frame TX); ota_port_create() the ota thread (CAN firmware
 * update, higher priority) and wdg_create() the lowest priority watchdog / health thread (wdg.c); gps_create() adds
 * the gps thread (USART1 NMEA receiver, lowest priority) when built with CAN_NODE_GPS; imu_create() adds the imu
 * thread (BNO086 on I2C2, same priority) when built with CAN_NODE_IMU. node_app_create() adds the app thread last (harness/Src/node_board.c, priority below all
 * of them).
 */
#include "main.h"
#include "can_if.h"
#include "gps.h"
#include "imu.h"
#include "ota_port.h"
#include "wdg.h"
#include "node_api.h"
#include "node_board.h"
#include "tx_api.h"

#define LED_THREAD_STACK_SIZE   1536U
#define LED_THREAD_PRIORITY     10U
#define LED_POLL_MS             50U

#define MS_TO_TICKS(ms)  ((ULONG)(((ms) * TX_TIMER_TICKS_PER_SECOND) / 1000UL))

volatile int g_tx_kernel_running;

static TX_THREAD led_thread;
static ULONG led_thread_stack[LED_THREAD_STACK_SIZE / sizeof(ULONG)];

static volatile bool led_fault;             /* a fault pattern owns the pin: node_led() must not write it */

static void led_set(int on)
{
    HAL_GPIO_WritePin(LED_STATUS_PORT, LED_STATUS_PIN, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void led_app_write(bool on)
{
    if (!led_fault) {
        led_set(on);
    }
}

static void led_thread_entry(ULONG arg)
{
    bool stuck_logged = false;
    bool was_fault = false;

    (void)arg;
    for (;;) {
        uint32_t ms = (uint32_t)tx_time_get();      /* 1 kHz tick */
        bool stuck = node_app_stuck();
        bool fault = true;
        bool on = false;
        bool app_on;

        wdg_alive(WDG_LED);
        node_fault_tick();
        if (stuck && !stuck_logged) {
            node_log("app stuck: user_loop() has not returned for 2 s");
        }
        stuck_logged = stuck;

        if (g_can_node.init_result != CAN_INIT_OK) {
            on = (ms % 200U) < 100U;                            /* 5 Hz */
        } else if (stuck || node_fault_safe_mode()) {
            uint32_t p = ms % 2000U;

            on = p < 500U && (p % 200U) < 100U;                 /* 3 short blinks, pause */
        } else {
            fault = false;
        }
        led_fault = fault;

        if (fault) {
            led_set(on);
        } else if (node_led_owned(&app_on)) {
            if (was_fault) {
                led_set(app_on);                                /* give back what the app wanted */
            }
        } else {
#if CAN_NODE_GPS
            struct gps_fix_snapshot snap;

            gps_get_snapshot(&snap);
            on = snap.fix_valid ? (ms % 1000U) < 900U : (ms % 1000U) < 500U;
#else
            on = (ms % 1000U) < 900U;
#endif
            led_set(on);
        }
        was_fault = fault;
        tx_thread_sleep(MS_TO_TICKS(LED_POLL_MS));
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
#if CAN_NODE_GPS
    gps_create();
#endif
#if CAN_NODE_IMU
    imu_create();
#endif
    node_fault_register();
    node_app_create();

    /* ThreadX timer structures are initialised now; let SysTick drive them. */
    g_tx_kernel_running = 1;
}
