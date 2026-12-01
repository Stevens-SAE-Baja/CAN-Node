/*
 * IWDG refresh + health supervision, see wdg.h.
 * IWDG clock = LSI 32 kHz / 32 = 1 kHz, reload 2000 = 2.0 s. Requires the IWDG_SW user option byte = 1 (software
 * start, the factory default); with the hardware watchdog option the IWDG would already be running from reset.
 * The IWDG counter is frozen while the core is halted by the debugger (DBGMCU), so BMP debugging is not reset.
 */
#include "wdg.h"
#include "ota.h"
#include "can_if.h"
#include "main.h"
#include "tx_api.h"

#define WDG_RELOAD          2000U           /* ticks of 1 ms */
#define WDG_CHECK_MS        250U
#define WDG_STALE_MS        1500U           /* a monitored thread must report at least this often (led: <= 900 ms) */
#define WDG_THREAD_STACK    512U
#define WDG_THREAD_PRIORITY 12U             /* lowest: proves the other threads are not starving it */

#define MS_TO_TICKS(ms)  ((ULONG)(((ms) * TX_TIMER_TICKS_PER_SECOND) / 1000UL))

static IWDG_HandleTypeDef hiwdg;
static volatile ULONG seen[WDG_COUNT];
static TX_THREAD wdg_thread;
static ULONG wdg_thread_stack[WDG_THREAD_STACK / sizeof(ULONG)];

void wdg_init(void)
{
    __HAL_DBGMCU_FREEZE_IWDG();
    hiwdg.Instance = IWDG;
    hiwdg.Init.Prescaler = IWDG_PRESCALER_32;
    hiwdg.Init.Reload = WDG_RELOAD;
    hiwdg.Init.Window = IWDG_WINDOW_DISABLE;
    hiwdg.Init.EWI = 0;
    if (HAL_IWDG_Init(&hiwdg) != HAL_OK) {
        Error_Handler();
    }
}

void wdg_alive(uint32_t id)
{
    if (id < WDG_COUNT) {
        seen[id] = tx_time_get();
    }
}

static int threads_alive(void)
{
    ULONG now = tx_time_get();

    for (uint32_t i = 0; i < WDG_COUNT; i++) {
        if ((ULONG)(now - seen[i]) > MS_TO_TICKS(WDG_STALE_MS)) {
            return 0;
        }
    }
    return 1;
}

static void wdg_thread_entry(ULONG arg)
{
    ULONG healthy_since = tx_time_get();
    int confirmed = 0;

    (void)arg;
    for (;;) {
        tx_thread_sleep(MS_TO_TICKS(WDG_CHECK_MS));
        if (!threads_alive()) {
            healthy_since = tx_time_get();      /* no refresh: the IWDG resets us if this persists */
            continue;
        }
        (void)HAL_IWDG_Refresh(&hiwdg);
        if (!can_if_healthy()) {
            healthy_since = tx_time_get();
        } else if (!confirmed && (ULONG)(tx_time_get() - healthy_since) >= MS_TO_TICKS(CAN_OTA_CONFIRM_MS)) {
            ota_boot_confirm();
            confirmed = 1;
        }
    }
}

void wdg_create(void)
{
    ULONG now = tx_time_get();

    for (uint32_t i = 0; i < WDG_COUNT; i++) {
        seen[i] = now;                          /* grace period until the monitored threads have started */
    }
    if (tx_thread_create(&wdg_thread, "wdg", wdg_thread_entry, 0,
                         wdg_thread_stack, sizeof(wdg_thread_stack),
                         WDG_THREAD_PRIORITY, WDG_THREAD_PRIORITY,
                         TX_NO_TIME_SLICE, TX_AUTO_START) != TX_SUCCESS) {
        Error_Handler();
    }
}
