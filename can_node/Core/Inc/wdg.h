/*
 * Watchdog + health supervision. IWDG (~2 s) is started early in main() (wdg_init); a low priority thread
 * refreshes it every WDG_CHECK_MS only while every monitored thread has reported in within WDG_STALE_MS
 * (wdg_alive(), called from the led, can and ota threads), so a hung or starved system resets. The same thread
 * confirms a TRIAL image (ota_boot_confirm) once the system has been healthy (threads alive, CAN initialised
 * and not bus-off) for CAN_OTA_CONFIRM_MS continuously.
 */
#ifndef WDG_H
#define WDG_H

#include <stdint.h>

#define WDG_LED     0U
#define WDG_CAN     1U
#define WDG_OTA     2U
#define WDG_COUNT   3U

void wdg_init(void);                    /* main(): freeze in debug, start the IWDG */
void wdg_create(void);                  /* tx_application_define(): the supervising thread */
void wdg_alive(uint32_t id);            /* a monitored thread reports it is running (cheap, any context) */

#endif /* WDG_H */
