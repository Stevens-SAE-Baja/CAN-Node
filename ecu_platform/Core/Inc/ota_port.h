/*
 * Hardware / OS shim of the OTA module (ota.h). ota.c is plain C on top of these functions only (plus mbedTLS), so the
 * protocol and state machine run unchanged in a host test against a fake flash; ota_hw.c implements them on the
 * STM32H563 (HAL flash driver, TAMP backup registers, ThreadX).
 *
 * "slot" below always means the app slot of the INACTIVE bank, the one mapped at logical 0x08100000.
 */
#ifndef OTA_PORT_H
#define OTA_PORT_H

#include <stdint.h>

#define OTA_PORT_BKP_STATE      0       /* backup word 0: magic | state | trial count */
#define OTA_PORT_BKP_GUARD      1       /* backup word 1: CRC-32 of the version string of the image on trial */
#define OTA_PORT_BKP_SWAPFAIL   2       /* backup word 2: OTA_SWAPFAIL_MAGIC if the last swap launch did not take effect */
#define OTA_SWAPFAIL_MAGIC      0x5FA1ED00U

uint32_t ota_port_now_ms(void);

/* Mutual exclusion between the request context (ota_service) and the OTA thread, held only for short state updates. */
void ota_port_lock(void);
void ota_port_unlock(void);

/* Nonzero when this code executes from the logical bank-1 window (< 0x08100000), the only place it may erase from. */
int  ota_port_exec_ok(void);

/* First flash address after the running image (code + initialised data), logical. */
uint32_t ota_port_running_image_end(void);

/* Erase sector 0..OTA_SLOT_SECTORS-1 of the slot (the port refuses anything else) using bank selection mode
 * `bksel_mode` (1: BKSEL = physical bank of the inactive window, 2: BKSEL = logical bank 2). 0 = ok. */
int  ota_port_erase_sector(uint32_t sector, uint32_t bksel_mode);

/* Program len bytes (multiples of 16, offset 16-aligned, within the slot) at slot offset. 0 = ok. Never reprograms. */
int  ota_port_program(uint32_t offset, const uint8_t *data, uint32_t len);

/* Invalidate the instruction cache, then return a pointer through which the slot can be read. */
const uint8_t *ota_port_slot_read(void);

int  ota_port_swap_get(void);               /* SWAP_BANK option (current) */
int  ota_port_swap_toggle(void);            /* stage SWAP_BANK = !current in the option bytes; 0 = ok (host fake: immediate) */
void ota_port_reset(void);                  /* system reset; applies a staged swap (option byte launch from RAM). A host test returns */

uint32_t ota_port_bkp_get(int idx);
void     ota_port_bkp_set(int idx, uint32_t v);

/* Independent watchdog: start (about 16 s timeout, frozen while a debugger halts the core) and refresh. */
void ota_port_wdg_start(void);
void ota_port_wdg_kick(void);

/* Give the CPU to other threads for about a tick (OTA thread, between work units). Host test: no-op. */
void ota_port_yield(void);

#endif /* OTA_PORT_H */
