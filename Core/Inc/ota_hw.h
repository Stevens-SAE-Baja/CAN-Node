/*
 * Hardware shim under the OTA protocol / boot logic (ota.c). The target implements it in ota_port.c (HAL flash,
 * option bytes, TAMP backup register, FDCAN TX, ThreadX time); the host test (not in the repo) implements it with
 * fake flash arrays so ota.c compiles and runs unmodified on a PC. Addresses passed here are offsets into the
 * inactive bank (the bank mapped at logical 0x08010000), never absolute.
 */
#ifndef OTA_HW_H
#define OTA_HW_H

#include <stdint.h>

#define OTA_HW_BANK_SIZE     0x10000U    /* 64 KB */
#define OTA_HW_SECTOR_SIZE   0x2000U     /* 8 KB, 8 sectors per bank */
#define OTA_HW_QW_SIZE       16U         /* flash programming granule (128 bit) */

uint32_t ota_hw_now_ms(void);
void     ota_hw_yield(void);                                    /* let other threads run (1 tick) */

/* Send one 8 byte frame, standard ID; 0 = queued, nonzero = TX FIFO full (caller retries). */
int      ota_hw_can_send(uint32_t id, const uint8_t d[8]);
void     ota_hw_tx_flush(void);                                 /* wait (bounded) until the TX FIFO is empty */

/* Memory mapped views: running image at logical 0x08000000, inactive bank at logical 0x08010000. */
const uint8_t *ota_hw_running_base(void);
uint32_t ota_hw_running_size(void);                             /* bytes of the running image (.bin size) */
const uint8_t *ota_hw_inactive_base(void);
int      ota_hw_exec_below_inactive(void);                      /* 1 if this code runs from below 0x08010000 */

int      ota_hw_erase_sector(uint32_t sector);                  /* sector 0..7 of the inactive bank, 0 = ok */
int      ota_hw_program(uint32_t off, const uint8_t *data, uint32_t len);   /* off, len multiples of 16; 0 = ok */

int      ota_hw_get_swap(void);                                 /* SWAP_BANK in effect now (0/1) */
int      ota_hw_set_swap(int swap);                             /* program the SWAP_BANK option bit; 0 = ok */

uint32_t ota_hw_bkp_get(void);                                  /* 32 bit boot state word (survives system reset) */
void     ota_hw_bkp_set(uint32_t v);
void     ota_hw_reset(void);                                    /* system reset (does not return on target) */

#endif /* OTA_HW_H */
