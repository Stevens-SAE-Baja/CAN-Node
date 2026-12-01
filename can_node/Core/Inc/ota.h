/*
 * CAN OTA firmware update: protocol state machine, image CRC and boot-state (trial / rollback) logic.
 * Protocol: common/Inc/can_proto.h ("Over-the-air firmware update"). Hardware access only through ota_hw.h.
 *
 * Boot state word (one 32 bit backup register, written atomically):
 *   [31:16] OTA_BOOT_MAGIC (anything else = factory / unknown = CONFIRMED)
 *   [11]    trial_swap: the SWAP_BANK value the trial image runs with (guards against an interrupted commit)
 *   [10:8]  state: 0 CONFIRMED, 1 TRIAL, 2 ROLLED_BACK
 *   [7:0]   trial boot count
 */
#ifndef OTA_H
#define OTA_H

#include <stdint.h>
#include "can_proto.h"

#define OTA_BOOT_MAGIC      0xB007U

#define OTA_BOOT_NORMAL     0
#define OTA_BOOT_ROLLBACK   1

struct ota_stats {
    uint32_t cmd_rx;
    uint32_t data_rx;
    uint32_t blocks_ok;
    uint32_t blocks_dup;
    uint32_t crc_fail;
    uint32_t timeouts;
    uint32_t updates;           /* COMMITs that reached the reset */
};

extern struct ota_stats g_ota_stats;

uint32_t ota_crc32(uint32_t crc, const void *buf, uint32_t len);    /* zlib crc32(buf, crc) semantics */

/* Protocol (OTA thread context only). */
void ota_init(uint32_t node_id);
void ota_on_frame(uint32_t id, uint32_t dlc, const uint8_t *d);     /* a frame received on 0x600|node / 0x640|node */
void ota_poll(void);                                                /* timeouts; call every <= 100 ms */
int  ota_session_open(void);

/* Boot state. */
uint32_t ota_boot_word(uint32_t state, uint32_t trial_swap, uint32_t count);
int      ota_boot_decide(uint32_t word, int cur_swap, uint32_t *new_word);   /* pure; OTA_BOOT_* */
void     ota_boot_check(void);                                      /* early in main(); may roll back + reset */
uint32_t ota_boot_state(void);                                      /* CAN_OTA_BOOT_* from the backup register */
uint32_t ota_boot_trial_count(void);
void     ota_boot_confirm(void);                                    /* TRIAL -> CONFIRMED (no-op otherwise) */

#endif /* OTA_H */
