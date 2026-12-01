/*
 * MM6108 firmware store: mm6108.mbin lives outside the application image, in two permanent flash regions, one at the
 * top of each 1 MB bank (bank offset 0xCC000..0xFFFFF, 208 KB each). The app slot is bank offset 0..0xCBFFF (816 KB,
 * STM32H563xx_FLASH.ld). Neither app flashing nor a future dual-bank (SWAP_BANK) OTA touches the store.
 * Flash it once per board (and whenever the SDK firmware changes) with the `flash_mmfw` target.
 *
 * Each region = 32-byte header + payload (tools/mk_mmfw_store.py writes it; keep the constants there and the
 * addresses in ecu_platform.cmake (flash_mmfw) in sync with this file). Header, little endian:
 *   0  u32 magic         MM_FW_STORE_MAGIC ('MMFW')
 *   4  u32 version       1
 *   8  u32 half index    0 or 1: first / second part of the firmware
 *  12  u32 payload_len   payload bytes in this half
 *  16  u32 total_len     whole firmware length
 *  20  u32 crc32         CRC-32 (IEEE, zlib) of the whole firmware
 *  24  8 bytes           reserved, 0xFF
 * Halves are identified by the header index, never by address: under SWAP_BANK the two logical addresses swap
 * physical banks, so either region may hold half 0.
 */
#ifndef MM_FW_STORE_H
#define MM_FW_STORE_H

#include <stdbool.h>
#include <stdint.h>

#include "mmhal_wlan.h"

#define MM_FW_STORE_ADDR_A      0x080CC000UL    /* bank 1 offset 0xCC000 */
#define MM_FW_STORE_ADDR_B      0x081CC000UL    /* bank 2 offset 0xCC000 */
#define MM_FW_STORE_REGION_SIZE 0x34000UL       /* 208 KB */
#define MM_FW_STORE_HDR_SIZE    32UL
#define MM_FW_STORE_MAX_PAYLOAD (MM_FW_STORE_REGION_SIZE - MM_FW_STORE_HDR_SIZE)
#define MM_FW_STORE_MAGIC       0x57464D4DUL    /* "MMFW" little endian */
#define MM_FW_STORE_VERSION     1UL

/* Maps a flash address to a readable pointer. Identity on the target; a host test may override it. */
#ifndef MM_FW_STORE_MAP
#define MM_FW_STORE_MAP(addr)   ((const uint8_t *)(uintptr_t)(addr))
#endif

/* Locate and validate the store (headers + CRC over the whole firmware). Logs the reason on failure. */
bool mm_fw_store_validate(void);

/* mmhal_wlan_read_fw_file() semantics on the store (see mmhal_wlan_binaries.c). */
void mm_fw_store_read(uint32_t offset, uint32_t requested_len, struct mmhal_robuf *robuf);

#endif /* MM_FW_STORE_H */
