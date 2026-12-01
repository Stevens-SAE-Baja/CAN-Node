/*
 * Over-the-air firmware update of the ECU application (vehicle_ecu, base_station), shared platform module.
 *
 * Mechanism: the new image is written into the INACTIVE bank's app slot (logical 0x08100000, 816 KB, sectors 0..101;
 * the MM6108 firmware store at bank offset 0xCC000.. is never erased or written), verified (SHA-256 of the flash
 * contents, ECDSA P-256 signature of the manifest, vector table sanity), and then the SWAP_BANK option bit is toggled
 * and the MCU reset: the new image runs at 0x08000000 and the old one stays untouched in the other bank. The new image
 * boots in TRIAL: it must be CONFIRMed over the network within OTA_TRIAL_TIMEOUT_MS, otherwise it is reset, and after
 * OTA_TRIAL_MAX_BOOTS unconfirmed boots the bank swap is undone (rollback). See ota.c / ota_port.h for the structure.
 *
 * ---------------------------------------------------------------------------------------------------------------
 * UDP protocol, port ECU_OTA_UDP_PORT (4211). Binary, little endian, one request datagram -> one reply datagram.
 * Reachable on the Ethernet side (base station) and through the HaLow bridge (vehicle). tools/ota.py is the client.
 *
 *   request header (8 bytes)   u8 op | u8 target | u16 session | u32 seq   then the op's payload
 *   reply   header (8 bytes)   u8 op|0x80 | u8 status | u16 session | u32 seq (echo)   then the payload
 *
 *   target   0 = this ECU. 1..16 = CAN node 0..15: the vehicle ECU relays the update to that node over CAN
 *            (ota_relay.h; the base station answers OTA_ST_NOT_SUPPORTED). Anything else: OTA_ST_BAD_REQUEST.
 *            Ops 0x20..0x3F are reserved (NOT_SUPPORTED).
 *   session  0 for INFO / BEGIN / CONFIRM; the id returned by BEGIN for every later session op. ABORT accepts 0
 *            ("whatever session is open"). STATUS accepts 0 as well and reports the current session id (resume).
 *   seq      chosen by the client, echoed. Datagrams that are not well-formed requests are ignored without a reply
 *            (the base station's poller receives the vehicle's JSON replies on this very port: no reply = no loop).
 *
 *   ops (all numbers LE):
 *     0x01 INFO     no payload. Works in any state. Reply payload (OTA_INFO_LEN = 56 bytes):
 *                     u8 proto (1) | u8 target_type (OTA_TARGET_*) | u8 boot_state (OTA_BOOT_*) | u8 trial_count |
 *                     u8 swap_bit | u8 ota_state (OTA_S_*) | u8 bksel_mode (0 unknown, 1 physical, 2 logical) |
 *                     u8 flags (bit0 public key present) | u32 slot_size | u32 max_write | u32 uptime_ms |
 *                     u32 trial_remaining_ms | char version[32]
 *     0x02 BEGIN    payload = manifest (OTA_MANIFEST_LEN = 144 bytes, below). Checks magic / format / target type vs
 *                   this ECU's role (STA = vehicle, AP = base) / size <= slot. Reply OK + session id + status block;
 *                   the board then checks the signature, erases the inactive slot (ceil(size / 8 KB) sectors, async:
 *                   state ERASING; poll STATUS until READY) and verifies it is blank. BEGIN is refused (BAD_STATE) while the
 *                   running image is in TRIAL (the inactive bank is the rollback image: CONFIRM first). BEGIN with the manifest of the
 *                   open session returns that session (resume); a different manifest while a session is open is
 *                   BAD_STATE (ABORT first). BEGIN of an identical manifest in state ERROR restarts it.
 *     0x03 WRITE    payload = u32 offset | data (1..OTA_MAX_WRITE bytes). offset % 256 == 0; len % 256 == 0 unless
 *                   offset + len == image size (last chunk). Copied into one of OTA_QUEUE_SLOTS buffers; the OTA thread
 *                   programs it: reply QUEUED. Queue full or still erasing: BUSY (retry). A chunk that is already
 *                   programmed (or queued) with identical bytes: OK; with different bytes: DATA_MISMATCH. Writes may
 *                   arrive in any order and repeated.
 *     0x04 STATUS   no payload (session optional). Status block only.
 *     0x05 VERIFY   all chunks must be programmed. SHA-256 of the flash contents == manifest hash, vector table sane,
 *                   signature valid, run by the OTA thread (state VERIFYING -> VERIFIED, or ERROR + code). Poll STATUS.
 *     0x06 COMMIT   only in VERIFIED. Stores TRIAL(0) boot state, toggles SWAP_BANK and resets (~0.5 s after the reply).
 *     0x07 CONFIRM  session 0. In TRIAL: marks the running image CONFIRMED (cancels the 180 s reset and the rollback).
 *                   Otherwise a no-op OK. Reply carries the boot state in the INFO-style 4-byte block below.
 *     0x08 ABORT    drops the session (any state but COMMITTING); the inactive slot is left as is, nothing is swapped.
 *   A session with no valid request for OTA_SESSION_TIMEOUT_MS is aborted.
 *   Node targets (1..16) use the same ops and framing, with the differences listed in ota_relay.h: manifest format 2
 *   (target CAN_NODE, `flags` = image CRC-32), sequential WRITEs only (OTA_ST_RESEND), extra state DONE, node errors.
 *
 *   status block (16 bytes), the payload of every reply to BEGIN WRITE STATUS VERIFY COMMIT ABORT:
 *     u8 state (OTA_S_*) | u8 error (OTA_E_*) | u8 queue_free | u8 boot_state | u32 contig (bytes programmed
 *     contiguously from 0) | u32 done (total bytes programmed) | u32 size (image size, 0 = none)
 *   CONFIRM replies with u8 boot_state | u8 trial_count | u16 0.
 *
 *   manifest (144 bytes; the signature covers SHA-256 of bytes 0..79):
 *      0 u32 magic 'OTAM' (0x4D41544F) | 4 u16 format (1 = ECU image, 2 = CAN node image) | 6 u16 target type (OTA_TARGET_*) | 8 u32 image size |
 *     12 u32 flags (format 1: 0; format 2: CRC-32 of the image) | 16 u8 sha256[32] of the image | 48 char version[32] NUL padded | 80 u8 sig[64] = r || s of
 *     ECDSA P-256 over SHA-256(manifest[0..80)).  A .ota file is the manifest followed by the image.
 */
#ifndef OTA_H
#define OTA_H

#include <stdint.h>

#define ECU_OTA_UDP_PORT        4211U

#define OTA_PROTO_VERSION       1U
#define OTA_MAX_WRITE           1024U       /* largest WRITE data */
#define OTA_UNIT                256U        /* WRITE granularity / idempotency tracking unit */
#define OTA_QUEUE_SLOTS         4U
#define OTA_SESSION_TIMEOUT_MS  60000UL
#define OTA_TRIAL_TIMEOUT_MS    180000UL
#define OTA_TRIAL_MAX_BOOTS     3U
#define OTA_REPLY_MAX           64U         /* largest reply datagram of this module */

#define OTA_SLOT_SIZE           (816UL * 1024UL)    /* app slot: bank offset 0..0xCBFFF (STM32H563xx_FLASH.ld) */
#define OTA_SLOT_SECTORS        102U                /* sectors 0..101; 102..127 hold the MM6108 firmware store */
#define OTA_SECTOR_SIZE         8192UL
#define OTA_INACTIVE_BASE       0x08100000UL        /* logical address of the inactive bank, whatever SWAP_BANK is */

#define OTA_HDR_LEN             8U
#define OTA_STATUS_BLOCK_LEN    16U
#define OTA_INFO_LEN            56U
#define OTA_MANIFEST_LEN        144U
#define OTA_MANIFEST_BODY_LEN   80U
#define OTA_MANIFEST_MAGIC      0x4D41544FUL        /* "OTAM" */
#define OTA_MANIFEST_FORMAT     1U                  /* ECU images */
#define OTA_MANIFEST_FORMAT_NODE 2U                 /* CAN node images: flags = CRC-32 of the image */
#define OTA_NODE_IMAGE_MIN      64U                 /* CAN_OTA_IMAGE_MIN / _MAX (common/Inc/can_proto.h) */
#define OTA_NODE_IMAGE_MAX      65536U
#define OTA_VERSION_LEN         32U

#define OTA_TARGET_VEHICLE_ECU  1U
#define OTA_TARGET_BASE_STATION 2U
#define OTA_TARGET_CAN_NODE     3U

/* ops */
#define OTA_OP_INFO             0x01U
#define OTA_OP_BEGIN            0x02U
#define OTA_OP_WRITE            0x03U
#define OTA_OP_STATUS           0x04U
#define OTA_OP_VERIFY           0x05U
#define OTA_OP_COMMIT           0x06U
#define OTA_OP_CONFIRM          0x07U
#define OTA_OP_ABORT            0x08U
#define OTA_OP_RELAY_FIRST      0x20U               /* reserved: ECU -> CAN node relay */
#define OTA_OP_RELAY_LAST       0x3FU
#define OTA_REPLY_BIT           0x80U

/* reply header status */
#define OTA_ST_OK               0U
#define OTA_ST_QUEUED           1U
#define OTA_ST_BUSY             2U
#define OTA_ST_BAD_REQUEST      3U
#define OTA_ST_BAD_STATE        4U
#define OTA_ST_BAD_SESSION      5U
#define OTA_ST_NOT_SUPPORTED    6U
#define OTA_ST_BAD_MANIFEST     7U
#define OTA_ST_WRONG_TARGET     8U
#define OTA_ST_TOO_BIG          9U
#define OTA_ST_DATA_MISMATCH    10U
#define OTA_ST_BAD_RANGE        11U
#define OTA_ST_RESEND           12U     /* node target: WRITE offset is beyond the contiguous data, restart at status block contig */

/* session states (status block / INFO) */
#define OTA_S_IDLE              0U
#define OTA_S_ERASING           1U      /* signature check, erase, blank check: poll until READY */
#define OTA_S_READY             2U      /* accepting WRITEs */
#define OTA_S_VERIFYING         3U
#define OTA_S_VERIFIED          4U
#define OTA_S_COMMITTING        5U
#define OTA_S_ERROR             6U      /* error code in the status block; ABORT or BEGIN again */
#define OTA_S_DONE              7U      /* node target only: committed and the node runs the new image */

/* error codes (status block) */
#define OTA_E_NONE              0U
#define OTA_E_SIGNATURE         1U      /* manifest signature invalid */
#define OTA_E_NO_KEY            2U      /* firmware was built without a public key (ECU_OTA_PUBKEY) */
#define OTA_E_EXEC_ADDR         3U      /* not running from the bank-1 logical window: refuse to erase */
#define OTA_E_BKSEL             4U      /* erase bank selection self-test failed */
#define OTA_E_ERASE             5U
#define OTA_E_NOT_BLANK         6U      /* erased range does not read 0xFF */
#define OTA_E_PROGRAM           7U
#define OTA_E_READBACK          8U      /* programmed chunk differs from the data */
#define OTA_E_HASH              9U      /* SHA-256 of flash != manifest hash */
#define OTA_E_BAD_IMAGE         10U     /* vector table not plausible for this slot */
#define OTA_E_CRYPTO            11U     /* mbedTLS failure (heap?): VERIFY may be retried */
#define OTA_E_SWAP              12U     /* option byte write failed */
/* node relay (status block byte 3 = the node's last CAN_OTA_ST_* code) */
#define OTA_E_NODE_OFFLINE      13U     /* node not on the bus / does not answer QUERY */
#define OTA_E_NODE_TRIAL        14U     /* node is in TRIAL boot state: it refuses an update until it confirmed itself */
#define OTA_E_NODE_REFUSED      15U     /* node answered BEGIN with an error */
#define OTA_E_NODE_TIMEOUT      16U     /* no (good) reply to a block / COMMIT after the retries */
#define OTA_E_NODE_LOST         17U     /* node dropped the session (timeout, reboot) or is out of sync: start again */
#define OTA_E_NODE_PROG         18U     /* node flash erase / program failure */
#define OTA_E_NODE_COMMIT       19U     /* node rejected COMMIT (CRC / vector table / option byte) */
#define OTA_E_NODE_NOBOOT       20U     /* COMMIT accepted but the node does not run the new image afterwards */
#define OTA_E_CRC               21U     /* CRC-32 of the relayed bytes != manifest */
#define OTA_E_CAN_TX            22U     /* CAN transmit stuck (bus off / no node acknowledging) */

/* boot state (TAMP backup register) */
#define OTA_BOOT_CONFIRMED      0U
#define OTA_BOOT_TRIAL          1U

/* ---- application interface ---- */

/* main(), right after HAL_Init(): evaluate the boot state (TRIAL counting / rollback) and start the IWDG. */
void ota_boot_early(void);

/* tx_application_define: create the OTA thread. */
void ota_create(void);

/* Request datagram payload -> reply datagram payload (<= size, <= OTA_REPLY_MAX); 0 = send nothing. Never blocks long
 * (bridge local-input context); the long work runs in the OTA thread. */
uint32_t ota_service(const uint8_t *req, uint32_t len, uint8_t *out, uint32_t size);

/* Manifest signature check (0 = valid, else OTA_E_*): shared with ota_relay.c. */
uint8_t ota_verify_manifest(const uint8_t *manifest);

/* 1 while the ECU's own OTA session is not idle (the relay refuses to start then). */
int ota_own_active(void);

/* One unit of long work for the OTA thread (ota_hw.c) or a test: returns 1 if it did something, 0 when idle. */
int ota_worker_step(void);

/* Periodically from a thread that proves the scheduler is alive (the LED thread): refreshes the IWDG, or resets when a
 * TRIAL image has not been CONFIRMed within OTA_TRIAL_TIMEOUT_MS. */
void ota_watchdog_service(void);

/* ---- firmware identity, generated at build time (ecu_platform/ecu_version.cmake) ---- */
struct ota_fwinfo {
    char     magic[8];                      /* "ECUFWINF" (tools/ota.py finds the image's version / target with it) */
    uint32_t format;                        /* 1 */
    uint32_t target;                        /* OTA_TARGET_* of this build */
    char     version[OTA_VERSION_LEN];      /* git describe --always --dirty + build time */
};
extern const struct ota_fwinfo ota_fwinfo;

/* Public key (ECDSA P-256, uncompressed point 04 || X || Y), generated at build time from ECU_OTA_PUBKEY
 * (ecu_platform/ota_pubkey.cmake, tools/ota_pubkey_c.py). ota_pubkey_valid = 0: no key, every VERIFY fails. */
extern const uint8_t ota_pubkey[65];
extern const uint8_t ota_pubkey_valid;

/* SWD diagnostics (magic first word). */
#define OTA_STATUS_MAGIC        0x07A0C0DEUL
struct ota_status {
    uint32_t magic;
    uint8_t  state, error, boot_state, trial_count;
    uint32_t session_id;
    uint32_t bksel_mode;
    uint32_t writes_ok, writes_dup, writes_busy, writes_bad;
    uint32_t bytes_programmed;
    uint32_t sessions, commits, rollbacks;
};
extern volatile struct ota_status g_ota_status;

#endif /* OTA_H */
