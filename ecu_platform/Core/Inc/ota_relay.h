/*
 * ECU -> CAN node firmware update relay (vehicle ECU only, ECU_ROLE_STA). A PC pushes a CAN node image over the OTA UDP
 * protocol (ota.h) to target 1 + node_id; this module checks it and streams it to the node over the CAN OTA protocol
 * (common/Inc/can_proto.h "Over-the-air firmware update"). ota.c dispatches requests with target 1..16 to
 * ota_relay_service() (request context) and calls ota_relay_worker_step() from the OTA thread, where every blocking
 * CAN wait happens. Plain C over ota_relay_port.h-style hooks below, so a host test runs it unchanged against a
 * simulated CAN bus with the real can_node ota.c on the far side.
 *
 * ---- What the PC sees (same request / reply framing, target = 1 + node_id) ----
 *   manifest   format 2, target type OTA_TARGET_CAN_NODE, image size 64..65536, `flags` = CRC-32 (zlib) of the image
 *              (the node needs it at BEGIN), the same ECDSA signature over the same 80 body bytes (so the CRC is signed).
 *              Format 1 stays the ECU manifest (flags 0); an ECU never accepts a format 2 manifest for itself.
 *   BEGIN      accepted when no other OTA session (ECU's own or relay) is open. State ERASING while the ECU verifies
 *              the signature, checks that the node is on the bus and CONFIRMED (not TRIAL), and the node erases its
 *              inactive bank (BEGIN to the node). Poll STATUS until READY (or ERROR: OTA_E_NODE_*, see ota.h).
 *   WRITE      same payload (u32 offset | 256-multiple data, <= 1024 B). The node only takes sequential blocks, so the
 *              ECU accepts only a contiguous stream: offset == contig -> QUEUED (3 slots, BUSY when full); a range that
 *              is already accepted -> OK (duplicate, nothing is resent to the node); offset > contig (a datagram was
 *              lost) -> OTA_ST_RESEND, the reply's status block `contig` says where to restart. Each accepted WRITE is
 *              sent to the node as 1..4 CAN blocks (256 B each) by the OTA thread, with a CRC check / retry per block.
 *   VERIFY     needs every byte acknowledged by the node. The ECU compares the SHA-256 and the CRC-32 of the bytes it
 *              relayed with the manifest and re-verifies the signature (state VERIFYING -> VERIFIED, or ERROR). The node
 *              is NEVER sent COMMIT before this succeeded.
 *   COMMIT     only in VERIFIED: COMMIT to the node, wait for its OK (or the node's reboot, seen through its heartbeat
 *              uptime), then QUERY until the node runs the new image (CRC-32 == manifest, SWAP_BANK flipped): state DONE.
 *              The node confirms itself ~10 s after booting; INFO shows the progress (boot state).
 *   ABORT      drops the session (and sends ABORT to the node), not during COMMITTING.
 *   INFO       node INFO payload (56 bytes, below). The ECU answers from a cache of the node's QUERY page 0 / 1 and
 *              triggers a refresh when it is older than 1 s: poll INFO until query_age_ms is small.
 *   CONFIRM    NOT_SUPPORTED (the node confirms itself).
 *   STATUS block for a node session (16 bytes): u8 state | u8 error | u8 slots_free | u8 node_status (last CAN_OTA_ST_*
 *   from the node) | u32 contig (bytes accepted by the ECU) | u32 done (bytes acknowledged by the node) | u32 size.
 *   States as in ota.h plus OTA_S_DONE (7).
 *
 *   node INFO payload (OTA_INFO_LEN = 56): u8 proto | u8 target_type (3) | u8 boot_state (CAN_OTA_BOOT_*) |
 *     u8 trial_count | u8 swap_bit | u8 relay_state (OTA_S_*) | u8 node_proto_ver | u8 flags (bit0 ECU has a public
 *     key, bit1 QUERY data valid, bit2 node on the bus, bit3 node has a session open) | u32 max image (65536) |
 *     u32 max_write | u32 node uptime ms (heartbeat) | u8 relay error | u8 node_status | u16 0 | u32 running image
 *     CRC-32 | u32 running image size | u32 query_age_ms (0xFFFFFFFF = never) | u32 bus_age_ms (since the last frame of
 *     the node, 0xFFFFFFFF = never seen) | 16 bytes 0.
 *
 * Timing: the node drops its session after CAN_OTA_SESSION_TIMEOUT_MS (10 s) without a frame; while the PC is slow
 * the OTA thread sends a QUERY every 3 s (also detects a lost session). The relay drops an idle PC session after
 * OTA_SESSION_TIMEOUT_MS (60 s). Per block: reply timeout 500 ms (CAN_OTA_ACK_TIMEOUT_MS), 4 attempts.
 */
#ifndef OTA_RELAY_H
#define OTA_RELAY_H

#include <stdint.h>

#define OTA_RELAY_SLOTS         3U
#define OTA_RELAY_KEEPALIVE_MS  3000UL
#define OTA_RELAY_BLOCK_TRIES   4U
#define OTA_RELAY_QUERY_STALE_MS 1000UL
#define OTA_RELAY_BUS_ONLINE_MS 2500UL
#define OTA_RELAY_NODE_BOOT_MS  25000UL     /* after COMMIT: wait this long for the node to run the new image */
#define OTA_RELAY_AGE_NEVER     0xFFFFFFFFUL

/* Request context (ota_port_lock held by the caller): target 1..16 -> node = target - 1. Returns the reply length. */
uint32_t ota_relay_service(uint32_t node, uint8_t op, uint16_t session, uint32_t seq, const uint8_t *pl, uint32_t plen,
                           uint8_t *out, uint32_t now);

/* OTA thread: one unit of work (a UDP chunk relayed, a QUERY, ...); 1 if it did something. May block for CAN waits. */
int ota_relay_worker_step(void);

/* 1 while a relay session (any state but idle) exists: the ECU's own OTA refuses to start then. */
int ota_relay_active(void);

/* CAN thread: a node reply frame (ID 0x680 | node, DLC 8). Lock free, never blocks. */
void ota_relay_on_frame(uint32_t node, const uint8_t d[8]);

/* ---- hooks implemented by the board (vehicle_ecu/Core/Src/ota_relay_port.c) or a host test ---- */

/* Queue one classic 8 byte frame (standard ID) for transmission. 0 = queued, -1 = TX FIFO full / CAN not running.
 * Thread safe (the CAN thread and the OTA thread may both transmit). */
int  ota_relay_port_can_send(uint32_t id, const uint8_t d[8]);

/* Cancel every frame still waiting in the TX FIFO (nobody on the bus to acknowledge them). */
void ota_relay_port_can_abort(void);

/* Let other threads run: about a tick while waiting for a reply / yield while the TX FIFO is full. */
void ota_relay_port_sleep(void);
void ota_relay_port_tx_wait(void);

/* Node liveness from its data frames: 1 if the node was ever seen; *uptime_ms = uptime from its last heartbeat,
 * *age_ms = time since its last data frame of any kind. */
int  ota_relay_port_node_hb(uint32_t node, uint32_t *uptime_ms, uint32_t *age_ms);

/* SWD diagnostics. */
#define OTA_RELAY_STATUS_MAGIC  0x07A0CA11UL
struct ota_relay_status {
    uint32_t magic;
    uint8_t  state, error, node_status, node;
    uint32_t session_id;
    uint32_t writes_ok, writes_dup, writes_busy, writes_resend, writes_bad;
    uint32_t blocks_ok, block_retries, block_crc_fail, block_timeouts, tx_fail;
    uint32_t sessions, commits, node_aborts;
};
extern volatile struct ota_relay_status g_ota_relay_status;

#endif /* OTA_RELAY_H */
