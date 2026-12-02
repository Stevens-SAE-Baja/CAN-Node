/*
 * CAN protocol shared by the CAN nodes (STM32H503) and the ECU (STM32H563).
 * Classic CAN 2.0 at 500 kbit/s, 11-bit IDs, node -> ECU data only. Every node (0..15) is symmetric: the node id
 * is the low nibble of each data ID. FDCAN kernel clock = 25 MHz HSE: 25 MHz / 1 = 25 MHz tq, 50 tq per bit
 * (1 sync + 39 + 10), sample point 80 %.
 * Node data (heartbeat, GPS, IMU; IDs 0x200..0x2FF) is described in the "Node data" section; the firmware update
 * protocol (IDs 0x600..0x6FF, ECU -> node commands and node replies) in the "Over-the-air firmware update" section.
 * Defines and small static inline helpers only (no HAL include).
 */
#ifndef CAN_PROTO_H
#define CAN_PROTO_H

#include <stdint.h>

/* Bit timing (500 kbit/s from the 25 MHz HSE) */
#define CAN_PROTO_NOM_PRESCALER   1U
#define CAN_PROTO_NOM_TSEG1       39U
#define CAN_PROTO_NOM_TSEG2       10U
#define CAN_PROTO_NOM_SJW         10U

/* FDCAN data length code (0..15) to bytes. */
static inline uint32_t can_proto_dlc_bytes(uint32_t code)
{
    static const uint8_t tbl[16] = { 0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64 };

    return tbl[code & 0xFU];
}

static inline void can_proto_put_u32le(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16);
    p[3] = (uint8_t)(v >> 24);
}

static inline uint32_t can_proto_get_u32le(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline void can_proto_put_u16le(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

static inline uint32_t can_proto_get_u16le(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8);
}

static inline int32_t can_proto_get_i32le(const uint8_t *p)
{
    return (int32_t)can_proto_get_u32le(p);
}

/* ---- Node data (node -> ECU telemetry) ----
 *
 * Every frame: classic CAN, DLC 8 (CAN_DATA_DLC), little endian multi-byte fields, 11-bit ID
 *     ID = CAN_ID_DATA_BASE (0x200) | (type << 4) | node_id        (node_id 0..15, type 0..15)
 * so 0x200..0x2FF is node data; filter with ID 0x200 mask CAN_ID_DATA_MASK (0x700) and decode the type and node
 * with can_data_type() / can_data_node(). Node data flows node -> ECU only; the ECU never sends it.
 *
 * Types:
 *   CAN_DATA_HB (0x0), every node, every CAN_DATA_HB_MS (1000 ms):
 *     [0..3] node uptime ms u32, [4] capability bitmask (CAN_CAP_*), [5] CAN_DATA_PROTO_VER,
 *     [6] heartbeat sequence u8 (increments by 1 per heartbeat, wraps), [7] 0
 *   CAN_DATA_GPS_POS (0x1): [0..3] latitude deg * 1e7 i32 (south negative), [4..7] longitude deg * 1e7 i32
 *     (west negative). Last known position; valid only while GPS_STAT fix_valid = 1 (stale otherwise).
 *   CAN_DATA_GPS_VEL (0x2): [0..3] altitude MSL cm i32, [4..5] ground speed cm/s u16 (saturates at 65535),
 *     [6..7] course over ground deg * 100 u16 (0..35999). Last known values, valid while fix_valid = 1.
 *   CAN_DATA_GPS_STAT (0x3):
 *     [0] flags: bit 0 fix_valid (RMC status A), bits 1..3 GGA fix quality 0..7 (saturates at 7),
 *         bits 4..7 0
 *     [1] satellites in use u8 (saturates at 255)
 *     [2..3] HDOP * 100 u16 (saturates at 65535)
 *     [4..7] fix age ms u32: ms since the GPS last produced a valid fix, 0xFFFFFFFF = never
 *   CAN_DATA_GPS_TIME (0x4): [0..3] UTC milliseconds since midnight u32, [4] day 1..31, [5] month 1..12,
 *     [6] year - 2000, [7] 0. [4..6] are all 0 when the receiver has not reported a date yet.
 *
 *   CAN_DATA_IMU_ACCEL (0x5): [0..1] x, [2..3] y, [4..5] z: int16 LE, 0.01 m/s^2 (saturates at +-32767),
 *     [6] accuracy 0..3 (BNO08x status bits 1:0, 3 = best), [7] sample sequence u8 (increments per new sensor
 *     sample of this report, wraps). Accelerometer including gravity, sensor frame.
 *   CAN_DATA_IMU_LINACC (0x6): same layout as ACCEL; linear acceleration (gravity removed).
 *   CAN_DATA_IMU_GYRO (0x7): [0..1] x, [2..3] y, [4..5] z: int16 LE, 0.1 deg/s (saturates), [6] accuracy 0..3,
 *     [7] sample sequence u8. Calibrated gyroscope.
 *   CAN_DATA_IMU_QUAT (0x8): [0..1] i, [2..3] j, [4..5] k, [6..7] real: int16 LE, Q14 fixed point (1.0 = 16384),
 *     rotation vector (unit quaternion, sensor frame).
 *   CAN_DATA_IMU_STAT (0x9), every CAN_DATA_IMU_STAT_MS (1000 ms), always sent by a node built with the IMU even
 *     if the IMU is not found: [0] state (CAN_IMU_STATE_ABSENT 0 = never answered on the bus, INIT 1 = starting,
 *     RUNNING 2, ERROR 3 = was found but lost / re-initializing), [1] rotation vector accuracy 0..3,
 *     [2..3] heading accuracy deg * 100 u16 (rotation vector accuracy estimate), [4] sensor resets seen
 *     (saturates at 255), [5] I2C errors (saturates at 255), [6] configured report rate Hz, [7] 0
 *
 * IMU frames (only from a node with CAN_CAP_IMU) ACCEL, LINACC, GYRO and QUAT are sent every 1000 / rate ms (rate
 * = [6] of IMU_STAT, 1..100 Hz) carrying the latest sample, only while the state is RUNNING and only once that
 * report has produced at least one sample. All are the same instant to within a few ms (TX FIFO spreading).
 *
 * GPS frames (only from a node with CAN_CAP_GPS) are sent as a group, in the order POS, VEL, STAT, TIME, once per
 * new GPS RMC sentence (about 1 Hz). POS and VEL are left out of the group until the receiver has had a valid
 * fix at least once. If no RMC arrived for 1000 ms (GPS unplugged, no sentences), STAT + TIME are still sent every
 * 1000 ms so the ECU sees the GPS state (fix age keeps growing, fix_valid stays what it last was). Frames of a
 * group may be spread over a few ms (TX FIFO depth); the ECU should treat a group as complete at TIME.
 *
 * User channels (types CAN_DATA_USER_FIRST 0xA .. CAN_DATA_USER_LAST 0xF = app channels 0..5): six types left to the
 * app running on the node. Always 8 bytes; the layout (floats, integers, bytes) is chosen by that app and is not
 * known to this protocol, so the receiver must unpack what the sender packed. A node with CAN_CAP_USER may send them.
 * Each channel is sent at most once per 10 ms.
 */
#define CAN_ID_DATA_BASE          0x200U
#define CAN_ID_DATA_MASK          0x700U  /* (id & mask) == CAN_ID_DATA_BASE selects node data */
#define CAN_NODE_ID_MAX           15U
#define CAN_DATA_DLC              8U
#define CAN_DATA_PROTO_VER        1U

#define CAN_DATA_HB               0x0U
#define CAN_DATA_GPS_POS          0x1U
#define CAN_DATA_GPS_VEL          0x2U
#define CAN_DATA_GPS_STAT         0x3U
#define CAN_DATA_GPS_TIME         0x4U
#define CAN_DATA_IMU_ACCEL        0x5U
#define CAN_DATA_IMU_LINACC       0x6U
#define CAN_DATA_IMU_GYRO         0x7U
#define CAN_DATA_IMU_QUAT         0x8U
#define CAN_DATA_IMU_STAT         0x9U
#define CAN_DATA_USER_FIRST       0xAU    /* app channel 0; app channel c is type 0xA + c */
#define CAN_DATA_USER_LAST        0xFU    /* app channel 5 */

#define CAN_DATA_HB_MS            1000U
#define CAN_DATA_GPS_MAX_GAP_MS   1000U   /* STAT + TIME are sent at least this often */
#define CAN_DATA_IMU_STAT_MS      1000U

#define CAN_CAP_GPS               0x01U   /* HB [4] capability bits; GPS, IMU: once the node has sent such a frame */
#define CAN_CAP_IMU               0x02U
#define CAN_CAP_USER              0x04U   /* node firmware can send app channels (types 0xA..0xF) */

#define CAN_IMU_STATE_ABSENT      0U      /* IMU_STAT [0] */
#define CAN_IMU_STATE_INIT        1U
#define CAN_IMU_STATE_RUNNING     2U
#define CAN_IMU_STATE_ERROR       3U

#define CAN_GPS_STAT_FIX_VALID    0x01U   /* STAT [0] bit 0 */
#define CAN_GPS_STAT_QUAL_SHIFT   1U      /* STAT [0] bits 1..3 */
#define CAN_GPS_STAT_QUAL_MASK    0x7U
#define CAN_GPS_FIX_AGE_NEVER     0xFFFFFFFFUL

static inline uint32_t can_data_id(uint32_t type, uint32_t node)
{
    return CAN_ID_DATA_BASE | ((type & 0xFU) << 4) | (node & 0xFU);
}

static inline uint32_t can_data_type(uint32_t id)
{
    return (id >> 4) & 0xFU;
}

static inline uint32_t can_data_node(uint32_t id)
{
    return id & 0xFU;
}

/* 1 if id is in the node data range 0x200..0x2FF. */
static inline int can_is_data_id(uint32_t id)
{
    return (id & CAN_ID_DATA_MASK) == CAN_ID_DATA_BASE;
}

/* ---- Over-the-air firmware update (ECU -> node image transfer over CAN) ----
 *
 * The vehicle ECU pushes a firmware image (<= 64 KB, the node's CAN_OTA_IMAGE_MAX) into the node's inactive flash
 * bank; the node verifies it, swaps banks and reboots into it ("trial"), and confirms itself after 10 s of healthy
 * running, otherwise it rolls back to the previous image. Classic CAN, 8-byte frames (DLC must be 8 on every OTA
 * frame; the node ignores/rejects others), little endian, 11-bit IDs outside the node data range:
 *
 *     CAN_OTA_CMD_BASE   0x600 | node   ECU -> node  command (byte 0 = opcode)
 *     CAN_OTA_DATA_BASE  0x640 | node   ECU -> node  bulk data (block payload bytes, in order)
 *     CAN_OTA_REPLY_BASE 0x680 | node   node -> ECU  reply (byte 0 = opcode echo, byte 1 = status)
 *
 * A node accepts only its own two ECU->node IDs (hardware filters); everything else is rejected. The node still
 * sends its normal node data (heartbeat, GPS, IMU) during an update. Only one OTA session per node at a time;
 * several nodes can be updated one after the other (the ECU should serialize them to keep the bus load sane).
 *
 * Replies: DLC 8, [0] = opcode echo, [1] = status (CAN_OTA_ST_*), [2..7] opcode specific, unused bytes 0. The node
 * answers every command frame exactly once (except where noted), always on 0x680 | node. The ECU matches replies
 * to commands by opcode (and, for BLOCK, the offset). u24 = 3 bytes little endian.
 *
 * Status codes (reply byte 1):
 *   CAN_OTA_ST_OK            0  done
 *   CAN_OTA_ST_BAD_STATE     1  command not valid in the current state (no session, blocks not complete, node in
 *                               trial boot, ...)
 *   CAN_OTA_ST_BAD_ARG       2  malformed / out of range argument (size, offset not multiple of 256 or beyond the
 *                               next expected offset, DLC != 8, ...)
 *   CAN_OTA_ST_ERASE_FAIL    3  erase or blank check of the inactive bank failed
 *   CAN_OTA_ST_PROG_FAIL     4  flash program / read-back verify failed, or the bank swap option could not be set
 *   CAN_OTA_ST_CRC_FAIL      5  CRC mismatch (block CRC for BLOCK, whole image CRC for COMMIT)
 *   CAN_OTA_ST_IMAGE_INVALID 6  image failed the vector table sanity check (COMMIT)
 *   CAN_OTA_ST_BUSY          7  reserved (the node is single threaded and queues commands; not currently sent)
 *   CAN_OTA_ST_BAD_OP        8  unknown opcode
 *
 * CRC-32 everywhere = zlib / IEEE 802.3 (reflected polynomial 0xEDB88320, init 0xFFFFFFFF, final xor
 * 0xFFFFFFFF; python zlib.crc32(data)).
 *
 * Commands (ECU -> node, 0x600 | node, DLC 8):
 *
 *   CAN_OTA_OP_QUERY (0x05): [1] page (0 or 1), [2..7] 0. Allowed in any state, never changes anything.
 *     Reply [0] = 0x05, [1] status (OK, or BAD_ARG for a page > 1), [2] page, then
 *       page 0: [3] flags (CAN_OTA_QF_*: bit 0 SWAP_BANK option bit currently in effect, bits 2..1 boot state
 *               CAN_OTA_BOOT_CONFIRMED 0 / TRIAL 1 / ROLLED_BACK 2 (the last trial was rolled back), bit 3 an OTA
 *               session is open), [4..7] CRC-32 of the running image (the image bytes as in the .bin file: from
 *               0x08000000 to the end of the .data load image).
 *       page 1: [3] CAN_OTA_PROTO_VER, [4] trial boot count (0..255, only meaningful in TRIAL), [5..7] running
 *               image size in bytes, u24 (the .bin size).
 *
 *   CAN_OTA_OP_BEGIN (0x01): [1..3] image size in bytes u24 (CAN_OTA_IMAGE_MIN 64 .. CAN_OTA_IMAGE_MAX 65536),
 *     [4..7] CRC-32 of the whole image. Opens (or restarts) a session: the node erases the sectors of the inactive
 *     bank covering `size` (8 KB sectors, one at a time, in its OTA thread), checks they read back 0xFF and replies.
 *     The erase takes ~10..300 ms (up to 8 sectors); the ECU waits up to CAN_OTA_BEGIN_TIMEOUT_MS (2000 ms).
 *     Reply OK: [2..4] size echo, [5] number of sectors erased, [6..7] 0. Errors: BAD_ARG (size out of range),
 *     BAD_STATE (the node is in TRIAL boot state: the inactive bank still holds the rollback image, so an update
 *     is refused until the running image is confirmed; or the running code is not in the lower bank),
 *     ERASE_FAIL. A BEGIN always starts over from offset 0 (any earlier progress is lost). After a failed BEGIN
 *     there is no session.
 *
 *   CAN_OTA_OP_BLOCK (0x02): [1..3] offset u24 (multiple of CAN_OTA_BLOCK_SIZE 256), [4..7] CRC-32 of the block's
 *     bytes. The block header is followed on 0x640 | node by exactly ceil(len / 8) data frames (DLC 8) carrying the
 *     block bytes in order, where len = 256 for every block except the last (len = size - offset, last frame zero
 *     padded; the padding is not part of the CRC). The node derives len from the session size. Frame order is
 *     preserved on the bus (single sender, same ID). The ECU may send the data frames back to back right after the
 *     header (the node queues 32 frames) but must not send a new header before all frames of the previous block
 *     were sent. When the last frame has arrived the node checks the CRC, programs the block into flash (128-bit
 *     aligned, each quad-word exactly once), reads it back, and replies.
 *     Reply: [2..4] offset echo, [5..7] next expected offset u24 (= number of image bytes programmed so far,
 *     always present, also in errors, so the ECU can resynchronise). Status:
 *       OK         block programmed, or a duplicate of an already programmed block (offset < next expected and the
 *                  CRC equals the CRC of the flash contents there: the lost ACK case; nothing is reprogrammed)
 *       CRC_FAIL   data CRC mismatch: nothing programmed, the ECU resends the whole block (header + data)
 *       BAD_ARG    offset not a multiple of 256, offset >= size, offset > next expected (gap), or a block already
 *                  written with different contents (cannot be overwritten)
 *       BAD_STATE  no session
 *       PROG_FAIL  program or read-back verify failed (the session is lost: the node returns to idle, send BEGIN)
 *     Blocks must be sent in increasing offset order starting at 0 (offset == next expected, or a duplicate of
 *     an earlier one). If data frames are missing the node waits CAN_OTA_BLOCK_TIMEOUT_MS (1000 ms) and silently
 *     drops the partial block; a new BLOCK header while one is being collected restarts the collection. The ECU
 *     therefore should time out a BLOCK without reply after ~CAN_OTA_ACK_TIMEOUT_MS (500 ms) and resend header +
 *     data (up to a few times, then ABORT). Data frames while no block is being collected are ignored.
 *
 *   CAN_OTA_OP_COMMIT (0x03): [1..7] 0. Allowed only after every byte of the image was programmed (next expected
 *     offset == size). The node verifies the CRC-32 of the whole inactive-bank image against BEGIN's CRC
 *     (CRC_FAIL; the session is dropped), sanity-checks its vector table (word 0 initial SP in 0x20000000..
 *     0x20008000 and 4-byte aligned; word 1 reset handler with the Thumb bit set and its address inside the image
 *     (0x08000000 .. 0x08000000 + size); else IMAGE_INVALID, session dropped), records TRIAL boot state, toggles
 *     the SWAP_BANK option bit (PROG_FAIL if that fails; the node keeps running the old image), replies
 *     OK [2..4] = size, [5..7] 0, and about 20 ms later resets into the new image. Errors: BAD_STATE (no session
 *     or blocks missing). If the OK reply is lost (or the node reset before sending it) the ECU sees the node's
 *     uptime restart in its heartbeat; it must then QUERY: SWAP_BANK flipped and boot state TRIAL (or CONFIRMED
 *     after ~10 s) and the running image CRC equal to the sent image's CRC means the update succeeded.
 *
 *   CAN_OTA_OP_ABORT (0x04): [1..7] 0. Drops the session (the inactive bank is left as is). Reply OK always.
 *
 * Session timeout: if the node receives no frame on its two OTA IDs for CAN_OTA_SESSION_TIMEOUT_MS (10 s) the
 * session is dropped silently (next BLOCK/COMMIT then gets BAD_STATE).
 *
 * Boot / rollback (node side, informational for the ECU): after COMMIT the node reboots into the new image in
 * TRIAL state. Each boot in TRIAL increments a trial counter kept in a backup register; if it exceeds
 * CAN_OTA_TRIAL_MAX_BOOTS (3) the node swaps back to the previous image (boot state ROLLED_BACK). The new image
 * becomes CONFIRMED after CAN_OTA_CONFIRM_MS (10 s) with the CAN controller not bus-off and its threads alive. An
 * independent watchdog (2 s) resets a hung node. A power cycle without a backup supply forgets the trial state
 * (the image then counts as confirmed). The ECU should verify success with QUERY after ~12 s: boot state
 * CONFIRMED and the new CRC. A node in TRIAL refuses BEGIN (BAD_STATE).
 *
 * Typical ECU sequence: QUERY (check state) -> BEGIN (wait <= 2 s) -> BLOCK 0, 256, 512 ... (each: header, data
 * frames, wait for reply; resend on CRC_FAIL / timeout) -> COMMIT -> wait for reboot -> QUERY after ~12 s.
 */
#define CAN_ID_OTA_CMD_BASE        0x600U   /* ECU -> node command: 0x600 | node */
#define CAN_ID_OTA_DATA_BASE       0x640U   /* ECU -> node bulk data: 0x640 | node */
#define CAN_ID_OTA_REPLY_BASE      0x680U   /* node -> ECU reply: 0x680 | node */
#define CAN_OTA_DLC                8U
#define CAN_OTA_PROTO_VER          1U

#define CAN_OTA_OP_BEGIN           0x01U
#define CAN_OTA_OP_BLOCK           0x02U
#define CAN_OTA_OP_COMMIT          0x03U
#define CAN_OTA_OP_ABORT           0x04U
#define CAN_OTA_OP_QUERY           0x05U

#define CAN_OTA_ST_OK              0U
#define CAN_OTA_ST_BAD_STATE       1U
#define CAN_OTA_ST_BAD_ARG         2U
#define CAN_OTA_ST_ERASE_FAIL      3U
#define CAN_OTA_ST_PROG_FAIL       4U
#define CAN_OTA_ST_CRC_FAIL        5U
#define CAN_OTA_ST_IMAGE_INVALID   6U
#define CAN_OTA_ST_BUSY            7U
#define CAN_OTA_ST_BAD_OP          8U

#define CAN_OTA_BOOT_CONFIRMED     0U       /* QUERY page 0 flags bits 2..1 */
#define CAN_OTA_BOOT_TRIAL         1U
#define CAN_OTA_BOOT_ROLLED_BACK   2U
#define CAN_OTA_QF_SWAP_BANK       0x01U    /* QUERY page 0 [3] flags */
#define CAN_OTA_QF_BOOT_SHIFT      1U
#define CAN_OTA_QF_BOOT_MASK       0x3U
#define CAN_OTA_QF_SESSION         0x08U

#define CAN_OTA_IMAGE_MAX          65536U   /* bytes, one flash bank */
#define CAN_OTA_IMAGE_MIN          64U
#define CAN_OTA_BLOCK_SIZE         256U
#define CAN_OTA_BEGIN_TIMEOUT_MS   2000U    /* ECU wait for the BEGIN reply */
#define CAN_OTA_ACK_TIMEOUT_MS     500U     /* ECU wait for a BLOCK / COMMIT reply before resending */
#define CAN_OTA_BLOCK_TIMEOUT_MS   1000U    /* node: drop a partially received block after this */
#define CAN_OTA_SESSION_TIMEOUT_MS 10000U
#define CAN_OTA_TRIAL_MAX_BOOTS    3U
#define CAN_OTA_CONFIRM_MS         10000U

static inline uint32_t can_ota_cmd_id(uint32_t node)   { return CAN_ID_OTA_CMD_BASE | (node & 0xFU); }
static inline uint32_t can_ota_data_id(uint32_t node)  { return CAN_ID_OTA_DATA_BASE | (node & 0xFU); }
static inline uint32_t can_ota_reply_id(uint32_t node) { return CAN_ID_OTA_REPLY_BASE | (node & 0xFU); }

static inline void can_proto_put_u24le(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16);
}

static inline uint32_t can_proto_get_u24le(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16);
}

#endif /* CAN_PROTO_H */
