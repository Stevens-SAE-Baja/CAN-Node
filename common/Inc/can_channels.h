/*
 * App channels: how a CAN node sends its own data to the vehicle ECU without the ECU knowing the sensor in advance.
 * Shared by the CAN-Node and ECU repos; this file and Src/can_channels.c must stay identical in both.
 *
 * A node's app registers a channel: a number, a name and 1..8 fields, each with a name, a unit, a type and a scale. The
 * node then sends two kinds of frames (classic CAN, 11-bit ID, always 8 bytes, little endian):
 *
 *   DATA   ID 0x400 | channel << 4 | node     (0x400..0x5FF: channel 0..31, node 0..15)
 *          The fields packed one after the other in the order they were registered, no padding, unused bytes 0.
 *          At most 8 bytes in total. Physical value = raw value * scale (a scale of 0 means 1).
 *   DESC   ID 0x700 | node                    (0x700..0x70F, the lowest priority on the bus)
 *          One piece of a channel's description:
 *          [0] channel, [1] piece number 0.., [2] length of the whole description in bytes, [3..7] its next 5 bytes
 *          (piece k carries bytes 5k .. 5k + 4, zero padded at the end)
 *
 * A description is this byte string (CAN_CH_DESC_MAX bytes at most):
 *   [0] CAN_CH_DESC_VER, [1] number of fields, channel name + NUL,
 *   then per field: type u8 (enum can_ch_type), scale f32, name + NUL, unit + NUL,
 *   then CRC-16 (CCITT: polynomial 0x1021, start 0xFFFF, no reflection) of everything before it, low byte first.
 *
 * The node repeats its descriptions for ever, channel after channel, piece after piece: one piece every
 * CAN_CH_DESC_FAST_MS until every channel has been sent twice after the last registration, then one every
 * CAN_CH_DESC_SLOW_MS. Nobody has to ask for them: an ECU that starts late or missed a piece completes the description
 * on the next round. Data may arrive before its description; the receiver keeps the raw bytes until it can decode them.
 * When a node restarts with other firmware its descriptions change: a complete, valid description that differs from
 * the stored one replaces it. A receiver must also forget a node's descriptions when the uptime in its heartbeat goes
 * backwards, so that new data is never shown under an old name.
 *
 * Names and units: printable ASCII except '"' and '\\'. Channel names are unique on a node.
 */
#ifndef CAN_CHANNELS_H
#define CAN_CHANNELS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define CAN_ID_CH_DATA_BASE    0x400U
#define CAN_ID_CH_DATA_MASK    0x600U      /* (id & mask) == base selects channel data */
#define CAN_ID_CH_DESC_BASE    0x700U
#define CAN_ID_CH_DESC_MASK    0x7F0U
#define CAN_CH_COUNT           32U         /* channels per node */

#define CAN_CH_DESC_VER        1U
#define CAN_CH_FIELDS_MAX      8U
#define CAN_CH_NAME_MAX        15U         /* characters, without the NUL */
#define CAN_CH_FIELD_NAME_MAX  11U
#define CAN_CH_UNIT_MAX        7U
#define CAN_CH_DESC_MAX        (2U + CAN_CH_NAME_MAX + 1U + \
                                CAN_CH_FIELDS_MAX * (5U + CAN_CH_FIELD_NAME_MAX + 1U + CAN_CH_UNIT_MAX + 1U) + 2U)
#define CAN_CH_PIECE_BYTES     5U
#define CAN_CH_PIECES_MAX      ((CAN_CH_DESC_MAX + CAN_CH_PIECE_BYTES - 1U) / CAN_CH_PIECE_BYTES)
#define CAN_CH_DESC_FAST_MS    20U
#define CAN_CH_DESC_SLOW_MS    100U

enum can_ch_type {                          /* the numbers are on the wire: never change them, only add */
    CAN_CH_F32 = 0, CAN_CH_I32 = 1, CAN_CH_U32 = 2, CAN_CH_I16 = 3, CAN_CH_U16 = 4, CAN_CH_I8 = 5, CAN_CH_U8 = 6,
    CAN_CH_TYPES
};

struct can_ch_field {
    char    name[CAN_CH_FIELD_NAME_MAX + 1U];
    char    unit[CAN_CH_UNIT_MAX + 1U];
    uint8_t type;                           /* enum can_ch_type */
    float   scale;                          /* physical = raw * scale, 0 = 1 */
};

struct can_ch_desc {
    char    name[CAN_CH_NAME_MAX + 1U];
    uint8_t fields;
    struct can_ch_field field[CAN_CH_FIELDS_MAX];
};

static inline uint32_t can_ch_data_id(uint32_t channel, uint32_t node)
{
    return CAN_ID_CH_DATA_BASE | ((channel & 0x1FU) << 4) | (node & 0xFU);
}
static inline uint32_t can_ch_desc_id(uint32_t node)      { return CAN_ID_CH_DESC_BASE | (node & 0xFU); }
static inline bool     can_ch_is_data(uint32_t id)        { return (id & CAN_ID_CH_DATA_MASK) == CAN_ID_CH_DATA_BASE; }
static inline bool     can_ch_is_desc(uint32_t id)        { return (id & CAN_ID_CH_DESC_MASK) == CAN_ID_CH_DESC_BASE; }
static inline uint32_t can_ch_id_channel(uint32_t id)     { return (id >> 4) & 0x1FU; }
static inline uint32_t can_ch_id_node(uint32_t id)        { return id & 0xFU; }

uint32_t can_ch_type_size(uint32_t type);                           /* bytes, 0 = unknown type */

/* NULL = the description is fine, else what is wrong with it, in words (for a log). */
const char *can_ch_check(const struct can_ch_desc *d);

/* Description <-> byte string. encode: length, 0 = invalid. decode: false = bad version, CRC, contents or length. */
size_t can_ch_encode(const struct can_ch_desc *d, uint8_t out[CAN_CH_DESC_MAX]);
bool   can_ch_decode(struct can_ch_desc *d, const uint8_t *in, size_t len);

/* Piece k of an encoded description as a DESC frame. */
uint32_t can_ch_pieces(size_t len);
void     can_ch_make_piece(uint32_t channel, uint32_t k, const uint8_t *enc, size_t len, uint8_t frame[8]);

/*
 * Values <-> DATA frame, in single precision float (the node's CPU has no double hardware).
 * can_ch_pack: physical values; each integer field gets round(value / scale) (halves away from zero), limited to the
 *   range of its type; NaN becomes 0 in an integer. Float values are not exact above 2^24: use the raw functions for
 *   32 bit integers that must be exact.
 * can_ch_unpack: the physical value (raw * scale) as a float; NAN for a bad argument.
 * can_ch_pack_raw: raw field values, no scale, exact for every integer type (int64_t holds all of them); limited to
 *   the range of the type. A float field gets (float)raw.
 * can_ch_unpack_raw: the raw integer of a field, exact for every integer type, no scale. A float field gives the
 *   float truncated toward zero (NaN gives 0). A bad argument gives 0.
 */
void    can_ch_pack(const struct can_ch_desc *d, const float *values, uint8_t frame[8]);
void    can_ch_pack_raw(const struct can_ch_desc *d, const int64_t *raw, uint8_t frame[8]);
float   can_ch_unpack(const struct can_ch_desc *d, const uint8_t frame[8], uint32_t field);
int64_t can_ch_unpack_raw(const struct can_ch_desc *d, const uint8_t frame[8], uint32_t field);

#endif /* CAN_CHANNELS_H */
