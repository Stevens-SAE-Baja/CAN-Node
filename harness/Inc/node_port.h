/*
 * Harness internals: what node_common.c (shared by the board and the PC simulator) needs from each of them.
 * Apps do not include this.
 */
#ifndef NODE_PORT_H
#define NODE_PORT_H

#include <stdarg.h>
#include "node_api.h"
#include "can_channels.h"

/* Implemented in node_common.c. Formats like vsnprintf (always terminated, returns the stored length). No heap. */
size_t node_vformat(char *buf, size_t size, const char *fmt, va_list ap);

/* ---- App channels: the registry (node_common.c) ---- */

/* Bit c set = channel c is registered. Changes only by adding bits. */
uint32_t node_channels_registered(void);
/* Counts up with every new registration (the DESC sender starts its rounds again). */
uint32_t node_channels_generation(void);
/* A copy of the registered description of a channel: false = not registered. Callable from any thread. */
bool node_channel_desc(uint32_t channel, struct can_ch_desc *d);

/* ---- Implemented by the board (harness/Src) and by the simulator (harness/sim) ---- */

void node_port_log_line(const char *line, size_t len);      /* one line without the newline */

/* The latest value of a channel, to be sent when due (a newer one replaces one that has not gone out yet). */
void node_port_can_send(uint32_t channel, const uint8_t data[8]);
/* A channel was registered (the simulator prints a line; the board does nothing). */
void node_port_channel_added(uint32_t channel);
/* The GPS and IMU frames of telemetry_node. */
void node_port_telemetry_send(uint32_t type, const uint8_t data[8]);               /* type already checked, 1..9 */
/* true = p..p+len lies in flash or in static data (not on a stack): a table the node may keep a pointer to. */
bool node_port_is_static(const void *p, size_t len);
/* Short exclusive section (interrupts off on the board): registry changes. Never log inside. */
uint32_t node_port_lock(void);
void     node_port_unlock(uint32_t state);

/* ---- Which frame goes out next (node_sched.c, shared by the board's CAN thread, the simulator and the tests) ---- */

enum node_frame_kind { NODE_FRAME_TELEMETRY, NODE_FRAME_DATA, NODE_FRAME_DESC };

struct node_frame {
    enum node_frame_kind kind;
    uint32_t index;                     /* the type (CAN_DATA_*, 0..9) of a telemetry frame, else the channel */
    uint32_t id;
    uint8_t  data[8];
};

#define NODE_TELEMETRY_GAP_MS   5U      /* one frame per telemetry type (heartbeat included) at most this often */

/* The latest value for a telemetry type 0..9 or for a channel 0..31 (any thread). It goes out when due. */
void node_sched_put_telemetry(uint32_t type, const uint8_t data[8]);
void node_sched_put_channel(uint32_t channel, const uint8_t data[8]);

/*
 * The CAN thread calls this once per millisecond pass when the TX FIFO has room. true = send f. The order:
 *   1. telemetry (lowest type first), each type at most every NODE_TELEMETRY_GAP_MS;
 *   2. channel data: round robin over the due channels, so no channel starves; each at most every NODE_CAN_MIN_GAP_MS;
 *   3. only if nothing else is due: the next piece of a channel description (DESC), paced by the contract in
 *      can_channels.h: CAN_CH_DESC_FAST_MS until every channel went out twice since the last registration, then
 *      CAN_CH_DESC_SLOW_MS. A description never delays data.
 * Only one thread may call it.
 */
bool node_sched_next(uint32_t now_ms, struct node_frame *f);

#endif /* NODE_PORT_H */
