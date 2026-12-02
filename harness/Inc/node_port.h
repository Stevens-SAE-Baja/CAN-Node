/*
 * Harness internals: what node_common.c (shared by the board and the PC simulator) needs from each of them.
 * Apps do not include this.
 */
#ifndef NODE_PORT_H
#define NODE_PORT_H

#include <stdarg.h>
#include "node_api.h"

/* Implemented in node_common.c. Formats like vsnprintf (always terminated, returns the stored length). No heap. */
size_t node_vformat(char *buf, size_t size, const char *fmt, va_list ap);

/* Implemented by the board (harness/Src) and by the simulator (harness/sim). */
void node_port_log_line(const char *line, size_t len);      /* one line without the newline */

/* Layout of the message, for the simulator's printout: 'f' f32, 'i' i32, 'h' i16, 'b' bytes. */
void node_port_can_send(uint32_t channel, const uint8_t data[8], char layout);     /* channel already checked */
void node_port_telemetry_send(uint32_t type, const uint8_t data[8]);               /* type already checked, 1..9 */

#endif /* NODE_PORT_H */
