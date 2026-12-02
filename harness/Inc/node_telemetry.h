/*
 * The GPS and IMU frames of the vehicle's CAN protocol (common/Inc/can_proto.h, types 1..9). Only for apps that
 * send them, like apps/telemetry_node: other apps use the channels of node_api.h (node_channel, node_send). Not part
 * of the beginner API.
 */
#ifndef NODE_TELEMETRY_H
#define NODE_TELEMETRY_H

#include <stdbool.h>
#include <stdint.h>
#include "can_proto.h"

/*
 * Send one 8-byte frame of type CAN_DATA_GPS_POS .. CAN_DATA_IMU_STAT (1..9), laid out as can_proto.h says. Any other
 * type gives false and a line in the log. The newest value of a type wins; a type goes out at most every 5 ms.
 * The node's heartbeat claims GPS (IMU) data only after you have sent a GPS (IMU) frame.
 */
bool node_telemetry_send(uint32_t type, const uint8_t data[8]);

#endif /* NODE_TELEMETRY_H */
