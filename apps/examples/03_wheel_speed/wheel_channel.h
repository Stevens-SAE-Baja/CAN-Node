/*
 * The "wheel" channel of 03_wheel_speed, in one place. The app that sends it (03_wheel_speed, node 1) and an app that
 * listens to it (05_two_nodes) both include this file, so the two can never disagree about the fields.
 * enum values are the field numbers: node_send(WHEEL_CHANNEL, speed, pulses) sends them in this order, and
 * node_get(wheel_fields, WHEEL_FIELD_COUNT, msg->data, WHEEL_SPEED) reads one back.
 */
#ifndef WHEEL_CHANNEL_H
#define WHEEL_CHANNEL_H

#include "node_api.h"

enum { WHEEL_CHANNEL = 0 };                         /* the channel number on node 1 */
enum { WHEEL_SPEED, WHEEL_PULSES, WHEEL_FIELD_COUNT };

static const struct node_field wheel_fields[WHEEL_FIELD_COUNT] = {
    [WHEEL_SPEED]  = { "speed",  "km/h", NODE_F32, 0 },
    [WHEEL_PULSES] = { "pulses", "Hz",   NODE_F32, 0 },
};

#endif /* WHEEL_CHANNEL_H */
