/*
 * CAN node FDCAN1 glue: frame TX (heartbeat, telemetry, app channels; common/Inc/can_proto.h and can_channels.h) at
 * the fixed 500 kbit/s classic timing. The node receives the OTA command / data IDs of its own node id (two hardware
 * filters, RX FIFO0 interrupt -> ota_port.c queue; see common/Inc/can_proto.h) and the up to 8 IDs the app asked
 * for with node_can_listen() (RX FIFO1 interrupt -> node_board.c). The "can" ThreadX thread (1 ms loop) queues one
 * due frame per pass as the 3 element TX FIFO has room, sends a heartbeat every CAN_DATA_HB_MS and recovers from
 * bus-off. Which frame is due is decided by harness/Src/node_sched.c; the app puts the values (the GPS and IMU
 * frames by apps/telemetry_node, which decides when they are due). See can_if.c.
 *
 * Node id (CAN_NODE_ID, CMake -DNODE_ID=0..15, default 0): low nibble of every data ID. All nodes are symmetric.
 * A full TX FIFO drops the frame (data_tx_fail).
 *
 * The status LED is owned by the led thread (app_threadx.c), which reads g_can_node.init_result.
 */
#ifndef CAN_IF_H
#define CAN_IF_H

#include "main.h"
#include "can_proto.h"

#define CAN_NODE_STATUS_MAGIC  0xCA2D0006UL

/* init_result values */
#define CAN_INIT_OK            0U
#define CAN_INIT_ERR_CLOCK     1U   /* FDCAN kernel clock selection failed */
#define CAN_INIT_ERR_HAL       2U   /* HAL_FDCAN_Init failed */
#define CAN_INIT_ERR_GLOBAL    3U   /* HAL_FDCAN_ConfigGlobalFilter failed */
#define CAN_INIT_ERR_START     4U   /* HAL_FDCAN_Start failed */
#define CAN_INIT_ERR_FILTER    5U   /* RX filter / RX notification setup failed */

/* Diagnostics, readable over SWD (all fields uint32_t). */
struct can_node_status {
    uint32_t magic;
    uint32_t init_result;       /* CAN_INIT_* (0 until the can thread has run; node_id is set once init succeeded) */
    uint32_t node_id;           /* CAN_NODE_ID */
    uint32_t data_tx;           /* heartbeat and telemetry frames queued */
    uint32_t data_tx_fail;      /* node data frames dropped (TX FIFO full / add failed) */
    uint32_t gps_groups;        /* GPS frame groups sent (one per GPS_STAT frame) */
    uint32_t hb_count;          /* heartbeat frames queued */
    uint32_t bus_off_count;
    uint32_t psr;               /* FDCAN1->PSR */
    uint32_t ecr;               /* FDCAN1->ECR (TEC bits 7:0, REC bits 14:8) */
    uint32_t imu_groups;        /* IMU sample frame groups sent (one per IMU_ACCEL frame) */
    uint32_t app_tx;            /* app channel DATA frames queued (node_send) */
    uint32_t desc_tx;           /* app channel DESC frames queued */
};

extern volatile struct can_node_status g_can_node;

/* Queue one 8 byte standard-ID frame (any thread); 0 = queued, -1 = TX FIFO full. Used for OTA replies. */
int can_if_send(uint32_t id, const uint8_t d[8]);
int can_if_tx_idle(void);       /* 1 if the TX FIFO is empty */
int can_if_healthy(void);       /* 1 if CAN initialised and not bus-off */

/* Call from tx_application_define(). */
void can_if_create(void);

#endif /* CAN_IF_H */
