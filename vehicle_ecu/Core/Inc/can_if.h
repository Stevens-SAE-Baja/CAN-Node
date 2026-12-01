/*
 * Vehicle ECU FDCAN1 glue: HSE kernel clock, fixed classic CAN 500 kbit/s (CAN_PROTO_NOM_*). RX filters: the node data
 * IDs 0x200..0x2FF (ID 0x200, mask CAN_ID_DATA_MASK, common/Inc/can_proto.h "Node data") and the OTA relay replies
 * 0x680..0x68F (ID 0x680, mask 0x7F0). The ECU transmits only for the OTA relay (ota_relay.h) through can_if_tx().
 * RX is interrupt driven (FDCAN1_IT0; the RX FIFO0 has only 3 elements): the ISR copies frames into a ring, the "can"
 * ThreadX thread (1 ms poll) hands node data to the node table (nodes_rx), replies to the relay (ota_relay_on_frame)
 * and does bus-off recovery. CAN init failure is not fatal: init_result records it and the rest of the ECU keeps
 * running.
 */
#ifndef CAN_IF_H
#define CAN_IF_H

#include "main.h"
#include "can_proto.h"

#define CAN_STATUS_MAGIC  0xCA2E0003UL

/* init_result values */
#define CAN_INIT_OK            0U
#define CAN_INIT_ERR_CLOCK     1U   /* FDCAN kernel clock selection failed */
#define CAN_INIT_ERR_HAL       2U   /* HAL_FDCAN_Init failed */
#define CAN_INIT_ERR_FILTER    3U   /* HAL_FDCAN_ConfigFilter failed */
#define CAN_INIT_ERR_GLOBAL    4U   /* HAL_FDCAN_ConfigGlobalFilter failed */
#define CAN_INIT_ERR_START     5U   /* HAL_FDCAN_Start failed */
#define CAN_INIT_ERR_IT        6U   /* HAL_FDCAN_ActivateNotification failed */

#define CAN_NODE_ONLINE_MS     2500U

/* Diagnostics, readable over SWD (all fields uint32_t). */
struct can_status {
    uint32_t magic;
    uint32_t init_result;
    uint32_t rx_count;          /* frames received */
    uint32_t bus_off_count;
    uint32_t psr;               /* FDCAN1->PSR */
    uint32_t ecr;               /* FDCAN1->ECR (TEC bits 7:0, REC bits 14:8) */
    uint32_t fifo_lost;         /* RX FIFO0 message lost interrupts */
    uint32_t ring_drops;        /* ISR -> thread ring full, or oversize frame */
    uint32_t tx_count;          /* frames queued for transmission (OTA relay) */
    uint32_t tx_full;           /* can_if_tx refused: TX FIFO full or CAN not running */
};

extern volatile struct can_status g_can_status;

/* Queue one classic 8 byte frame (standard ID). Thread safe, thread context only. 0 = queued, -1 = TX FIFO full / CAN
 * not running. can_if_tx_abort() cancels what is still queued. */
int  can_if_tx(uint32_t id, const uint8_t d[8]);
void can_if_tx_abort(void);

/* Call from ecu_app_create(). */
void can_if_create(void);

#endif /* CAN_IF_H */
