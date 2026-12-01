/*
 * Ethernet glue: ETH MAC/DMA (RMII) + LAN8742A PHY, and the "eth" ThreadX thread that
 * brings the PHY up, tracks link state and feeds received frames to the bridge (bridge.h).
 */
#ifndef ETH_IF_H
#define ETH_IF_H

#include "main.h"

#define ETH_STATUS_MAGIC  0xE7400001UL

/* init_result values */
#define ETH_INIT_OK            0
#define ETH_INIT_ERR_HAL      (-1)   /* HAL_ETH_Init failed */
#define ETH_INIT_ERR_PHY      (-2)   /* lan8742_init failed; code in phy_result */

/* Diagnostics, readable over SWD (all fields uint32_t; negative codes appear as two's complement). */
struct eth_status {
    uint32_t magic;
    uint32_t init_result;
    uint32_t phy_result;
    uint32_t phy_id;
    uint32_t link_up;
    uint32_t speed_mbps;
    uint32_t full_duplex;
    uint32_t link_changes;
    uint32_t rx_frames;
    uint32_t rx_dropped;
    uint32_t tx_frames;
    uint32_t tx_errors;
    uint32_t arp_replies;
    uint32_t icmp_replies;
    uint32_t eth_errors;
    uint32_t last_dma_error;
    uint32_t mac_hi;            /* MAC bytes 0-1 */
    uint32_t mac_lo;            /* MAC bytes 2-5 */
};

extern ETH_HandleTypeDef heth;
extern volatile struct eth_status g_eth_status;

/* Call from tx_application_define(). */
void eth_if_create(void);

/* 6-byte locally administered MAC derived from the device UID. */
const uint8_t *eth_if_mac(void);

/* Send one frame (without FCS; padded and CRC'd by the MAC). 0 on success, -1 on error or link down. */
int eth_if_send(const uint8_t *frame, uint16_t len);

#endif /* ETH_IF_H */
