/*
 * CAN OTA target glue (ota_port.c): the "ota" thread and the RX frame queue filled by the FDCAN RX interrupt.
 */
#ifndef OTA_PORT_H
#define OTA_PORT_H

#include <stdint.h>

/* Call from tx_application_define(). */
void ota_port_create(void);

/* FDCAN RX interrupt (can_if.c): one frame received on 0x600|node or 0x640|node (dlc in bytes). */
void ota_port_rx_isr(uint32_t id, uint32_t dlc, const uint8_t *d);

#endif /* OTA_PORT_H */
