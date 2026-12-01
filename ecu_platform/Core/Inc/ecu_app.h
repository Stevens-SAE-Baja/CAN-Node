/*
 * Application hooks of the shared ECU platform (ecu_platform/). The platform owns the board bring-up, ThreadX
 * application define, Ethernet, HaLow radio, bridge and the minimal IP layer (netif.h); each firmware project
 * (vehicle_ecu, base_station) defines these three functions.
 */
#ifndef ECU_APP_H
#define ECU_APP_H

#include <stdint.h>

#define ECU_APP_UDP_PORT    4210U       /* UDP service port (ecu_app_service) */
#define ECU_APP_REPLY_MAX   1400U       /* largest reply payload ecu_app_service may produce */

/* Create the application's ThreadX threads. Called from tx_application_define after the platform threads (led, eth,
 * wifi, bridge) exist. */
void ecu_app_create(void);

/* UDP service: one request datagram payload (not NUL terminated) addressed to our IP, port ECU_APP_UDP_PORT. Write
 * the reply (ASCII JSON, no NUL needed) to out and return its length (<= size, <= ECU_APP_REPLY_MAX), or 0 to send
 * nothing. Runs in the bridge's local-input context (bridge local mutex held, eth or bridge thread): it must not
 * block for long and must not call mmwlan. */
uint32_t ecu_app_service(const uint8_t *req, uint32_t len, char *out, uint32_t size);

/* Every Ethernet frame that reaches the local stack, before the stack looks at it. Non-consuming: the stack still
 * handles the frame afterwards. Same context as ecu_app_service. */
void ecu_app_net_input(const uint8_t *frame, uint16_t len);

#endif /* ECU_APP_H */
