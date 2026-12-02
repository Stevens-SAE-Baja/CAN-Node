/*
 * Hooks between the base firmware (Core/Src) and the app harness on the board (harness/Src/node_board.c and
 * node_fault.c). Apps do not include this.
 */
#ifndef NODE_BOARD_H
#define NODE_BOARD_H

#include <stdbool.h>
#include <stdint.h>

/* ---- node_fault.c: crash bookkeeping ---- */

/* Fault kinds the handlers in stm32h5xx_it.c pass to node_fault_entry (plain numbers: used in an asm string). */
#define NODE_FAULT_HARD     2
#define NODE_FAULT_MEM      3
#define NODE_FAULT_BUS      4
#define NODE_FAULT_USAGE    5
#define NODE_FAULT_NMI      6

/* main(), right after ota_boot_check(): classify the last reset, update the crash count, clear the reset flags. */
void node_fault_boot(void);
/* App thread, first thing: log the last crash and, in safe mode, say so. */
void node_fault_log_last(void);
bool node_fault_safe_mode(void);        /* too many crashes in a row: the app must not run */
void node_fault_tick(void);             /* led thread, every poll: keeps the uptime that survives a reset */
void node_fault_register(void);         /* tx_application_define(): ThreadX stack overflow hook */

/* ---- node_board.c: app thread and status LED ---- */

void node_app_create(void);             /* tx_application_define(): the app thread (after the base threads) */
bool node_app_stuck(void);              /* the app has been inside user code for more than 2 s */
bool node_led_owned(bool *on);          /* the app has taken the LED; *on = the state it wants */

/* app_threadx.c: write the LED pin unless a fault pattern is blinking it (node_led() uses this). */
void led_app_write(bool on);

/* ---- can_if.c: frames to send and receive filters ---- */

/* The latest value for a CAN_DATA_* type (1..9 telemetry, 0xA..0xF app channels), sent when due. */
void can_if_put(uint32_t type, const uint8_t data[8]);
bool can_if_listen_add(uint32_t id);                            /* an exact standard ID to receive; false = table full */

/* FDCAN RX FIFO1 interrupt: one frame matching a node_can_listen() filter (dlc in bytes). */
void node_board_can_rx_isr(uint32_t id, uint32_t dlc, const uint8_t *d);

#endif /* NODE_BOARD_H */
