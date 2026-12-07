/*
 * Hooks between the base firmware (Core/Src) and the app harness on the board (harness/Src/node_board.c, node_pins.c,
 * node_bus.c and node_fault.c). Apps do not include this.
 */
#ifndef NODE_BOARD_H
#define NODE_BOARD_H

#include <stdbool.h>
#include <stdint.h>
#include "node_api.h"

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

/* Time and thread helpers for node_pins.c and node_bus.c. */
void node_delay_cycles(uint32_t n);     /* busy wait on the cycle counter (started by node_app_create) */
uint32_t node_thread_slot(void);        /* 0 = the app thread (or any other), 1..NODE_TASKS_MAX = a task */

/* ---- node_pins.c: header J4 pins, pulse counter, SPI (PWM is node_pwm.c) ---- */

/* What a pin is used for. A pin has one use at a time; SPI, the counter and the UART take pins with node_pin_claim(). */
enum node_pin_use { PIN_FREE, PIN_GPIO, PIN_COUNTER, PIN_SPI, PIN_UART, PIN_PWM };
void node_pins_create(void);            /* node_app_create(): the SPI mutex */
/* true = the pin is now used for `use` (or was already). false = it is used otherwise; the log says by what. */
bool node_pin_claim(enum node_pin pin, enum node_pin_use use);
/* Give a pin claimed with node_pin_claim() back (node_pwm_begin() failed part way). Only if `use` holds it. */
void node_pin_release(enum node_pin pin, enum node_pin_use use);

/* ---- node_pwm.c: hardware PWM on the J4 pins (uses node_pin_claim) ---- */

/* node_pwm.c needs the pin name for its log lines. */
const char *node_pin_name(enum node_pin pin);

/* ---- node_bus.c: I2C and UART ---- */

void node_bus_create(void);             /* node_app_create(): the I2C and UART mutexes */

/* app_threadx.c: write the LED pin unless a fault pattern is blinking it (node_led() uses this). */
void led_app_write(bool on);

/* ---- can_if.c: frames to send and receive filters ---- */

bool can_if_listen_add(uint32_t id);                            /* an exact standard ID to receive; false = table full */

/* FDCAN RX FIFO1 interrupt: one frame matching a node_can_listen() filter (dlc in bytes). */
void node_board_can_rx_isr(uint32_t id, uint32_t dlc, const uint8_t *d);

#endif /* NODE_BOARD_H */
