/*
 * CAN node app API: everything your app may call. Start with can_node/GUIDE.md.
 *
 * You write three functions in apps/<your app>/app.c; the base firmware calls them:
 *
 *     void user_setup(void);                             once at power-up
 *     void user_loop(void);                              again and again, every APP_LOOP_MS (app.cmake, default 10 ms)
 *     void user_on_can(const struct node_can_msg *msg);  optional: a message you asked for arrived
 *
 * All three run in one thread, one at a time, so your own variables need no locking. The base firmware (CAN, heartbeat,
 * firmware update, watchdog) runs at a higher priority: slow or stuck app code cannot stop it.
 * The firmware knows no sensors. It gives you buses and pins; sensor drivers are ordinary code that uses the calls
 * below. Ready-made ones are in can_node/drivers (list them in app.cmake: APP_DRIVERS), or write your own in your app.
 * Functions that can fail return bool: true = it worked. On false the reason is in the log.
 */
#ifndef NODE_API_H
#define NODE_API_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* ---- The functions you write ---- */

struct node_can_msg {
    uint8_t from_node;          /* id of the node that sent it, 0..15 */
    uint8_t channel;            /* its channel, 0..5 */
    uint8_t data[8];            /* read it with the node_get_*() functions below */
};

void user_setup(void);
void user_loop(void);
void user_on_can(const struct node_can_msg *msg);

/* ---- Time ---- */

uint32_t node_millis(void);             /* milliseconds since power-up (wraps after 49 days) */
void node_sleep_ms(uint32_t ms);        /* pause your app; the rest of the node keeps running */

/* ---- Log: printf for the node. Read it with "./node log" (board) or "./node sim" (PC) ---- */

/* Supports %d %i %u %x %X %c %s %f %% with width, precision, '0', '-' and the l modifier. Adds the newline for you.
 * Lines longer than 119 characters are cut. */
void node_log(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

/* ---- Status LED (D2) ---- */

void node_led(bool on);                 /* take over the LED and switch it */
void node_led_auto(void);               /* give it back to the base firmware ("running" pattern) */

/* ---- CAN: send to the bus ---- */

/*
 * Your app owns 6 channels (0..5). Each channel is one 8-byte CAN message with ID 0x200 | (10 + channel) << 4 | node id
 * (node 3, channel 0 = 0x2A3). Pick one layout per channel and write it down: the receiver must unpack the same one.
 *
 * Each channel sends at most once every NODE_CAN_MIN_GAP_MS. If you send faster, only the newest value goes out.
 */
#define NODE_CAN_CHANNELS      6U
#define NODE_CAN_MIN_GAP_MS    10U

bool node_can_send_f32(uint32_t channel, float a, float b);                             /* 2 floats */
bool node_can_send_i32(uint32_t channel, int32_t a, int32_t b);                         /* 2 x 32-bit integers */
bool node_can_send_i16(uint32_t channel, int16_t a, int16_t b, int16_t c, int16_t d);   /* 4 x 16-bit integers */
bool node_can_send_bytes(uint32_t channel, const void *data, size_t len);               /* 0..8 bytes, rest is 0 */

/* ---- CAN: receive from other nodes ---- */

/* Ask for one channel of another node; user_on_can() is then called for each message. At most NODE_CAN_LISTEN_MAX. */
#define NODE_CAN_LISTEN_MAX    8U
bool node_can_listen(uint32_t from_node, uint32_t channel);

/* Unpack msg->data. index counts values, not bytes: f32 and i32 have 0..1, i16 has 0..3. A bad index gives 0. */
float   node_get_f32(const uint8_t data[8], uint32_t index);
int32_t node_get_i32(const uint8_t data[8], uint32_t index);
int16_t node_get_i16(const uint8_t data[8], uint32_t index);

uint32_t node_id(void);                 /* this node's id (APP_NODE_ID in app.cmake) */

/* ---- Pins on header J4 (3.3 V logic, never connect 5 V or 12 V to them) ---- */

/*
 * Every pin is free until something claims it: node_pin_mode(), a counter, SPI (SCK, MISO, MOSI + chip select) or the
 * UART (CS0, CS1). Claiming a pin that is in use for something else fails and says so in the log.
 * There is no analog input on the headers: use an I2C or SPI ADC.
 */
enum node_pin {
    PIN_SCK,                            /* J4 pin 4, PB3 */
    PIN_MISO,                           /* J4 pin 5, PB4 */
    PIN_MOSI,                           /* J4 pin 6, PB5 */
    PIN_CS0,                            /* J4 pin 7, PB6, UART TX */
    PIN_CS1,                            /* J4 pin 8, PB7, UART RX */
    PIN_CS2,                            /* J4 pin 9, PB8 */
    NODE_PIN_COUNT
};

enum node_pin_mode { NODE_INPUT, NODE_INPUT_PULLUP, NODE_INPUT_PULLDOWN, NODE_OUTPUT };

bool node_pin_mode(enum node_pin pin, enum node_pin_mode mode);
void node_pin_write(enum node_pin pin, bool high);
bool node_pin_read(enum node_pin pin);
/* Sleep until the pin has this level. false = it did not within timeout_ms. Checks once per ms. */
bool node_pin_wait(enum node_pin pin, bool high, uint32_t timeout_ms);

/* ---- Pulse counter: wheel speed, engine rpm, flow meters ---- */

/*
 * Counts falling edges on a pin in the background (the pull-up is on, so an open-collector hall sensor works directly).
 * Edges closer together than min_gap_us are ignored: use about 100 for a hall sensor, 5000 for a switch that bounces.
 */
bool     node_counter_begin(enum node_pin pin, uint32_t min_gap_us);
uint32_t node_counter_read(enum node_pin pin);      /* pulses since node_counter_begin() */
float    node_counter_hz(enum node_pin pin);        /* pulses per second now; 0 after 2 s without a pulse */

/* ---- I2C on header J5 (pull-ups are on the board). addr is the 7-bit address ---- */

/*
 * hz is 100000 or 400000 (all devices on the bus share it). Calling it again resets the bus: stuck clock or data lines
 * are released first. Each transfer may take up to 150 ms if the device holds the clock. After a bus error the
 * firmware resets the bus by itself; the failed transfer returns false and is not repeated.
 */
bool node_i2c_begin(uint32_t hz);
bool node_i2c_write(uint8_t addr, const uint8_t *data, size_t len);
bool node_i2c_read(uint8_t addr, uint8_t *data, size_t len);
bool node_i2c_write_reg(uint8_t addr, uint8_t reg, uint8_t value);
bool node_i2c_read_regs(uint8_t addr, uint8_t first_reg, uint8_t *data, size_t len);

/* Why the last I2C call failed. Ask right after the call. */
enum node_i2c_error { NODE_I2C_OK, NODE_I2C_NO_ANSWER, NODE_I2C_BUS_ERROR };
enum node_i2c_error node_i2c_last_error(void);
/* Some devices refuse to answer while busy. A driver that expects this can switch the "no answer" log lines off. */
void node_i2c_log_errors(bool on);

/* ---- SPI on header J4: SCK, MISO, MOSI and one chip-select pin per device. MSB first ---- */

/* Once per device. hz: 10000..1000000 (the clock never runs faster than this). mode: 0..3 (CPOL << 1 | CPHA). */
bool node_spi_begin(enum node_pin cs, uint32_t hz, uint32_t mode);
/* Send len bytes from tx while reading len bytes into rx. tx may be NULL (sends 0), rx may be NULL (ignored). */
bool node_spi_transfer(enum node_pin cs, const uint8_t *tx, uint8_t *rx, size_t len);

/* ---- UART (serial) on header J4: PIN_CS0 = TX (to the device's RX), PIN_CS1 = RX. 8N1 ---- */

bool   node_uart_begin(uint32_t baud);                  /* 1200..921600 */
bool   node_uart_write(const void *data, size_t len);   /* returns when everything is sent */
size_t node_uart_read(void *data, size_t max);          /* what has arrived (0..max bytes), never waits */
uint32_t node_uart_errors(void);                        /* bytes lost or damaged so far; 512 are buffered for you */

/* ---- Background tasks, for code that has to wait a lot (a slow sensor). Most apps need none ---- */

/*
 * entry() runs next to user_loop(), which always goes first. It may loop forever but has to call node_sleep_ms() or
 * node_pin_wait() regularly. At most NODE_TASKS_MAX tasks with a 2 KB stack each. Call it from user_setup().
 * Variables that a task shares with user_loop() can change halfway through your reading them: copy them between
 * node_lock() and node_unlock(), in both places. Keep that short, never sleep in between.
 */
#define NODE_TASKS_MAX         2U
bool node_task_start(const char *name, void (*entry)(void));
void node_lock(void);
void node_unlock(void);

#endif /* NODE_API_H */
