/*
 * CAN node app API: everything your app may call. Start with can_node/GUIDE.md.
 *
 * You write three functions in apps/<your app>/app.c; the base firmware calls them:
 *
 *     void user_setup(void);                             once at power-up
 *     void user_loop(void);                              again and again, every APP_LOOP_MS (app.cmake, default 10 ms)
 *     void user_on_can(const struct node_can_msg *msg);  optional: a message you asked for arrived
 *
 * All three run in one thread, one at a time, so your own variables need no locking. The base firmware (heartbeat,
 * GPS, IMU, firmware update, watchdog) runs at a higher priority: slow or stuck app code cannot stop it.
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
void node_led_auto(void);               /* give it back to the base firmware (GPS fix pattern) */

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
 * The GPS and IMU drivers use some of these pins. PIN_SCK and PIN_CS2 are always free. Switch a driver off in
 * app.cmake to get its pins. There is no analog input on the headers: use an I2C or SPI ADC.
 */
enum node_pin {
    PIN_SCK,                            /* J4 pin 4, PB3: always free */
    PIN_MISO,                           /* J4 pin 5, PB4: free if APP_USE_IMU is OFF */
    PIN_MOSI,                           /* J4 pin 6, PB5: free if APP_USE_IMU is OFF */
    PIN_CS0,                            /* J4 pin 7, PB6: free if APP_USE_GPS is OFF */
    PIN_CS1,                            /* J4 pin 8, PB7: free if APP_USE_GPS is OFF */
    PIN_CS2,                            /* J4 pin 9, PB8: always free */
    NODE_PIN_COUNT
};

enum node_pin_mode { NODE_INPUT, NODE_INPUT_PULLUP, NODE_INPUT_PULLDOWN, NODE_OUTPUT };

bool node_pin_mode(enum node_pin pin, enum node_pin_mode mode);
void node_pin_write(enum node_pin pin, bool high);
bool node_pin_read(enum node_pin pin);

/* ---- Pulse counter: wheel speed, engine rpm, flow meters ---- */

/*
 * Counts falling edges on a pin in the background (the pull-up is on, so an open-collector hall sensor works directly).
 * Edges closer together than min_gap_us are ignored: use about 100 for a hall sensor, 5000 for a switch that bounces.
 */
bool     node_counter_begin(enum node_pin pin, uint32_t min_gap_us);
uint32_t node_counter_read(enum node_pin pin);      /* pulses since node_counter_begin() */
float    node_counter_hz(enum node_pin pin);        /* pulses per second now; 0 after 2 s without a pulse */

/* ---- I2C on header J5 (needs APP_USE_IMU OFF, the IMU driver owns the bus). addr is the 7-bit address ---- */

bool node_i2c_begin(void);                                                              /* 100 kHz */
bool node_i2c_write(uint8_t addr, const uint8_t *data, size_t len);
bool node_i2c_read(uint8_t addr, uint8_t *data, size_t len);
bool node_i2c_write_reg(uint8_t addr, uint8_t reg, uint8_t value);
bool node_i2c_read_regs(uint8_t addr, uint8_t first_reg, uint8_t *data, size_t len);

/* ---- SPI on header J4: SCK, MISO, MOSI (needs APP_USE_IMU OFF). Mode 0, MSB first, below 500 kHz ---- */

bool node_spi_begin(enum node_pin cs);              /* once per chip; cs is its chip-select pin */
/* Send len bytes from tx while reading len bytes into rx. tx may be NULL (sends 0), rx may be NULL (ignored). */
bool node_spi_transfer(enum node_pin cs, const uint8_t *tx, uint8_t *rx, size_t len);

/* ---- Data from the base drivers ---- */

struct node_gps {
    double   lat_deg;                   /* north positive */
    double   lon_deg;                   /* east positive */
    float    altitude_m;
    float    speed_mps;
    float    course_deg;                /* 0 = north, 90 = east */
    uint32_t satellites;
};

struct node_imu {
    float accel[3];                     /* x, y, z in m/s^2, gravity included */
    float linear_accel[3];              /* x, y, z in m/s^2, gravity removed */
    float gyro[3];                      /* x, y, z in degrees per second */
};

bool node_gps_read(struct node_gps *out);           /* false = no fix right now (or APP_USE_GPS is OFF) */
bool node_imu_read(struct node_imu *out);           /* false = IMU not running (or APP_USE_IMU is OFF) */

#endif /* NODE_API_H */
