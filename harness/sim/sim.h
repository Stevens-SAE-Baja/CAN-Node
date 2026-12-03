/*
 * Hooks for fake inputs in the PC simulator ("./node sim"). Put the ones you need in apps/<your app>/sim_inputs.c.
 * This file is only built for the simulator, never into the firmware. Every hook has a default (shown below),
 * so define only what your app reads.
 *
 * "ms" is the simulated time since start. Time is virtual: the simulator runs as fast as it can.
 *
 * Your code (drivers and app) is the real code. Only the world around it is fake: pins, an I2C chip, an SPI chip,
 * a serial device. The ready drivers in drivers come with a model of their chip (sim_device.c, built into
 * the simulator when the app lists the driver in APP_DRIVERS). For I2C and the UART your hook is asked first and a
 * device model gets the call when it does not answer. A pin that a device model drives (the BNO086's INT) is the
 * device's, so sim_pin() is only asked for the other pins. Your sim_inputs.c and the driver models never collide.
 */
#ifndef SIM_H
#define SIM_H

#include "node_api.h"

/* Level of an input pin right now. Default: high if the pull-up is on, else low. */
bool sim_pin(enum node_pin pin, uint32_t ms);

/* Pulse frequency in Hz on a pin counted with node_counter_begin(). Default: 0. */
float sim_pulse_hz(enum node_pin pin, uint32_t ms);

/* An I2C device. tx/ntx is what the app writes (may be empty), rx/nrx what it reads (may be empty; zeroed before
 * the call). Return true if the device at addr answers, false for a NACK. Default: false (nobody there). The register
 * pointer of a device is your state: a write of one byte followed by a read arrives as two calls. */
bool sim_i2c(uint8_t addr, const uint8_t *tx, size_t ntx, uint8_t *rx, size_t nrx);

/* An SPI chip behind chip-select pin cs: fill rx (always valid, len bytes) from tx. Return false if no chip. */
bool sim_spi(enum node_pin cs, const uint8_t *tx, uint8_t *rx, size_t len);

/* A serial device. Called once per simulated ms, only after node_uart_begin(): write the bytes the device sends
 * now into out (at most max, which follows the baud rate, so the app sees a real data rate) and return how many.
 * Default: 0. sim_uart_tx() gets what the app sent, once node_uart_write() has finished. */
size_t sim_uart(uint32_t ms, uint8_t *out, size_t max);
void sim_uart_tx(const uint8_t *data, size_t len);

/* Called once per simulated millisecond. Use it to script events, for example call sim_can_inject() at ms == 3000. */
void sim_every_ms(uint32_t ms);

/* Pretend another node sent this message (channel 0..31). It is delivered to user_on_can() only if the app listens to it. */
void sim_can_inject(uint8_t from_node, uint8_t channel, const uint8_t data[8]);

/* The mode the app gave a pin with node_pin_mode() (NODE_INPUT until it does). */
enum node_pin_mode sim_pin_mode(enum node_pin pin);

/* What the app drives on a pin: true and the level if it is an output (node_pin_mode(pin, NODE_OUTPUT)), else false. */
bool sim_pin_output(enum node_pin pin, bool *level);

/*
 * A device model for a driver (drivers/<name>/sim_device.c). It registers itself before main() with
 * sim_device_add(), usually from a constructor function. Every member may be NULL.
 */
struct sim_device {
    const char *name;
    void   (*tick)(uint32_t ms);                                            /* once per ms, before anything else */
    bool   (*i2c)(uint8_t addr, const uint8_t *tx, size_t ntx, uint8_t *rx, size_t nrx);
    bool   (*pin_read)(enum node_pin pin, bool *level);                     /* true = the device drives this pin */
    void   (*pin_write)(enum node_pin pin, bool level);                     /* the app changed an output pin */
    size_t (*uart)(uint8_t *out, size_t max);                               /* bytes sent now, at most max */
    void   (*uart_tx)(const uint8_t *data, size_t len);                     /* what the app sent */
};

void sim_device_add(const struct sim_device *dev);

#endif /* SIM_H */
