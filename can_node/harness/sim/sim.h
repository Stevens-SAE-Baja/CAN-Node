/*
 * Hooks for fake inputs in the PC simulator ("./node sim"). Put the ones you need in apps/<your app>/sim_inputs.c.
 * This file is only built for the simulator, never into the firmware. Every hook has a default (shown below),
 * so define only what your app reads.
 *
 * "ms" is the simulated time since start. Time is virtual: the simulator runs as fast as it can.
 */
#ifndef SIM_H
#define SIM_H

#include "node_api.h"

/* Level of an input pin right now. Default: high if the pin has the pull-up on, else low. */
bool sim_pin(enum node_pin pin, uint32_t ms);

/* Pulse frequency in Hz on a pin counted with node_counter_begin(). Default: 0. */
float sim_pulse_hz(enum node_pin pin, uint32_t ms);

/* An I2C device. tx/ntx is what the app writes (may be empty), rx/nrx what it reads (may be empty; zeroed before
 * the call). Return true if the device at addr answers, false for a NACK. Default: false (nobody there). The register pointer of a
 * device is your state: a write of one byte followed by a read arrives as two calls. */
bool sim_i2c(uint8_t addr, const uint8_t *tx, size_t ntx, uint8_t *rx, size_t nrx);

/* An SPI chip behind chip-select pin cs: fill rx (always valid, len bytes) from tx. Return false if no chip. */
bool sim_spi(enum node_pin cs, const uint8_t *tx, uint8_t *rx, size_t len);

/* GPS and IMU readings. Return false for "no fix" / "not running". Defaults: a slow circle (5 m/s, 100 m radius),
 * no GPS fix during the first 2 s. */
bool sim_gps(uint32_t ms, struct node_gps *out);
bool sim_imu(uint32_t ms, struct node_imu *out);

/* Called once per simulated millisecond. Use it to script events, for example call sim_can_inject() at ms == 3000. */
void sim_every_ms(uint32_t ms);

/* Pretend another node sent this message. It is delivered to user_on_can() only if the app listens to it. */
void sim_can_inject(uint8_t from_node, uint8_t channel, const uint8_t data[8]);

/* The mode the app gave a pin with node_pin_mode() (NODE_INPUT until it does). */
enum node_pin_mode sim_pin_mode(enum node_pin pin);

#endif /* SIM_H */
