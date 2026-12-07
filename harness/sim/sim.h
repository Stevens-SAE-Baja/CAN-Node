/**
 * @file
 * Hooks and models for fake inputs in the PC simulator ("./node sim").
 *
 * Put the hooks you need in apps/<your app>/sim_inputs.c. This file is only built for the simulator, never into the
 * firmware. Every hook has a default (shown with it), so define only what your app reads.
 *
 * "ms" is the simulated time since start. Time is virtual: the simulator runs as fast as it can.
 *
 * Your code (drivers and app) is the real code. Only the world around it is fake: pins, an I2C chip, an SPI chip,
 * a serial device. The ready drivers in drivers come with a model of their chip (sim_device.c, built into
 * the simulator when the app lists the driver in APP_DRIVERS). For I2C and the UART your hook is asked first and a
 * device model gets the call when it does not answer. A pin that a device model drives (the BNO086's INT) is the
 * device's, so sim_pin() is only asked for the other pins. Your sim_inputs.c and the driver models never collide.
 *
 * Hooks run inside the simulator, in the thread that makes the call. They must not call functions that wait
 * (node_sleep_ms(), node_pin_wait(), node_uart_write()).
 */
#ifndef SIM_H
#define SIM_H

#include "node_api.h"

/**
 * @defgroup sim-hooks Simulator: fake inputs (apps/your_app/sim_inputs.c)
 * Functions you may define to feed the app with fake data, and functions you may call from them. Each hook has a
 * default, so define only what your app reads. The default tells you what the app sees when you define nothing.
 *
 * @code
 * #include "sim.h"
 *
 * bool sim_pin(enum node_pin pin, uint32_t ms)       // a button on PIN_CS2, pressed from 2 s to 3 s
 * {
 *     return !(pin == PIN_CS2 && ms >= 2000 && ms < 3000);
 * }
 *
 * float sim_pulse_hz(enum node_pin pin, uint32_t ms) // a wheel that speeds up: 1 Hz more every 100 ms
 * {
 *     return (float)(ms / 100);
 * }
 * @endcode
 * @{
 */

/**
 * Hook: the level of an input pin right now.
 *
 * It is asked each time the app reads the pin (node_pin_read(), node_pin_wait()), for pins that are inputs and not
 * driven by a device model. It is not asked for a pin the app set as output (the app reads its own level back).
 * Default: high if the pull-up is on (NODE_INPUT_PULLUP), else low.
 *
 * @param pin  The pin the app reads.
 * @param ms   Simulated time since start, in ms.
 * @return true = high, false = low.
 * @code
 * #include "sim.h"
 *
 * bool sim_pin(enum node_pin pin, uint32_t ms)
 * {
 *     if (pin == PIN_CS2) {
 *         return (ms / 500) % 2 == 0;        // toggles every 500 ms
 *     }
 *     return sim_pin_mode(pin) == NODE_INPUT_PULLUP;
 * }
 * @endcode
 * @see sim_pin_mode
 */
bool sim_pin(enum node_pin pin, uint32_t ms);

/**
 * Hook: pulse frequency in Hz on a pin counted with node_counter_begin().
 *
 * It is asked once per simulated ms for each pin that has a pulse counter. The simulator turns the frequency into
 * edges, and applies the `min_gap_us` of the counter. Default: 0 (no pulses).
 *
 * @param pin  The pin with the counter.
 * @param ms   Simulated time since start, in ms.
 * @return Pulses per second. 0 or less means none.
 * @code
 * #include "sim.h"
 *
 * float sim_pulse_hz(enum node_pin pin, uint32_t ms)
 * {
 *     return (pin == PIN_CS2 && ms > 1000) ? 120.0f : 0.0f;      // starts after 1 s
 * }
 * @endcode
 */
float sim_pulse_hz(enum node_pin pin, uint32_t ms);

/**
 * Hook: an I2C device.
 *
 * It is called for every I2C call of the app. `tx` and `ntx` are what the app writes (may be empty), `rx` and `nrx`
 * what it reads (may be empty; zeroed before the call). Which call gives what:
 * - node_i2c_write(): ntx = len, nrx = 0. With len 0 (a presence check) both are 0.
 * - node_i2c_write_reg(): ntx = 2 (register, value), nrx = 0.
 * - node_i2c_read(): ntx = 0, nrx = len.
 * - node_i2c_read_regs(): ntx = 1 (the register), nrx = len, in one call.
 *
 * The register pointer of a device is your state: a write of one byte followed by a read arrives as two calls.
 * Default: false (nobody there).
 *
 * @param addr  7-bit address the app talks to.
 * @param tx    What the app writes. Do not change it.
 * @param ntx   Number of bytes in `tx`.
 * @param[out] rx  Fill it with what the device sends.
 * @param nrx   Number of bytes the app wants in `rx`.
 * @return true if the device at `addr` answers, false for a NACK ("no answer", the app sees NODE_I2C_NO_ANSWER).
 * @code
 * #include "sim.h"
 *
 * bool sim_i2c(uint8_t addr, const uint8_t *tx, size_t ntx, uint8_t *rx, size_t nrx)
 * {
 *     if (addr != 0x48) {
 *         return false;
 *     }
 *     for (size_t i = 0; i < nrx; i++) {
 *         rx[i] = (uint8_t)(0x10 + i);       // a fake device that sends 0x10, 0x11, ...
 *     }
 *     return true;
 * }
 * @endcode
 */
bool sim_i2c(uint8_t addr, const uint8_t *tx, size_t ntx, uint8_t *rx, size_t nrx);

/**
 * Hook: an SPI chip behind chip-select pin `cs`.
 *
 * It is called for each node_spi_transfer() with at least 1 byte. Fill `rx` (always valid, `len` bytes) from `tx`
 * (`len` bytes; zeros if the app passed NULL). Default: false (no chip: the app reads 0xFF and the simulator says so
 * once).
 *
 * @param cs   The chip-select pin of the transfer.
 * @param tx   Bytes the app sends.
 * @param[out] rx  Bytes the chip sends back.
 * @param len  Number of bytes.
 * @return true if a chip answered, false if there is no chip.
 * @code
 * #include "sim.h"
 *
 * bool sim_spi(enum node_pin cs, const uint8_t *tx, uint8_t *rx, size_t len)
 * {
 *     if (cs != PIN_CS0) {
 *         return false;
 *     }
 *     for (size_t i = 0; i < len; i++) {
 *         rx[i] = (uint8_t)(tx[i] + 1);      // an echo chip that adds 1
 *     }
 *     return true;
 * }
 * @endcode
 */
bool sim_spi(enum node_pin cs, const uint8_t *tx, uint8_t *rx, size_t len);

/**
 * Hook: a serial device. What it sends to the app.
 *
 * It is called once per simulated ms. Write the bytes the device sends now into `out` (at most `max`, which follows
 * the baud rate, so the app sees a real data rate) and return how many. Bytes are only delivered after
 * node_uart_begin(). Default: 0. A device with nothing to say does not save the time for later.
 *
 * @param ms   Simulated time since start, in ms.
 * @param[out] out  Buffer for the bytes to send to the app.
 * @param max  Most bytes you may write now.
 * @return Number of bytes written, 0..max.
 * @code
 * #include "sim.h"
 * #include <string.h>
 *
 * size_t sim_uart(uint32_t ms, uint8_t *out, size_t max)
 * {
 *     static const char line[] = "$GPGGA,1\r\n";
 *     if (ms % 1000 != 0 || max < sizeof(line) - 1) {
 *         return 0;
 *     }
 *     memcpy(out, line, sizeof(line) - 1);   // one line per second
 *     return sizeof(line) - 1;
 * }
 * @endcode
 * @see sim_uart_tx
 */
size_t sim_uart(uint32_t ms, uint8_t *out, size_t max);

/**
 * Hook: what the app sent on the UART.
 *
 * It is called once node_uart_write() has finished (after the time the bytes need at the baud rate). Default: ignores
 * the bytes.
 *
 * @param data  The bytes the app sent.
 * @param len   Number of bytes.
 * @code
 * #include "sim.h"
 * #include <stdio.h>
 *
 * void sim_uart_tx(const uint8_t *data, size_t len)
 * {
 *     printf("app sent %u bytes\n", (unsigned)len);
 * }
 * @endcode
 * @see sim_uart
 */
void sim_uart_tx(const uint8_t *data, size_t len);

/**
 * Hook: called once per simulated millisecond.
 *
 * Use it to script events, for example call sim_can_inject() at ms == 3000. Default: does nothing.
 *
 * @param ms  Simulated time since start, in ms.
 * @code
 * #include "sim.h"
 *
 * void sim_every_ms(uint32_t ms)
 * {
 *     if (ms == 3000) {
 *         uint8_t data[8] = { 0x10, 0x27, 0, 0, 0, 0, 0, 0 };    // node 1, channel 0, value 10000
 *         sim_can_inject(1, 0, data);
 *     }
 * }
 * @endcode
 * @see sim_can_inject
 */
void sim_every_ms(uint32_t ms);

/**
 * Pretend another node sent this message.
 *
 * It is delivered to user_on_can() just before a following user_loop(), but only if the app listens to this node and
 * channel with node_can_listen(). If it does not, the message is ignored and the simulator says so once. When the
 * simulated receive queue is full (16 messages) the message is lost and the simulator reports it.
 *
 * @param from_node  Id of the pretended sender, 0..15.
 * @param channel    Channel, 0..31.
 * @param data       The 8 data bytes, packed as the sender would (see node_get()).
 * @code
 * #include "sim.h"
 *
 * void sim_every_ms(uint32_t ms)
 * {
 *     uint8_t data[8] = { 0 };
 *     if (ms % 100 == 0) {
 *         sim_can_inject(1, 0, data);        // node 1 sends channel 0 every 100 ms
 *     }
 * }
 * @endcode
 * @see node_can_listen, user_on_can
 */
void sim_can_inject(uint8_t from_node, uint8_t channel, const uint8_t data[8]);

/**
 * The mode the app gave a pin with node_pin_mode().
 *
 * @param pin  The pin.
 * @return The mode; NODE_INPUT until the app sets one.
 * @code
 * #include "sim.h"
 *
 * bool sim_pin(enum node_pin pin, uint32_t ms)
 * {
 *     return sim_pin_mode(pin) == NODE_INPUT_PULLUP;     // the default behavior
 * }
 * @endcode
 */
enum node_pin_mode sim_pin_mode(enum node_pin pin);

/**
 * What the app drives on a pin.
 *
 * @param pin         The pin.
 * @param[out] level  The level the app drives. Only written when the result is true.
 * @return true if the app set the pin as output (node_pin_mode(pin, NODE_OUTPUT)); false otherwise.
 * @code
 * #include "sim.h"
 *
 * void sim_every_ms(uint32_t ms)
 * {
 *     bool level;
 *     if (ms % 1000 == 0 && sim_pin_output(PIN_CS0, &level)) {
 *         node_log("relay is %s", level ? "on" : "off");
 *     }
 * }
 * @endcode
 */
bool sim_pin_output(enum node_pin pin, bool *level);

/**
 * Hook: a command from the vehicle, for this node.
 *
 * It is asked once per simulated loop (every APP_LOOP_MS), just before user_loop(). Return true and fill `cmd` to
 * deliver one command at that time: the app gets it in user_on_command() and node_command_age_ms() starts counting
 * from now. `cmd` is zeroed before the call. At most one command per loop. A channel above 15 is dropped and the
 * simulator says so. With --can-log the command is written as the frame the ECU would send (ID 0x300 | channel << 4 |
 * the node id). Default: none.
 *
 * If the app has no user_on_command(), the simulator says once that commands are ignored. Pack the data like a
 * channel (fields one after the other, little endian): for an F32 field, a memcpy of the float is enough.
 *
 * @param ms   Simulated time since start, in ms.
 * @param[out] cmd  The command to deliver: set `channel` and `data`.
 * @return true to deliver `cmd` now, false for no command in this loop.
 * @code
 * #include "sim.h"
 * #include <string.h>
 *
 * bool sim_command(uint32_t ms, struct node_command *cmd)
 * {
 *     static const float speed = 0.5f;
 *     if (ms < 1000 || ms % 100 != 0) {
 *         return false;                      // from 1 s on, one command every 100 ms
 *     }
 *     cmd->channel = 0;
 *     memcpy(cmd->data, &speed, sizeof(speed));  // one F32 field, little endian
 *     return true;
 * }
 * @endcode
 * @see user_on_command, node_command_age_ms
 */
bool sim_command(uint32_t ms, struct node_command *cmd);

/**
 * The duty the app has set on a PWM pin.
 *
 * Use it in sim_every_ms() or another hook to model what the PWM drives, for example a motor.
 *
 * @param pin  The pin.
 * @return The duty 0.0 .. 1.0 last given to node_pwm_write(); 0 until then, and 0 for a pin that is not PWM.
 * @code
 * #include "sim.h"
 *
 * void sim_every_ms(uint32_t ms)
 * {
 *     static float rpm;
 *     rpm += (3000.0f * sim_pwm_duty(PIN_CS0) - rpm) * 0.001f;     // a motor that follows the duty slowly
 * }
 * @endcode
 * @see node_pwm_write
 */
float sim_pwm_duty(enum node_pin pin);

/** @} */

/**
 * @defgroup sim-devices Simulator: device models for drivers
 * A model of a chip for a driver (drivers/<name>/sim_device.c). It registers itself before main() with
 * sim_device_add(), usually from a constructor function. For I2C and the UART the simulator asks your hooks first and
 * then the models; for pins a model that drives the pin wins. It can hold up to 8 models; more are silently
 * ignored. Write one when you write a driver that others will use. For one app, the hooks in sim_inputs.c are
 * simpler.
 *
 * @code
 * #include "sim.h"
 *
 * static bool my_i2c(uint8_t addr, const uint8_t *tx, size_t ntx, uint8_t *rx, size_t nrx)
 * {
 *     return addr == 0x29;                   // answers at 0x29, sends zeros
 * }
 *
 * static const struct sim_device my_dev = { .name = "my_sensor", .i2c = my_i2c };
 *
 * static void __attribute__((constructor)) my_register(void) { sim_device_add(&my_dev); }
 * @endcode
 * @{
 */

/**
 * A device model for a driver. Every member except `name` may be NULL.
 *
 * Each function hook has the same meaning as the hook of the same name above (sim_i2c(), sim_uart(), sim_uart_tx()).
 * Models are asked in the order they were added, after your hooks; the first one that answers wins. The model keeps
 * its own state (a register pointer, a buffer of bytes to send).
 */
struct sim_device {
    const char *name;           /**< Name of the model, for messages. */
    void   (*tick)(uint32_t ms);                                            /**< Once per simulated ms. */
    bool   (*i2c)(uint8_t addr, const uint8_t *tx, size_t ntx, uint8_t *rx, size_t nrx);   /**< As sim_i2c(). */
    bool   (*pin_read)(enum node_pin pin, bool *level);                     /**< true = the device drives this pin. */
    void   (*pin_write)(enum node_pin pin, bool level);                     /**< The app changed an output pin. */
    size_t (*uart)(uint8_t *out, size_t max);                               /**< Bytes sent now, at most max. */
    void   (*uart_tx)(const uint8_t *data, size_t len);                     /**< What the app sent. */
};

/**
 * Register a device model.
 *
 * Call it before main(), usually from a function with `__attribute__((constructor))`. The pointer is kept: the
 * struct must live forever (`static const`). At most 8 models; the rest are ignored.
 *
 * @param dev  The model.
 * @code
 * #include "sim.h"
 *
 * static const struct sim_device dev = { .name = "empty" };
 *
 * static void __attribute__((constructor)) reg(void) { sim_device_add(&dev); }
 * @endcode
 * @see sim_device
 */
void sim_device_add(const struct sim_device *dev);

/** @} */

#endif /* SIM_H */
