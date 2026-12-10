/**
 * @file
 * CAN node app API: everything your app may call.
 *
 * You write three functions in apps/<your app>/app.c; the base firmware calls them:
 *
 *     void user_setup(void);                             once at power-up
 *     void user_loop(void);                              again and again, every APP_LOOP_MS (app.cmake, default 10 ms)
 *     void user_on_can(const struct node_can_msg *msg);  optional: a message you asked for arrived
 *     void user_on_command(const struct node_command *cmd);  optional: the vehicle sent this node a command
 *
 * All of them run in one thread, one at a time, so your own variables need no locking. The base firmware (CAN,
 * heartbeat, firmware update, watchdog) runs at a higher priority: slow or stuck app code cannot stop it.
 * The firmware knows no sensors. It gives you buses and pins; sensor drivers are ordinary code that uses the calls
 * below. Ready-made ones are in drivers (list them in app.cmake: APP_DRIVERS), or write your own in your app.
 *
 * Functions that can fail return bool: true = it worked. On false the reason is in the log. Read the log with
 * `./node log` (board) or `./node sim` (PC). Every function below works the same on the board and in the PC
 * simulator, except where a note says otherwise.
 *
 * Build this reference as one searchable page with `./node docs`. Start with GUIDE.md.
 */
#ifndef NODE_API_H
#define NODE_API_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/**
 * @defgroup app Functions you write
 * The base firmware calls these functions. Only user_setup() and user_loop() are needed.
 *
 * - user_setup() runs once, right after power-up. Register channels and start buses and drivers here.
 * - user_loop() runs every APP_LOOP_MS (set in app.cmake: 1..1000 ms, default 10 ms). Read sensors and send here.
 * - user_on_can() runs for each received message, just before user_loop(). It is only called for channels you asked
 *   for with node_can_listen().
 * - user_on_command() runs for each command the vehicle sends to this node (see node_command_age_ms()), also just
 *   before user_loop().
 *
 * Do not loop forever and do not wait for long in any of them. A function that runs for more than 2 s without calling
 * node_sleep_ms() or node_pin_wait() counts as stuck: the LED shows three short blinks and the log says
 * "app stuck". The base firmware keeps running. The app thread has a 3 KB stack, so keep big arrays out of local
 * variables (make them static).
 *
 * If the app crashes 3 times in a row, the base firmware switches it off ("safe mode", see the log). Flash a fixed
 * app, or press reset to try again.
 *
 * @code
 * static const struct node_field fields[] = { { "speed", "km/h", NODE_I16, 0.01f } };
 *
 * void user_setup(void) { node_channel(0, "wheel", fields, 1); }
 * void user_loop(void)  { node_send(0, 12.5f); }
 * @endcode
 * @{
 */

/**
 * One received CAN message, given to user_on_can().
 *
 * The data is valid only during the call. Copy it if you need it later. Decode it with node_get() or node_get_f32()
 * and friends.
 */
struct node_can_msg {
    uint8_t from_node;          /**< Id of the node that sent it, 0..15. */
    uint8_t channel;            /**< Its channel, 0..31. */
    uint8_t data[8];            /**< The 8 data bytes. Read them with node_get(), node_get_f32() and friends. */
};

/**
 * One command from the vehicle, given to user_on_command().
 *
 * The data is valid only during the call. Copy it if you need it later. Decode it with node_get() and a field table,
 * the same way as a received channel message.
 */
struct node_command {
    uint8_t channel;            /**< The command channel, 0..15 (NODE_COMMAND_CH_MAX). */
    uint8_t data[8];            /**< The 8 data bytes. Read them with node_get(), node_get_f32() and friends. */
};

/**
 * Your start-up function, called once at power-up.
 *
 * It runs to its end before the first user_loop(). Do the one-time work here: node_channel(), node_can_listen(),
 * node_i2c_begin(), node_spi_begin(), node_uart_begin(), node_counter_begin(), node_pin_mode(), node_task_start(),
 * driver begin functions. It may call node_sleep_ms() (for a sensor that needs time to start).
 * A failed call here is logged, and the app keeps running, so check the log after flashing.
 *
 * @note Return within 2 s of running code (sleeping does not count). A function that is stuck longer is reported
 *       as "app stuck" and the LED blinks.
 * @code
 * void user_setup(void)
 * {
 *     node_i2c_begin(400000);
 *     node_pin_mode(PIN_CS2, NODE_OUTPUT);
 *     node_log("setup done");
 * }
 * @endcode
 * @see user_loop, user_on_can
 */
void user_setup(void);

/**
 * Your main function, called again and again every APP_LOOP_MS.
 *
 * APP_LOOP_MS is set in apps/<your app>/app.cmake (1..1000 ms, default 10 ms). Read inputs, think, send. Return as
 * soon as you are done. Do not write `while (1)` in it: the next call is made by the base firmware. State that has
 * to survive from one call to the next goes in `static` variables.
 *
 * The calls are on a fixed schedule. A call that takes longer than APP_LOOP_MS (for example because it sleeps or
 * waits for a slow sensor) makes the loop late, and a late loop does not catch up: the missed calls are not made up
 * for later. Received messages (user_on_can()) are delivered just before each call.
 *
 * @note Use node_millis() for timing in slower steps (see the example), not a counter of calls: a call may be late.
 * @note After a late call the board waits one full period before the next call. The PC simulator starts the next
 *       call at once.
 * @code
 * void user_loop(void)
 * {
 *     static uint32_t last;
 *     if (node_millis() - last >= 500) {     // once every 500 ms
 *         last += 500;
 *         node_log("alive");
 *     }
 * }
 * @endcode
 * @see user_setup, user_on_can, node_millis
 */
void user_loop(void);

/**
 * Optional: called for each message of a channel you asked for with node_can_listen().
 *
 * Do not call it yourself. You only write it. If you do not write it, messages are ignored.
 *
 * The calls happen in the app thread, right before user_loop(), once per loop period, one call per waiting message,
 * oldest first. So between two user_loop() calls the messages wait, and they are not delivered while your code
 * sleeps inside user_loop(). Up to 15 messages can wait (a ring of 16 slots, one is always empty). When more arrive
 * before the next delivery, the newest ones are lost and the log says "CAN receive queue full: N messages lost"
 * (at most once per second). A late loop does not catch up: there is no extra delivery.
 *
 * Because it runs in the same thread as user_loop(), it can use your variables without locking and may call any
 * function of this API. Keep it short: user_loop() starts only after all waiting messages are handled.
 *
 * @param msg  The message: sender node, channel and the 8 data bytes. Valid only during this call.
 * @code
 * static float other_speed;
 * static const struct node_field wheel[] = { { "speed", "km/h", NODE_I16, 0.01f } };
 *
 * void user_on_can(const struct node_can_msg *msg)
 * {
 *     if (msg->from_node == 1 && msg->channel == 0) {
 *         other_speed = node_get(wheel, 1, msg->data, 0);
 *     }
 * }
 * @endcode
 * @see node_can_listen, node_get, node_get_f32
 */
void user_on_can(const struct node_can_msg *msg);

/**
 * Optional: called for each command the vehicle sends to this node.
 *
 * Do not call it yourself. You only write it. When you write it, the node tells the vehicle (heartbeat capability
 * bit) that it takes commands. If you do not write it, commands are ignored.
 *
 * A command is 8 data bytes on one of 16 command channels (0..15). The sender packs the bytes like a channel: the
 * fields one after the other, little endian, unused bytes 0. So decode them with node_get() and a field table, and
 * put that table in a header that the sender can include too. The vehicle ECU sends raw bytes (its `cmd` service takes
 * 16 hex digits), so with a hand-made command you must pack the bytes yourself.
 *
 * Commands are not acknowledged and not repeated. A command that must hold (a motor speed) is sent again and again
 * by the sender, and your app treats a command that stops coming as "stop": check node_command_age_ms() in
 * user_loop() (the deadman pattern, see the example).
 *
 * The calls happen in the app thread, right before user_loop(), once per loop period, one call per waiting command,
 * oldest first (after the user_on_can() calls). Up to 7 commands can wait; when more arrive before the next
 * delivery the newest ones are lost and the log says "CAN command queue full: N commands lost" (at most once per
 * second). Like user_on_can(), it can use your variables without locking and may call any function of this API. Keep
 * it short.
 *
 * @param cmd  The command: its channel and the 8 data bytes. Valid only during this call.
 * @code
 * static float speed;
 * static const struct node_field motor_cmd[] = { { "speed", "", NODE_F32, 1.0f } };
 *
 * void user_on_command(const struct node_command *cmd)
 * {
 *     if (cmd->channel == 0) {
 *         speed = node_get(motor_cmd, 1, cmd->data, 0);
 *     }
 * }
 *
 * void user_loop(void)
 * {
 *     if (node_command_age_ms(0) > 500) {      // the vehicle went quiet: stop
 *         speed = 0.0f;
 *     }
 * }
 * @endcode
 * @see node_command_age_ms, node_get, user_on_can
 */
void user_on_command(const struct node_command *cmd);

/** @} */

/**
 * @defgroup time Time
 * Clock and delays. The clock ticks in milliseconds and counts from power-up (in the simulator: from the start of
 * the simulation, as virtual time).
 * @{
 */

/**
 * Milliseconds since power-up.
 *
 * The 32 bit value wraps to 0 after about 49 days (2^32 ms). A plain comparison like `now > last + period` breaks at
 * the wrap. The unsigned subtraction in the example always works, also across the wrap, for any period shorter than
 * 49 days. Callable from anywhere, never blocks.
 *
 * @return Milliseconds since power-up.
 * @code
 * static uint32_t last;
 * if (node_millis() - last >= 250) {         // wrap-safe: unsigned subtraction
 *     last = node_millis();
 *     node_log("250 ms passed");
 * }
 * @endcode
 * @see node_sleep_ms
 */
uint32_t node_millis(void);

/**
 * Pause your code for a number of milliseconds; the rest of the node keeps running.
 *
 * It blocks for `ms` (the resolution is 1 ms). While you sleep, the
 * base firmware, the CAN traffic and your background tasks keep running, and the 2 s "app stuck" timer is paused.
 * In the app thread, messages for user_on_can() are not delivered while you sleep. `node_sleep_ms(0)` does not
 * sleep: it only lets other threads of the same priority run first (it comes back at once if there are none).
 *
 * Do not sleep while you hold node_lock(). Use it for short waits (a sensor that needs 20 ms to convert). For a
 * periodic job, do not sleep in user_loop(): use the timing idiom of node_millis().
 *
 * @param ms  Time to wait in milliseconds. 0 means yield only.
 * @code
 * node_pin_write(PIN_CS2, true);
 * node_sleep_ms(20);                  // the sensor needs 20 ms after power on
 * @endcode
 * @see node_millis, node_pin_wait
 */
void node_sleep_ms(uint32_t ms);

/** @} */

/**
 * @defgroup log Log
 * printf for the node. Read the log with `./node log` (board) or `./node sim` (PC). Each line gets a newline. Use it
 * to see what your app does. The log on the board is a ring that overwrites its oldest lines, so do not write a line
 * on every call of a fast loop.
 * @{
 */

/**
 * Write one formatted line to the log.
 *
 * Like printf, but a smaller set. Supported conversions, exactly:
 * - `%d` `%i` (int), `%u` (unsigned), `%x` `%X` (unsigned, hex), `%c` (char), `%s` (string, NULL prints "(null)"),
 *   `%f` (a float, 6 digits unless you give a precision; at most 9), `%%`.
 * - A width (`%5d`), a precision (`%.2f`, `%.3s`), the flags `0` and `-`, and the modifier `l` (`%ld`, `%lu`, `%lx`
 *   for long).
 *
 * `%f` works in single precision, like every number on this node: about 7 significant digits, so `%.2f` of 1234567.0f
 * shows 1234567.00 and the digits after the 7th are noise. C passes a float to "..." as a double; the node converts it
 * back to a float at once. There is no double math anywhere (see "float, not double" in GUIDE.md).
 *
 * Not supported: `%lld` `%llu` (no 64 bit numbers), `%e` `%g`, `%p`, `%z`, `%h`, and the flags `+`, space and `#`.
 * An unsupported conversion is printed as the text you wrote, and the argument is not used up.
 *
 * The line is cut at 119 characters. It may be called from any thread. It takes a moment (the line is built and
 * copied) but does not wait for anyone.
 *
 * Careful with `uint32_t` and `int32_t`: on the ARM compiler of the board `uint32_t` is `unsigned long`, on the PC
 * (simulator) it is `unsigned int`. `%u` or `%lu` fits only one of them and the compiler warns on the other. The
 * portable way is to cast to `(unsigned)` (or `(int)`) and use `%u` (or `%d`), as in the example. `size_t` is the same
 * problem: cast it too.
 *
 * @param fmt  Format string, with the conversions above.
 * @param ...  The values for the conversions, in the same order.
 * @code
 * uint32_t t = node_millis();
 * float volts = 3.3f;
 * node_log("t=%u ms, %.2f V, id 0x%02x", (unsigned)t, (double)volts, (unsigned)node_id());
 * @endcode
 */
void node_log(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

/** @} */

/**
 * @defgroup led Status LED (D2)
 * The LED D2 on the node. By default the base firmware owns it and shows its state ("running" pattern; a blink pattern
 * when something is wrong). Take it over with node_led() when you want to show something. While a fault
 * pattern is blinking (the app is stuck, the CAN bus did not start) the fault wins and your setting is applied again
 * when the fault is gone.
 * @{
 */

/**
 * Take over the LED and switch it on or off.
 *
 * It stays as you set it until you call it again or node_led_auto(). Callable from any thread; does not block.
 *
 * @param on  true = LED on, false = off.
 * @code
 * node_led(node_pin_read(PIN_CS2));      // LED shows the input
 * @endcode
 * @see node_led_auto
 */
void node_led(bool on);

/** Give the LED back to the base firmware (it shows the "running" pattern again). */
void node_led_auto(void);

/** @} */

/**
 * @defgroup can-send CAN: sending channels
 * A channel is one named group of 1 to 8 values (fields) that you send together, for example "wheel" with the fields
 * speed (km/h) and pulses (Hz). You describe it once with node_channel(), then send values with node_send(). The
 * vehicle ECU learns the description from the bus by itself: the channel shows up in the dashboard's Sensors view and
 * is recorded on the SD card, without any change anywhere else. Read GUIDE.md, "Channels".
 *
 * Rules, all checked: channel number 0..31 (unique on your node), channel name 1..15 characters and field name 1..11
 * characters (unique), unit 0..7 characters, printable ASCII without " and \. All fields of a channel together fit in
 * 8 bytes. A mistake is refused (false) and the reason is in the log.
 *
 * The field table and every string in it (the channel name, field names and units) are NOT copied: the node keeps the
 * pointers. So the table must be "static const" and the names string literals. A table or name on the stack is
 * refused. node_channel() is normally called in user_setup() but may be called later.
 *
 * Each channel goes out at most once every NODE_CAN_MIN_GAP_MS; if you send faster, only the newest value is sent.
 *
 * @code
 * static const struct node_field fields[] = {
 *     { "speed",  "km/h", NODE_I16, 0.01f },     // -327.68 .. 327.67 km/h in 2 bytes
 *     { "pulses", "Hz",   NODE_U16, 0 },         // 0 .. 65535 Hz in 2 bytes
 * };
 *
 * void user_setup(void) { node_channel(0, "wheel", fields, 2); }
 * void user_loop(void)  { node_send(0, 12.5f, 340); }
 * @endcode
 * @{
 */

/** What a field is on the wire. The number of bytes of all fields in one channel must add up to 8 or less. */
enum node_type {
    NODE_F32,                   /**< 4 bytes, float. Keeps NaN and infinity. The scale is applied but not rounded. */
    NODE_I32,                   /**< 4 bytes, -2147483648 .. 2147483647. */
    NODE_U32,                   /**< 4 bytes, 0 .. 4294967295. */
    NODE_I16,                   /**< 2 bytes, -32768 .. 32767. */
    NODE_U16,                   /**< 2 bytes, 0 .. 65535. */
    NODE_I8,                    /**< 1 byte, -128 .. 127. */
    NODE_U8                     /**< 1 byte, 0 .. 255. */
};

/**
 * One value of a channel: its name, unit, wire type and scale.
 *
 * You send the physical value; the wire carries round(value / scale) in the integer types. scale 0 means 1.
 * Example: `{ "speed", "km/h", NODE_I16, 0.01f }` sends -327.68 .. 327.67 km/h in 2 bytes with a resolution of
 * 0.01 km/h. A receiver that has the same table gets the physical value back with node_get() (a float) or
 * the exact integer with node_get_raw().
 * Make the table `static const` (see node_channel()).
 *
 * @code
 * static const struct node_field fields[] = {
 *     { "temp", "C", NODE_I16, 0.1f },       // -3276.8 .. 3276.7 C in 2 bytes
 *     { "state", "", NODE_U8, 0 },           // no unit, whole numbers
 * };
 * @endcode
 */
struct node_field {
    const char *name;           /**< 1..11 characters, unique in the channel. Printable ASCII, no " and no \. */
    const char *unit;           /**< 0..7 characters, "" for none (NULL also counts as none). */
    enum node_type type;        /**< How the value is carried on the bus. */
    float scale;                /**< physical = raw * scale. 0 means 1. Must be a finite number. */
};

/** Number of channels a node can have. Channel numbers are 0 .. NODE_CHANNELS - 1 (0..31). */
#define NODE_CHANNELS          32U

/** Shortest time between two frames of one channel, in ms. Faster sends replace the waiting value (newest wins). */
#define NODE_CAN_MIN_GAP_MS    10U

/**
 * Describe a channel: give it a number, a name and its fields.
 *
 * Call it once per channel, normally in user_setup() (it may be called later, from any thread). The vehicle ECU
 * learns the description from the bus by itself. Calling it again with exactly the same content (name, field names,
 * units, types and scales) is fine and returns true; it changes nothing.
 *
 * The node keeps the pointers, it does not copy the strings or the table. So `fields` must be `static const` (or a
 * global) and the names must be string literals. Declare the table inside the function as `static const` too.
 *
 * It does not block and does not send data. It refuses (returns false, with the reason in the log at most once per
 * second per channel) when:
 * - `channel` is not 0..31;
 * - `name` or `fields` is NULL, or `count` is not 1..8;
 * - the table or one of the strings is not in static memory (for example a local array or a name built on the stack);
 * - the channel name is empty or longer than 15 characters, a field name is empty or longer than 11, a unit is
 *   longer than 7;
 * - a name or unit has a character that is not printable ASCII, or is `"` or `\`;
 * - a field has a type that is not an enum node_type value, or a scale that is NaN or infinite;
 * - two fields have the same name;
 * - the fields together need more than 8 bytes (use NODE_I16 or NODE_I8 with a scale instead of NODE_F32);
 * - the channel number is already registered with other content, or another channel already has the same name.
 *
 * @param channel  Channel number, 0..31. Unique on this node.
 * @param name     Channel name, 1..15 characters. A string literal. Unique on this node.
 * @param fields   Table of the fields, `static const`. Order matters: node_send() takes its values in this order.
 * @param count    Number of fields in the table, 1..8, as many as the bytes allow.
 * @return true if the channel is registered (or was registered the same way before); false if refused (read the log,
 *         fix the table).
 * @code
 * static const struct node_field fields[] = {
 *     { "pressure", "bar", NODE_I16, 0.01f },
 *     { "voltage",  "V",   NODE_I16, 0.001f },
 * };
 *
 * void user_setup(void)
 * {
 *     if (!node_channel(2, "brake", fields, 2)) {
 *         node_log("brake channel refused, see the log above");
 *     }
 * }
 * @endcode
 * @see node_send, node_field, node_type
 */
bool node_channel(uint32_t channel, const char *name, const struct node_field *fields, size_t count);

/**
 * Send one value per field of a channel: `node_send(channel, value, value, ...)`.
 *
 * It is a macro that calls node_send_values(): you give one number for each field of the channel, in the order of
 * the table. Any number type works (int, float, uint32_t): all arguments are converted to `float`. Write float
 * literals (`0.5f`, not `0.5`): a plain `0.5` is a double in C. A constant is converted by the compiler at no cost,
 * but a double variable or a double calculation pulls slow software math into the firmware.
 * The count of values must match the count of fields in the table you registered. For each field the value is
 * divided by the field's scale, then:
 * - integer types: rounded to the nearest whole number (halves away from zero) and limited to the range of the type
 *   (a value that is too big sends the largest number, too small the smallest; NaN sends 0);
 * - NODE_F32: sent as a float. NaN and infinity are sent as they are. A finite value too large for a float is limited
 *   to the largest float.
 * Check the range of the types: a NODE_I16 with scale 0.01 stops at +-327.67.
 *
 * A float has 24 bits of precision (about 7 digits). Whole numbers above 16777216 (2^24) are not exact in a float,
 * so a NODE_I32 or NODE_U32 field that must be exact (a latitude in 1e-7 degrees, milliseconds of a day) is sent with
 * node_send_raw() instead.
 *
 * It returns at once and never waits for the bus. true means the value was accepted for sending, not that it is on
 * the bus yet: the base firmware sends it within about a millisecond, but at most one frame per channel every
 * NODE_CAN_MIN_GAP_MS (10 ms). If you send the same channel faster, only the newest value goes out and the older ones
 * are dropped without a message. When the channel has been quiet, the frame goes out within about a millisecond.
 * Call it from any thread.
 *
 * @param channel  Channel number, 0..31, registered with node_channel().
 * @param ...      One value per field, in table order. Any number type, converted to float.
 * @return true if the value was accepted for sending; false if it was refused: the channel is not 0..31, not
 *         registered yet (call node_channel() in user_setup() first), or the number of values is not the number of
 *         fields. The reason is in the log, at most once per second per channel.
 * @code
 * void user_loop(void)
 * {
 *     float speed = 12.5f;
 *     uint32_t pulses = 340;
 *     node_send(0, speed, pulses);       // channel "wheel": speed, pulses
 * }
 * @endcode
 * @see node_channel, node_send_values, node_send_raw
 */
#define node_send(channel, ...) \
    node_send_values((channel), (const float[]){ __VA_ARGS__ }, \
                     sizeof((const float[]){ __VA_ARGS__ }) / sizeof(float))

/**
 * The function behind node_send(): send an array of values.
 *
 * Use it when the number of values is not known when you write the code. Rounding, limits and the return value are
 * the same as for node_send().
 *
 * @param channel  Channel number, 0..31, registered with node_channel().
 * @param values   One value per field, in table order.
 * @param count    Number of values in the array. It must equal the number of fields of the channel.
 * @return true if the value was accepted for sending; false if refused (bad channel, channel not registered, count
 *         does not match, `values` is NULL). See the log.
 * @code
 * float v[2] = { 12.5f, 340.0f };
 * node_send_values(0, v, 2);
 * @endcode
 * @see node_send
 */
bool node_send_values(uint32_t channel, const float *values, size_t count);

/**
 * Send the raw field values of a channel, exact: `node_send_raw(channel, raw, raw, ...)`.
 *
 * Like node_send(), but the numbers are the integers that go on the wire: the scale is NOT applied. Use it when the
 * value is an integer already (a counter, a position in 1e-7 degrees, milliseconds of a day, an ADC count) and it must
 * arrive exactly. All arguments are converted to `int64_t`, which holds every integer field type, so a NODE_I32 up to
 * +-2147483647 and a NODE_U32 up to 4294967295 are both exact, with no casting tricks (an `int32_t` array would need
 * a cast for the large NODE_U32 numbers). Pass whole numbers: a float argument is truncated.
 *
 * A raw value outside the range of the field's type is limited to the range (a NODE_U8 gets 0 .. 255). For a NODE_F32
 * field the integer is converted to a float (not exact above 16777216): send floats with node_send() instead.
 * The count of values, the rate limit and the return value are the same as for node_send().
 *
 * @param channel  Channel number, 0..31, registered with node_channel().
 * @param ...      One raw value per field, in table order. Any integer type.
 * @return true if the value was accepted for sending; false if it was refused (see node_send()).
 * @code
 * static const struct node_field pos[] = {
 *     { "lat", "deg", NODE_I32, 1e-7f },         // the wire carries 1e-7 degrees
 *     { "lon", "deg", NODE_I32, 1e-7f },
 * };
 *
 * void user_setup(void) { node_channel(3, "pos", pos, 2); }
 *
 * void user_loop(void)
 * {
 *     int32_t lat_e7 = 473456789;                // 47.3456789 degrees, exact
 *     int32_t lon_e7 = -1223456789;
 *     node_send_raw(3, lat_e7, lon_e7);
 * }
 * @endcode
 * @see node_send, node_send_raw_values, node_get_raw
 */
#define node_send_raw(channel, ...) \
    node_send_raw_values((channel), (const int64_t[]){ __VA_ARGS__ }, \
                         sizeof((const int64_t[]){ __VA_ARGS__ }) / sizeof(int64_t))

/**
 * The function behind node_send_raw(): send an array of raw values.
 *
 * The array is `int64_t` so that the whole range of NODE_I32 and NODE_U32 is exact without a cast. Limits and the
 * return value are the same as for node_send_raw().
 *
 * @param channel  Channel number, 0..31, registered with node_channel().
 * @param raw      One raw value per field, in table order.
 * @param count    Number of values in the array. It must equal the number of fields of the channel.
 * @return true if the value was accepted for sending; false if refused (bad channel, channel not registered, count
 *         does not match, `raw` is NULL). See the log.
 * @code
 * int64_t v[2] = { 4000000000, 7 };
 * node_send_raw_values(0, v, 2);
 * @endcode
 * @see node_send_raw
 */
bool node_send_raw_values(uint32_t channel, const int64_t *raw, size_t count);

/** @} */

/**
 * @defgroup can-receive CAN: receiving
 * Messages from other nodes. First say which channels you want with node_can_listen() (in user_setup()). From then on
 * user_on_can() is called for each message of those channels. Decode the values with node_get(), using the same
 * field table as the sender: put the table in a header that both apps include, then both sides always agree.
 *
 * The vehicle can also send this node commands (8 bytes on one of 16 command channels): user_on_command() gets
 * them, and node_command_age_ms() tells how long ago the last one came. No node_can_listen() is needed for those.
 *
 * @code
 * static const struct node_field wheel[] = { { "speed", "km/h", NODE_I16, 0.01f } };
 *
 * void user_setup(void) { node_can_listen(1, 0); }       // node 1, channel 0
 * void user_on_can(const struct node_can_msg *msg)
 * {
 *     node_log("speed %.1f", (double)node_get(wheel, 1, msg->data, 0));
 * }
 * @endcode
 * @{
 */

/** Most channels you can listen to at once. */
#define NODE_CAN_LISTEN_MAX    8U

/**
 * Ask for one channel of another node; user_on_can() is then called for each of its messages.
 *
 * Call it in user_setup(). It takes effect at once. Asking again for the same node and channel is fine (true).
 * It does not block.
 *
 * @param from_node  Id of the sending node, 0..15. Not your own id.
 * @param channel    Channel number on that node, 0..31.
 * @return true if you now listen to it; false if `from_node` is not 0..15, `channel` is not 0..31, `from_node` is
 *         this node (you cannot listen to yourself), or you already listen to NODE_CAN_LISTEN_MAX (8) channels.
 *         Fix the numbers, or listen to fewer channels.
 * @code
 * void user_setup(void)
 * {
 *     if (!node_can_listen(1, 0)) {
 *         node_log("cannot listen to node 1");
 *     }
 * }
 * @endcode
 * @see user_on_can, node_get
 */
bool node_can_listen(uint32_t from_node, uint32_t channel);

/** Highest command channel. Command channels are numbered 0 .. NODE_COMMAND_CH_MAX (0..15). */
#define NODE_COMMAND_CH_MAX    15U

/**
 * Milliseconds since the last command arrived on a command channel.
 *
 * Use it as a deadman switch: a command is sent once and not repeated by the base firmware, so a motor or any other
 * output that must not run away should stop when the commands stop. Compare the age with a timeout in user_loop().
 * The time is counted from the moment the command arrived at the node (it can be up to one loop period older than
 * the call of user_on_command() that delivers it). It does not block.
 *
 * @param channel  The command channel, 0..NODE_COMMAND_CH_MAX (15).
 * @return Milliseconds since the last command on this channel. UINT32_MAX if no command has arrived on it yet since
 *         power-up, or if `channel` is more than 15. UINT32_MAX is larger than any timeout, so "age > timeout" also
 *         means "stop" before the first command.
 * @code
 * void user_loop(void)
 * {
 *     bool alive = node_command_age_ms(0) <= 500;
 *     node_log(alive ? "commands are coming" : "no command for 500 ms");
 * }
 * @endcode
 * @see user_on_command
 */
uint32_t node_command_age_ms(uint32_t channel);

/**
 * Get value number `index` of a message in physical units (raw * scale), as a float.
 *
 * `fields` is the table the sender registered with: put it in a header that both apps include, then both sides
 * always agree. It does not check that the sender really used this table. A bad index, a NULL, or a table that is
 * not valid (a bad type, more than 8 bytes) gives 0, and the log says why (at most once per second). It never
 * blocks.
 *
 * A float is exact for whole numbers up to 16777216 (2^24). For a 32 bit integer that must be exact, use
 * node_get_raw().
 *
 * @param fields  The table of the sender's channel.
 * @param count   Number of fields in the table, 1..8.
 * @param data    The `data` of the message (8 bytes).
 * @param index   Which value, 0 .. count - 1, in table order.
 * @return The value in physical units; 0 if the arguments are wrong.
 * @code
 * void user_on_can(const struct node_can_msg *msg)
 * {
 *     static const struct node_field f[] = { { "speed", "km/h", NODE_I16, 0.01f }, { "pulses", "Hz", NODE_U16, 0 } };
 *     float speed = node_get(f, 2, msg->data, 0);
 *     float pulses = node_get(f, 2, msg->data, 1);
 *     node_log("%.2f km/h, %.0f Hz", (double)speed, (double)pulses);
 * }
 * @endcode
 * @see node_get_raw, node_get_f32, user_on_can
 */
float node_get(const struct node_field *fields, size_t count, const uint8_t data[8], size_t index);

/**
 * Get value number `index` of a message as the raw integer on the wire: no scale, exact.
 *
 * It reads the same table and the same bytes as node_get(), but gives the integer the sender put on the bus
 * (what node_send_raw() sends). It is exact for every integer type, NODE_I32 and NODE_U32 included. For a NODE_F32
 * field it gives the float truncated toward zero (NaN gives 0): read float fields with node_get(). A bad index, a
 * NULL or a table that is not valid gives 0, and the log says why (at most once per second). It never blocks.
 *
 * @param fields  The table of the sender's channel.
 * @param count   Number of fields in the table, 1..8.
 * @param data    The `data` of the message (8 bytes).
 * @param index   Which value, 0 .. count - 1, in table order.
 * @return The raw integer; 0 if the arguments are wrong.
 * @code
 * void user_on_can(const struct node_can_msg *msg)
 * {
 *     static const struct node_field pos[] = { { "lat", "deg", NODE_I32, 1e-7f }, { "lon", "deg", NODE_I32, 1e-7f } };
 *     int64_t lat_e7 = node_get_raw(pos, 2, msg->data, 0);
 *     node_log("lat %d e-7 degrees", (int)lat_e7);
 * }
 * @endcode
 * @see node_get, node_send_raw
 */
int64_t node_get_raw(const struct node_field *fields, size_t count, const uint8_t data[8], size_t index);

/**
 * Raw access without a table: float number `index` of the data.
 *
 * `index` counts values, not bytes: two floats fit in a message, so 0..1. A bad index or NULL gives 0.
 * No scale is applied.
 *
 * @param data   The `data` of the message (8 bytes).
 * @param index  0 or 1.
 * @return The float; 0 if `index` is bad.
 * @code
 * void user_on_can(const struct node_can_msg *msg)
 * {
 *     float temp = node_get_f32(msg->data, 0);
 *     node_log("temp %.1f", temp);
 * }
 * @endcode
 * @see node_get, node_get_raw
 */
float   node_get_f32(const uint8_t data[8], uint32_t index);

/**
 * Raw access without a table: 32 bit integer number `index` of the data.
 *
 * `index` counts values, not bytes: 0..1. A bad index or NULL gives 0. No scale is applied.
 *
 * @param data   The `data` of the message (8 bytes).
 * @param index  0 or 1.
 * @return The integer; 0 if `index` is bad.
 * @code
 * void user_on_can(const struct node_can_msg *msg)
 * {
 *     int32_t count = node_get_i32(msg->data, 1);
 *     node_log("count %d", (int)count);
 * }
 * @endcode
 * @see node_get
 */
int32_t node_get_i32(const uint8_t data[8], uint32_t index);

/**
 * Raw access without a table: 16 bit integer number `index` of the data.
 *
 * `index` counts values, not bytes: 0..3. A bad index or NULL gives 0. No scale is applied.
 *
 * @param data   The `data` of the message (8 bytes).
 * @param index  0 .. 3.
 * @return The integer; 0 if `index` is bad.
 * @code
 * void user_on_can(const struct node_can_msg *msg)
 * {
 *     int16_t raw = node_get_i16(msg->data, 2);
 *     node_log("raw %d", (int)raw);
 * }
 * @endcode
 * @see node_get
 */
int16_t node_get_i16(const uint8_t data[8], uint32_t index);

/**
 * This node's id, 0..15 (APP_NODE_ID in app.cmake).
 *
 * The same id is in `from_node` of the messages that other nodes receive from you. Callable from anywhere.
 *
 * @return The node id.
 * @code
 * node_log("I am node %u", (unsigned)node_id());
 * @endcode
 */
uint32_t node_id(void);

/** @} */

/**
 * @defgroup pins Pins (header J4)
 * Six pins on header J4 (3.3 V logic, never connect 5 V or 12 V to them), PB3 to PB8. They are digital only. There is
 * no analog input on the headers: to measure a voltage use an I2C ADC (see apps/examples/04_i2c_adc).
 *
 * Every pin is free until something claims it: node_pin_mode(), a counter, PWM, SPI (SCK, MISO, MOSI + chip select) or
 * the UART (CS0, CS1). Claiming a pin that is in use for something else fails (false) and says so in the log. A pin that
 * is claimed can only be used for that one thing. Complaints about wrong use of a pin are logged once per pin, so a
 * mistake in a fast loop does not fill the log.
 *
 * @code
 * void user_setup(void)
 * {
 *     node_pin_mode(PIN_CS2, NODE_INPUT_PULLUP);   // a button to GND
 *     node_pin_mode(PIN_CS0, NODE_OUTPUT);         // a relay
 * }
 * void user_loop(void)
 * {
 *     node_pin_write(PIN_CS0, !node_pin_read(PIN_CS2));
 * }
 * @endcode
 * @{
 */

/** The pins of header J4. */
enum node_pin {
    PIN_SCK,                            /**< J4 pin 4, PB3. SPI clock. */
    PIN_MISO,                           /**< J4 pin 5, PB4. SPI data in. */
    PIN_MOSI,                           /**< J4 pin 6, PB5. SPI data out. */
    PIN_CS0,                            /**< J4 pin 7, PB6. UART TX. SPI chip select 0. */
    PIN_CS1,                            /**< J4 pin 8, PB7. UART RX. SPI chip select 1. */
    PIN_CS2,                            /**< J4 pin 9, PB8. SPI chip select 2. */
    NODE_PIN_COUNT                      /**< Number of pins (6). Not a pin: never pass it to a function. */
};

/** How a pin is set up by node_pin_mode(). */
enum node_pin_mode {
    NODE_INPUT,                         /**< Input, floating (no pull resistor). */
    NODE_INPUT_PULLUP,                  /**< Input with a pull-up to 3.3 V: reads true when nothing pulls it low. */
    NODE_INPUT_PULLDOWN,                /**< Input with a pull-down to GND: reads false when nothing drives it. */
    NODE_OUTPUT                         /**< Push-pull output. A new output starts low. */
};

/**
 * Set up a pin as input or output.
 *
 * Call it before node_pin_read(), node_pin_write() or node_pin_wait() on that pin. You may call it again to change
 * the mode. It does not block.
 *
 * @param pin   The pin, one of PIN_SCK .. PIN_CS2.
 * @param mode  Input (floating, pull-up, pull-down) or output.
 * @return true if the pin is set up; false if `pin` is not a valid pin, `mode` is unknown, or the pin is already
 *         used by the pulse counter, SPI or the UART (the log names who has it). Use another pin, or do not start the
 *         other feature.
 * @code
 * if (!node_pin_mode(PIN_CS2, NODE_INPUT_PULLUP)) {
 *     node_log("CS2 is busy");
 * }
 * @endcode
 * @see node_pin_read, node_pin_write
 */
bool node_pin_mode(enum node_pin pin, enum node_pin_mode mode);

/**
 * Drive an output pin high or low.
 *
 * The pin must have been set up with node_pin_mode(pin, NODE_OUTPUT). A write to a pin that is not an output is
 * ignored; the log says so once per pin. It does not block.
 *
 * @param pin   The pin.
 * @param high  true = high (3.3 V), false = low (0 V).
 * @code
 * node_pin_mode(PIN_CS0, NODE_OUTPUT);
 * node_pin_write(PIN_CS0, true);
 * @endcode
 * @see node_pin_mode
 */
void node_pin_write(enum node_pin pin, bool high);

/**
 * Read the level of a pin.
 *
 * The pin must have been set up with node_pin_mode() (or be claimed by the pulse counter or SPI). It does not block.
 *
 * @param pin  The pin.
 * @return true = high, false = low. Also false when the pin was never set up: the log says so once per pin, so a
 *         `false` that never changes may be this mistake. Call node_pin_mode() first.
 * @code
 * node_pin_mode(PIN_CS2, NODE_INPUT_PULLUP);
 * bool pressed = !node_pin_read(PIN_CS2);        // the button pulls the pin low
 * @endcode
 * @see node_pin_mode, node_pin_wait
 */
bool node_pin_read(enum node_pin pin);

/**
 * Sleep until the pin has this level, for at most `timeout_ms`.
 *
 * It checks once per ms and sleeps in between (like node_sleep_ms(): the rest of the node keeps running, but in
 * the app thread no messages are delivered). It blocks for at most `timeout_ms`. With 0 it checks once.
 * Do not call it while you hold node_lock().
 *
 * @param pin         The pin, set up with node_pin_mode().
 * @param high        The level to wait for: true = high, false = low.
 * @param timeout_ms  Longest wait in ms.
 * @return true if the pin has the level; false if it did not within `timeout_ms`, or the pin was never set up (the
 *         log says so once). On false, decide what to do: try again later, or report a fault.
 * @code
 * if (!node_pin_wait(PIN_CS2, true, 50)) {      // the sensor has to answer within 50 ms
 *     node_log("sensor did not answer");
 * }
 * @endcode
 * @see node_pin_read, node_sleep_ms
 */
bool node_pin_wait(enum node_pin pin, bool high, uint32_t timeout_ms);

/** @} */

/**
 * @defgroup counter Pulse counter
 * Counts pulses in the background: wheel speed, engine rpm, flow meters. Start it once with node_counter_begin(), then
 * read the total with node_counter_read() or the rate with node_counter_hz(). The counting is done by an interrupt:
 * your app does not have to poll the pin. Any of the six pins works, but the
 * pin is then used by the counter alone.
 *
 * @code
 * void user_setup(void) { node_counter_begin(PIN_CS2, 100); }
 * void user_loop(void)
 * {
 *     node_log("%u pulses, %.1f Hz", (unsigned)node_counter_read(PIN_CS2), node_counter_hz(PIN_CS2));
 * }
 * @endcode
 * @{
 */

/**
 * Start counting pulses on a pin.
 *
 * It counts falling edges (high to low) in the background. The pull-up is on, so an open-collector hall sensor works
 * directly. Edges closer together than `min_gap_us` after the last accepted edge are ignored: use about 100 for a
 * hall sensor, 5000 for a switch that bounces. Calling it again for the same pin sets the count back to 0
 * and starts over. It does not block.
 *
 * @param pin         The pin, PIN_SCK .. PIN_CS2.
 * @param min_gap_us  Shortest time between two counted edges, in microseconds, 0..500000. 0 counts every edge.
 * @return true if counting has started; false if `pin` is not valid, the pin is used by something else (the log names
 *         it), or `min_gap_us` is more than 500000.
 * @code
 * node_counter_begin(PIN_CS2, 100);      // hall sensor, ignore edges closer than 100 us
 * @endcode
 * @see node_counter_read, node_counter_hz
 */
bool     node_counter_begin(enum node_pin pin, uint32_t min_gap_us);

/**
 * Number of pulses counted since node_counter_begin().
 *
 * It is a 32 bit number that wraps to 0 after 4294967295. Does not block, does not change the count.
 *
 * @param pin  The pin, started with node_counter_begin().
 * @return The count. 0 if the counter was not started for this pin (the log says so once per pin).
 * @code
 * uint32_t before = node_counter_read(PIN_CS2);
 * node_sleep_ms(1000);
 * node_log("%u pulses in 1 s", (unsigned)(node_counter_read(PIN_CS2) - before));
 * @endcode
 * @see node_counter_begin, node_counter_hz
 */
uint32_t node_counter_read(enum node_pin pin);

/**
 * Pulse rate in pulses per second (Hz).
 *
 * The rate is measured between your calls: each call gives the average rate since the previous call, from edge to
 * edge. So call it from one place only (for example once per loop): each call starts the next measurement
 * interval, and a second call in another place would measure short pieces. The first rate needs two edges. When
 * pulses stop, the value falls off smoothly (it never reports more than one pulse per time since the last edge),
 * and it is 0 when there has been no pulse for 2 s. It does not block.
 *
 * @param pin  The pin, started with node_counter_begin().
 * @return Pulses per second; 0 if there are fewer than two edges yet, no pulses for 2 s, or the counter was not
 *         started for this pin (the log says so once per pin).
 * @code
 * float hz = node_counter_hz(PIN_CS2);
 * float km_h = hz * 0.7f * 3.6f;         // 0.7 m of wheel per pulse: m/s times 3.6 is km/h
 * @endcode
 * @see node_counter_begin, node_counter_read
 */
float    node_counter_hz(enum node_pin pin);

/** @} */

/**
 * @defgroup pwm PWM (motors, LEDs, servos)
 * Hardware PWM on five of the six J4 pins: a square wave with a fixed frequency and a duty cycle you set (the
 * fraction of each period that the pin is high). Start a pin once with node_pwm_begin(), then change the duty with
 * node_pwm_write() as often as you like (every loop is fine: a write is a few register writes). The timer makes the
 * wave, so the app does not have to do anything between writes.
 *
 * | Pin | Pad | Timer channel |
 * |---|---|---|
 * | PIN_MISO | PB4 | TIM1 CH2 |
 * | PIN_CS1  | PB7 | TIM1 CH1 |
 * | PIN_MOSI | PB5 | TIM3 CH2 |
 * | PIN_CS0  | PB6 | TIM3 CH3 |
 * | PIN_CS2  | PB8 | LPTIM2 CH1 |
 * | PIN_SCK  | PB3 | none: no PWM |
 *
 * Pins on the same timer share one frequency: PIN_MISO and PIN_CS1 (TIM1), PIN_MOSI and PIN_CS0 (TIM3). Starting the
 * second pin of a timer with another frequency fails; the same frequency is fine. PIN_CS2 has its own timer.
 * The frequency can be 1 Hz to 100 kHz (30 Hz to 100 kHz on PIN_CS2). The pin is then used by PWM alone: the pin
 * calls, the counter, SPI and the UART refuse it, and PWM refuses a pin they use (the log names who has it).
 *
 * A motor driver such as the DRV8871 takes two PWM inputs (IN1, IN2): see GUIDE.md, "PWM: motors, LEDs, servos".
 * The pins are 3.3 V logic and give a few mA: drive a motor or an LED through a driver or a transistor, never directly.
 *
 * @code
 * void user_setup(void)
 * {
 *     node_pwm_begin(PIN_CS0, 1000);        // 1 kHz on PB6
 * }
 * void user_loop(void)
 * {
 *     node_pwm_write(PIN_CS0, 0.25f);       // high for a quarter of each period
 * }
 * @endcode
 * @{
 */

/**
 * Start PWM on a pin.
 *
 * The pin is set up as a timer output at frequency `hz`, and it starts at duty 0 (low). Call it once, in
 * user_setup(). Calling it again for the same pin and the same frequency does nothing and returns true (the duty
 * stays). It does not block.
 *
 * The frequency is made from the timer clock (250 MHz) with a prescaler and a counter that is chosen to give as
 * many duty steps as possible: the duty has `ARR + 1` steps, at most 65535. That is 12500 steps at 20 kHz, and
 * nearly 65535 below about 3.8 kHz (PIN_CS2 uses a 16 bit counter too). Duty 0 and duty 1 are exact (always low, always high). The real frequency can differ from `hz` by
 * less than one part in the number of steps.
 *
 * @param pin  The pin: PIN_MISO, PIN_MOSI, PIN_CS0, PIN_CS1 or PIN_CS2. PIN_SCK has no PWM.
 * @param hz   Frequency in Hz, 1..100000 (PIN_CS2: 30..100000).
 * @return true if the pin now outputs PWM; false if the pin is not valid or is PIN_SCK, `hz` is out of range, the
 *         pin is used by something else (the log names it), or the other pin on the same timer already runs at a
 *         different frequency (the log names that pin and its frequency: use the same `hz`). On false the pin is
 *         left as it was.
 * @code
 * if (!node_pwm_begin(PIN_CS2, 20000)) {
 *     node_log("PWM did not start: see the log above");
 * }
 * @endcode
 * @see node_pwm_write
 */
bool node_pwm_begin(enum node_pin pin, uint32_t hz);

/**
 * Set the duty of a PWM pin.
 *
 * The new duty is loaded at the end of the current PWM period, so the output never has a cut-short pulse. At low
 * frequencies that can take a while (at 1 Hz up to a second). A value below 0 counts as 0 and above 1 as 1 (so does
 * NaN: 0). Call it from one thread only per pin. It does not block for longer than a few microseconds.
 *
 * @param pin   A pin started with node_pwm_begin().
 * @param duty  0.0 (always low) .. 1.0 (always high). 0.5 is high for half of each period.
 * @return true if the duty was set; false if the pin was not started with node_pwm_begin() (the log says so once per
 *         pin).
 * @code
 * node_pwm_begin(PIN_CS0, 1000);
 * node_pwm_write(PIN_CS0, 0.5f);         // half power
 * node_pwm_write(PIN_CS0, 1.0f);         // full on
 * @endcode
 * @see node_pwm_begin
 */
bool node_pwm_write(enum node_pin pin, float duty);

/** @} */

/**
 * @defgroup i2c I2C bus (header J5)
 * One I2C bus on header J5; the pull-ups are on the board. `addr` is always the 7-bit address (0x00..0x7F), as in
 * most data sheets (not the 8-bit form with the read/write bit). Call node_i2c_begin() first, once. Then read and
 * write devices. All calls are safe from the app thread and from tasks at the same time: each transfer holds the bus.
 *
 * Every transfer may take up to 150 ms if a device holds the clock line, then it fails. After a bus error (stuck
 * clock or data line, timeout) the firmware resets the bus by itself, and the failed transfer returns false and is not
 * repeated. A device that does not answer is not an error of the bus: node_i2c_last_error() tells them apart.
 * Failure lines in the log appear at most once per second ("call node_i2c_begin() first" only once).
 *
 * @code
 * void user_setup(void) { node_i2c_begin(400000); }
 * void user_loop(void)
 * {
 *     uint8_t who;
 *     if (node_i2c_read_regs(0x68, 0x75, &who, 1)) {      // WHO_AM_I of an MPU-6050
 *         node_log("id 0x%02x", (unsigned)who);
 *     }
 * }
 * @endcode
 * @{
 */

/**
 * Start the I2C bus at 100 kHz or 400 kHz.
 *
 * Call it once in user_setup() before any other I2C call. All devices on the bus share the speed. Calling it again
 * resets the bus: stuck clock or data lines are released first (this can take up to about 0.2 s if a device holds the
 * clock). Calling it again is also how you change the speed.
 *
 * @param hz  Bus speed: 100000 or 400000. No other value.
 * @return true if the bus is running; false if `hz` is not 100000 or 400000 (nothing changed), or the bus could not
 *         start (see the log; check the wiring and the pull-ups).
 * @code
 * if (!node_i2c_begin(100000)) {
 *     node_log("I2C did not start");
 * }
 * @endcode
 * @see node_i2c_write, node_i2c_read_regs
 */
bool node_i2c_begin(uint32_t hz);

/**
 * Write bytes to an I2C device. With `len` 0 it only checks whether a device answers at this address.
 *
 * It blocks until the bytes are sent (about 25 us per byte at 400 kHz, 90 us at 100 kHz, plus the address;
 * at most 150 ms when a device holds the clock). With `len` 0 it sends only the address and returns true if a
 * device acknowledges. That is how you scan the bus: switch the "no answer" log lines off first, or a scan fills
 * the log (they are limited to one per second anyway). Needs node_i2c_begin() first.
 *
 * @param addr  7-bit address, 0x00..0x7F.
 * @param data  The bytes to send (`len` of them). May be NULL when `len` is 0.
 * @param len   Number of bytes, 0..65535. 0 = only check that the device answers.
 * @return true if the device took all the bytes (or answered, for `len` 0). false if node_i2c_begin() was not
 *         called, `addr` or `len` is out of range, no device answers (NODE_I2C_NO_ANSWER: wrong address, no power,
 *         wiring, device busy), or the bus failed (NODE_I2C_BUS_ERROR: the bus was reset, try again later). Ask
 *         node_i2c_last_error() right after the call.
 * @note When a device is busy or asleep it may answer only later: try again after a short node_sleep_ms().
 * @code
 * node_i2c_begin(100000);
 * node_i2c_log_errors(false);                    // a scan expects "no answer"
 * for (uint8_t a = 1; a < 0x78; a++) {
 *     if (node_i2c_write(a, NULL, 0)) {
 *         node_log("device at 0x%02x", (unsigned)a);
 *     }
 * }
 * node_i2c_log_errors(true);
 * @endcode
 * @see node_i2c_last_error, node_i2c_log_errors, node_i2c_write_reg
 */
bool node_i2c_write(uint8_t addr, const uint8_t *data, size_t len);

/**
 * Read bytes from an I2C device, without sending a register number first.
 *
 * Use it for devices that just send their data when addressed (many ADCs and simple sensors). For devices with
 * registers use node_i2c_read_regs(). It blocks until the bytes have arrived (same times as node_i2c_write()).
 *
 * @param addr  7-bit address, 0x00..0x7F.
 * @param[out] data  Buffer that gets `len` bytes.
 * @param len   Number of bytes to read, 1..65535. 0 is refused (it returns false): to check whether a device
 *              answers, use node_i2c_write() with `len` 0.
 * @return true if all bytes were read; false if node_i2c_begin() was not called, `addr` is out of range, `len` is 0
 *         or too big, no device answers, or the bus failed. Ask node_i2c_last_error(). The buffer holds no valid data
 *         after false.
 * @note The PC simulator accepts `len` 0 and treats it like a presence check.
 * @code
 * uint8_t buf[2];
 * if (node_i2c_read(0x48, buf, 2)) {
 *     int16_t raw = (int16_t)((buf[0] << 8) | buf[1]);
 *     node_log("raw %d", (int)raw);
 * }
 * @endcode
 * @see node_i2c_read_regs, node_i2c_last_error
 */
bool node_i2c_read(uint8_t addr, uint8_t *data, size_t len);

/**
 * Write one register of an I2C device: sends `reg`, then `value`, in one transfer.
 *
 * It is a short form of node_i2c_write() with two bytes. It blocks until sent. Fails in the same ways.
 *
 * @param addr   7-bit address, 0x00..0x7F.
 * @param reg    Register number (8 bits), 0..255.
 * @param value  The byte to write, 0..255.
 * @return true if the device took both bytes; false for the same reasons as node_i2c_write(). Ask
 *         node_i2c_last_error().
 * @code
 * node_i2c_write_reg(0x68, 0x6B, 0x00);          // MPU-6050: wake up from sleep
 * @endcode
 * @see node_i2c_read_regs, node_i2c_write
 */
bool node_i2c_write_reg(uint8_t addr, uint8_t reg, uint8_t value);

/**
 * Read `len` bytes starting at a register of an I2C device.
 *
 * It sends the register number, then restarts the bus (a "repeated start", no stop in between) and reads
 * `len` bytes. Most sensors count up the register by themselves, so one call reads a block of registers.
 * It blocks until the bytes have arrived. Only for 8-bit register numbers; for a 16-bit register number use
 * node_i2c_write() then node_i2c_read().
 *
 * @param addr       7-bit address, 0x00..0x7F.
 * @param first_reg  Register number (8 bits) of the first byte, 0..255.
 * @param[out] data  Buffer that gets `len` bytes.
 * @param len        Number of bytes, 1..65535. 0 is refused (it returns false).
 * @return true if all bytes were read; false if node_i2c_begin() was not called, `addr` is out of range, `len` is 0 or
 *         too big, no device answers, or the bus failed. Ask node_i2c_last_error(). The buffer holds no valid data
 *         after false.
 * @code
 * uint8_t raw[6];
 * if (node_i2c_read_regs(0x68, 0x3B, raw, 6)) {      // MPU-6050: accelerometer x, y, z
 *     int16_t ax = (int16_t)((raw[0] << 8) | raw[1]);
 *     node_log("ax %d", (int)ax);
 * }
 * @endcode
 * @see node_i2c_write_reg, node_i2c_last_error
 */
bool node_i2c_read_regs(uint8_t addr, uint8_t first_reg, uint8_t *data, size_t len);

/** Why the last I2C call failed. */
enum node_i2c_error {
    NODE_I2C_OK,                        /**< The call worked. */
    NODE_I2C_NO_ANSWER,                 /**< No device acknowledged: wrong address, no power, wiring, device busy. */
    NODE_I2C_BUS_ERROR                  /**< The bus failed, or the call was refused (not started, bad address). */
};

/**
 * Why the last I2C call of this thread failed.
 *
 * Ask right after the call. The value belongs to the calling thread: the app thread and each background task have
 * their own, so a task cannot overwrite what the app thread is about to read.
 *
 * @return NODE_I2C_OK if the last call worked, NODE_I2C_NO_ANSWER if nobody answered at that address (not an error of
 *         the bus; the device may be busy: try again later), NODE_I2C_BUS_ERROR if the bus had a problem (the firmware
 *         has reset it; the call was not repeated) or the arguments were refused.
 * @note The PC simulator keeps one value for all threads.
 * @code
 * uint8_t who;
 * if (!node_i2c_read_regs(0x68, 0x75, &who, 1)) {
 *     if (node_i2c_last_error() == NODE_I2C_NO_ANSWER) {
 *         node_log("no sensor at 0x68");
 *     }
 * }
 * @endcode
 * @see node_i2c_log_errors
 */
enum node_i2c_error node_i2c_last_error(void);

/**
 * Switch the "no answer" log lines on or off.
 *
 * Some devices refuse to answer while busy (the BNO086 sensor does). A driver that expects this, or a bus scan, can
 * switch the "I2C: no answer from address ..." lines off. Bus errors are always logged. The setting is for all
 * threads. On by default. (The BNO086 driver switches it off for you.)
 *
 * @param on  true = log "no answer" (default), false = do not log it.
 * @code
 * node_i2c_log_errors(false);            // before a bus scan
 * @endcode
 * @see node_i2c_last_error, node_i2c_write
 */
void node_i2c_log_errors(bool on);

/** @} */

/**
 * @defgroup spi SPI (header J4)
 * SPI on header J4: SCK, MISO, MOSI and one chip-select pin per device (PIN_CS0, PIN_CS1, PIN_CS2, so up to three
 * devices). Bits go MSB first. Call node_spi_begin() once for each device, then node_spi_transfer(). The first
 * node_spi_begin() claims PIN_SCK, PIN_MISO and PIN_MOSI for SPI; each chip select pin is claimed for its device.
 *
 * The transfer is done in software (bit-banged), not by an SPI peripheral. It is one blocking busy-wait: the call
 * occupies your thread for `len * 8 / hz` seconds. Each transfer holds a lock, so the app thread and tasks can
 * share the bus: one waits for the other. The chip select goes low at the start of a transfer and stays low for the
 * whole transfer, then goes high. A command and its answer must therefore be in one transfer.
 *
 * Modes (`mode` = CPOL << 1 | CPHA):
 * - 0: clock idles low, data is read on the rising edge (most common);
 * - 1: idles low, read on the falling edge;
 * - 2: idles high, read on the falling edge;
 * - 3: idles high, read on the rising edge.
 *
 * @code
 * void user_setup(void) { node_spi_begin(PIN_CS0, 500000, 0); }
 * void user_loop(void)
 * {
 *     uint8_t tx[2] = { 0x80, 0x00 }, rx[2];            // read register 0, then one data byte
 *     if (node_spi_transfer(PIN_CS0, tx, rx, 2)) {
 *         node_log("value %u", (unsigned)rx[1]);
 *     }
 * }
 * @endcode
 * @{
 */

/**
 * Set up one SPI device: its chip-select pin, speed and mode.
 *
 * Call it once per device, in user_setup(). The chip select becomes an output and idles high. Devices on the same
 * bus may have different speeds and modes. Calling it again for the same chip select changes its settings.
 *
 * @param cs    Chip-select pin of this device: PIN_CS0, PIN_CS1 or PIN_CS2. Not PIN_SCK, PIN_MISO or PIN_MOSI.
 * @param hz    Highest clock in Hz, 10000..1000000. The clock never runs faster than this (the software may make it
 *              slower).
 * @param mode  SPI mode 0..3 (CPOL << 1 | CPHA). See the table above.
 * @return true if the device is set up; false if `cs` is SCK, MISO or MOSI or not a valid pin, `hz` or `mode` is out
 *         of range, or one of the pins is used by something else (the log names it: the UART uses CS0 and CS1, so
 *         with the UART only CS2 is free). Fix the call, or use other pins.
 * @code
 * if (!node_spi_begin(PIN_CS1, 1000000, 3)) {
 *     node_log("SPI did not start");
 * }
 * @endcode
 * @see node_spi_transfer
 */
bool node_spi_begin(enum node_pin cs, uint32_t hz, uint32_t mode);

/**
 * Send `len` bytes to an SPI device and read `len` bytes back, in one transfer.
 *
 * SPI always sends and receives at the same time, so the answer has the same length as the request. The chip select
 * is low for the whole transfer. It is a busy-wait: it blocks your thread for about `len * 8 / hz` seconds (for
 * example 4 bytes at 1 MHz take 32 us; 100 bytes at 10 kHz take 80 ms). The base firmware keeps running. `tx` and
 * `rx` may be the same buffer (the answer replaces the request). Needs node_spi_begin() for this chip select.
 *
 * @param cs   Chip-select pin of the device, set up with node_spi_begin().
 * @param tx   Bytes to send. May be NULL: zeros are sent.
 * @param[out] rx  Receives `len` bytes. May be NULL: the answer is ignored.
 * @param len  Number of bytes, as many as the buffers hold. 0 sends nothing.
 * @return true if the transfer was done; false if `cs` was not set up with node_spi_begin() (the log says so).
 *         The transfer does not know whether a device is there: with no device the bytes read are meaningless.
 * @code
 * uint8_t buf[3] = { 0x01, 0x00, 0x00 };
 * if (node_spi_transfer(PIN_CS0, buf, buf, 3)) {        // the answer replaces the request
 *     node_log("answer %02x %02x", (unsigned)buf[1], (unsigned)buf[2]);
 * }
 * @endcode
 * @see node_spi_begin
 */
bool node_spi_transfer(enum node_pin cs, const uint8_t *tx, uint8_t *rx, size_t len);

/** @} */

/**
 * @defgroup uart UART / serial (header J4)
 * One serial port on header J4, 8 data bits, no parity, 1 stop bit (8N1). PIN_CS0 is TX (connect it to the device's
 * RX) and PIN_CS1 is RX (connect to the device's TX). Start it with node_uart_begin(); the two pins are then used by
 * the UART and cannot be used for SPI chip selects or node_pin_mode(). Bytes that arrive are collected in the
 * background in a 512 byte ring (511 usable). Read them with node_uart_read() in every user_loop(), often enough
 * that the ring does not fill: at 9600 baud it holds about 0.5 s of data, at 115200 baud about 44 ms. Bytes that do
 * not fit, or that arrive damaged, are counted in node_uart_errors().
 *
 * @code
 * void user_setup(void) { node_uart_begin(9600); }
 * void user_loop(void)
 * {
 *     uint8_t buf[32];
 *     size_t n = node_uart_read(buf, sizeof(buf));
 *     for (size_t i = 0; i < n; i++) {
 *         // handle buf[i]
 *     }
 * }
 * @endcode
 * @{
 */

/**
 * Start the UART at a baud rate.
 *
 * It takes PIN_CS0 (TX) and PIN_CS1 (RX). Calling it again changes the baud rate and drops all bytes that have not
 * been read yet. It does not block.
 *
 * @param baud  Baud rate, 1200..921600 (for example 9600, 115200).
 * @return true if the UART runs; false if `baud` is out of range, PIN_CS0 or PIN_CS1 is used by something else (SPI or
 *         node_pin_mode(): the log names it), or the UART could not start.
 * @note The PC simulator keeps the unread bytes when you call it again.
 * @code
 * if (!node_uart_begin(115200)) {
 *     node_log("UART did not start");
 * }
 * @endcode
 * @see node_uart_write, node_uart_read
 */
bool   node_uart_begin(uint32_t baud);

/**
 * Send bytes. It returns when everything is sent.
 *
 * It blocks for the whole transmission: 10 bits go out per byte (start bit, 8 data bits, stop bit). At 9600 baud
 * that is about 1 ms per byte, so 20 bytes take about 21 ms. At 115200 baud about 87 us per byte. The base firmware
 * and your tasks keep running. Sending from the app thread and from a task at the same time is safe: they take turns.
 *
 * @param data  The bytes to send. May be NULL only when `len` is 0.
 * @param len   Number of bytes.
 * @return true if all bytes were sent; false if node_uart_begin() was not called, or sending timed out (the log says
 *         so; check the wiring and the baud rate).
 * @code
 * const char cmd[] = "$PMTK220,1000*1F\r\n";
 * node_uart_write(cmd, sizeof(cmd) - 1);         // without the terminating 0
 * @endcode
 * @see node_uart_begin, node_uart_read
 */
bool   node_uart_write(const void *data, size_t len);

/**
 * Read the bytes that have arrived. It never waits.
 *
 * It copies what is in the receive ring, at most `max` bytes, and returns how many. If nothing has arrived it returns
 * 0 at once. Bytes that did not fit into `data` stay in the ring for the next call. Call it in every user_loop(),
 * often enough that the ring (512 bytes) does not fill. Bytes are lost when it is full: see node_uart_errors().
 *
 * @param[out] data  Buffer that receives the bytes.
 * @param max        Size of the buffer: the most bytes to read.
 * @return Number of bytes copied, 0..max. 0 if nothing has arrived, or node_uart_begin() was not called.
 * @code
 * uint8_t buf[64];
 * size_t n = node_uart_read(buf, sizeof(buf));
 * if (n > 0) {
 *     node_log("got %u bytes, first %02x", (unsigned)n, (unsigned)buf[0]);
 * }
 * @endcode
 * @see node_uart_begin, node_uart_errors
 */
size_t node_uart_read(void *data, size_t max);

/**
 * Number of received bytes that were lost or damaged since power-up.
 *
 * A byte is lost when the 512 byte ring is full (you read too rarely) or the hardware overran. It is damaged when
 * the line has a framing error or noise (wrong baud rate, bad wiring). A number that keeps growing means: read more
 * often, or check the baud rate and the wiring. It never goes back to 0. Does not block.
 *
 * @return Count of lost or damaged bytes.
 * @code
 * static uint32_t last_errors;
 * uint32_t e = node_uart_errors();
 * if (e != last_errors) {
 *     node_log("UART lost %u bytes", (unsigned)(e - last_errors));
 *     last_errors = e;
 * }
 * @endcode
 * @see node_uart_read
 */
uint32_t node_uart_errors(void);

/** @} */

/**
 * @defgroup tasks Background tasks and the lock
 * For code that has to wait a lot (a slow sensor). Most apps need none: user_loop() is enough. A task is a function
 * that runs next to user_loop() with its own stack, and may loop forever. Use node_task_start() to start one,
 * normally from user_setup().
 *
 * Tasks run at a lower priority than user_loop(): a task runs while user_loop() is sleeping or between two calls, and
 * user_loop() always goes first. Tasks take turns with each other. A task has to call node_sleep_ms() or
 * node_pin_wait() regularly (the simulator stops a task that does not). A task may call the other functions of this
 * API (I2C, SPI, UART, node_send(), node_log()); the buses take care of sharing. It must not call user_loop() and
 * friends.
 *
 * Variables that a task shares with user_loop() can change halfway through your reading them: copy them between
 * node_lock() and node_unlock(), in both places. Keep that short, never sleep in between.
 *
 * @code
 * static float temp;                                 // shared with user_loop()
 *
 * static void sensor_task(void)
 * {
 *     for (;;) {
 *         float t = 20.0f;                           // read the slow sensor here
 *         node_lock();
 *         temp = t;
 *         node_unlock();
 *         node_sleep_ms(500);
 *     }
 * }
 *
 * void user_setup(void) { node_task_start("sensor", sensor_task); }
 * void user_loop(void)
 * {
 *     node_lock();
 *     float t = temp;
 *     node_unlock();
 *     node_log("temp %.1f", t);
 * }
 * @endcode
 * @{
 */

/** Most tasks an app can start. */
#define NODE_TASKS_MAX         2U

/**
 * Start a background task.
 *
 * `entry()` runs next to user_loop(), which always goes first. It may loop forever but has to call node_sleep_ms() or
 * node_pin_wait() regularly. At most NODE_TASKS_MAX (2) tasks, each with a 2 KB stack: keep local arrays small
 * (make big ones `static`) and do not nest calls deeply. If `entry()` returns, the task ends, and its place is not
 * used again (it still counts for the limit). Call it from user_setup(). It does not block.
 *
 * @param name   Name of the task, shown in fault reports. Only the first 11 characters are kept. May be NULL.
 * @param entry  The function the task runs. It takes no arguments.
 * @return true if the task was started; false if `entry` is NULL, NODE_TASKS_MAX tasks were started already, or the
 *         task could not be created (see the log). Drivers can use a task too (the BNO086 driver uses one of the 2).
 * @note The PC simulator keeps up to 15 characters of the name.
 * @code
 * static void poll_task(void)
 * {
 *     for (;;) {
 *         node_log("task alive");
 *         node_sleep_ms(1000);
 *     }
 * }
 *
 * void user_setup(void)
 * {
 *     if (!node_task_start("poll", poll_task)) {
 *         node_log("no task");
 *     }
 * }
 * @endcode
 * @see node_lock, node_sleep_ms
 */
bool node_task_start(const char *name, void (*entry)(void));

/**
 * Take the lock that protects data shared between user_loop() and tasks.
 *
 * It waits until nobody else holds the lock. Only code that takes the lock at the same time is kept apart: take it in
 * all places that read or write the shared variable (user_loop() and the task). The same thread may take it again
 * (the lock counts), and then needs the same number of node_unlock() calls. Keep it short, copy the data out and
 * unlock. Do not sleep or wait for the bus while you hold it: everybody who needs the lock waits too.
 *
 * Always call node_unlock() before user_loop() or user_on_can() returns. The lock belongs to the thread: on the board,
 * if the app thread returns while holding it, the app carries on and every task that needs the lock waits forever.
 * (A task that returns while holding it gives it back.) The simulator warns and unlocks for you.
 *
 * @code
 * static uint32_t shared_count;
 * node_lock();
 * shared_count++;
 * node_unlock();
 * @endcode
 * @see node_unlock
 */
void node_lock(void);

/**
 * Give the lock back. Call it once for each node_lock().
 *
 * Call it only after node_lock() in the same thread. The simulator logs a call without a lock; the board ignores it.
 *
 * @code
 * static uint32_t shared_count;
 * node_lock();
 * uint32_t copy = shared_count;
 * node_unlock();
 * node_log("count %u", (unsigned)copy);
 * @endcode
 * @see node_lock
 */
void node_unlock(void);

/** @} */

#endif /* NODE_API_H */
