# Writing apps for the CAN node

You write a small C program. The node runs it next to the base firmware. You never edit the base.

**Searching the docs.** Run `./node docs`. It opens the searchable documentation in your browser, offline: this guide,
every API call with its parameters and an example, the drivers, the simulator hooks and the examples. In VS Code, hover
over a call to see the same text. The source of it all is `harness/Inc/node_api.h`. This guide explains the ideas, the
order to do things in and what to do when something goes wrong. It does not repeat what each call takes: look that up in
the reference.

**Reading order.** To learn: [Setup](#setup), [First 5 minutes](#first-5-minutes), the
[Tutorial](#tutorial-your-first-sensor-node), [The three functions](#the-three-functions),
[Coming from Arduino](#coming-from-arduino). To build: [Recipes](#recipes),
[Channels](#channels-getting-your-data-to-the-vehicle), [Commands from the vehicle](#commands-from-the-vehicle),
[Pins](#pins), [PWM](#pwm-motors-leds-servos), [Drivers](#drivers),
[Testing without a board](#testing-without-a-board), [Background tasks](#background-tasks-and-node_lock),
[Is it fast enough](#is-it-fast-enough). To look things up: [All the calls](#all-the-calls), [Rules](#rules),
[RAM and flash](#ram-and-flash), [LED](#led-d2), [crashes](#when-the-app-crashes-or-hangs),
[Log messages](#log-messages), [Troubleshooting](#troubleshooting).

```
  your app.c        ready drivers (gps, bno086)       user level: your code, in your app
  your own drivers  drivers/<name>/
        |                      |
        +------ node_api.h ----+          the only door to the firmware
                    |
  harness (firmware): pins J4 | I2C J5 | SPI | UART | pulse counters | LED | log | CAN | background tasks
                    |
  base firmware, always running: heartbeat, CAN, firmware update, watchdog
```

The firmware gives you buses and pins. It knows no sensors. A sensor driver is ordinary code that calls `node_i2c_*`,
`node_spi_*`, `node_uart_*` and the pin functions, like any other code of yours. The GPS receiver and the IMU are
ready-made drivers of this kind. You add them to your app with one line in `app.cmake`.

The base runs at a higher priority than your app. A slow or stuck app cannot stop the heartbeat, the firmware update or
the watchdog.

**The base sends only the heartbeat.** Everything else is a channel your app registers, the GPS and IMU too: they come
from the app `telemetry_node` (the default app), which sends them on channels with well-known names. If your node should
send your own data next to the GPS and IMU, copy `apps/telemetry_node` and add a channel 10.

## What has been tested on hardware

On 2026-12-02 `telemetry_node` ran on a real node: channels reached the vehicle ECU and the dashboard, the GPS and IMU
drivers worked (so the UART, I2C, pin and background task calls they use did too), and the node was updated over the
air. Not tried on a board yet, only in the simulator: SPI, pulse counters, `node_can_listen`, commands from the vehicle
(`user_on_command`, `node_command_age_ms`), hardware PWM (`node_pwm_begin`, `node_pwm_write`), recovery after unplugging
the GPS or the IMU, crash recovery and safe mode. The SD card recorder on the vehicle ECU is not tested either. If you
find a problem, tell the firmware lead.

## Setup

Ubuntu or WSL:

```sh
sudo apt install gcc-arm-none-eabi cmake gcc python3
git submodule update --init
```

The simulator needs only `gcc` and `python3`.
To flash you also need a Black Magic Probe on the board's SWD header.

## First 5 minutes

```sh
./node new my_app        # copies the template to apps/my_app
./node sim my_app        # runs it on your PC, no board needed
./node build my_app      # builds the firmware, prints flash and RAM use
./node flash my_app      # programs the board (add --no-power if the board has its own supply)
./node log               # shows what node_log() printed, live (Ctrl-C quits)
./node ota my_app        # updates a node over the air instead of flashing (needs the signing key)
./node docs              # opens the searchable reference in your browser
```

`./node list` shows all apps. `./node check` tests everything and is what to run before you share code.
`./node log` stops the processor for a few milliseconds every 0.5 s while it reads. The base firmware does not mind.

### Update a node over the air

A node that is on the car can be updated without the probe. Run `./node ota my_app`. It builds the app and sends it
through the vehicle ECU to the node in `APP_NODE_ID`. `./node ota-info my_app` shows what the node runs.
You need the signing key from the firmware lead: put it at `keys/ota_signing_key.pem`, or set `OTA_SIGNING_KEY`.
Do not make a new key. Once a board has been updated over the air, `./node flash` refuses it: use `./node ota`.

## Tutorial: your first sensor node

You will build a node with a brake pressure switch on a pin and a wheel speed sensor, sending both on one channel, and
watch the decoded CAN frames in the simulator. No board is needed. Every step was run in the simulator; the output below
is what it printed (shortened with `...`).

### Step 1: start from the template

```sh
./node new brake_node
./node sim brake_node --seconds 3
```

```
[   0.000] SIM  app brake_node, node 0, drivers none, loop 10 ms, 3.0 s
[   0.000] LOG  app brake_node, node id 0
[   0.000] CAN  channel 0 "counter": count (u32), 4 bytes, DATA id 0x400
[   0.000] LOG  hello from node 0
[   1.000] LOG  sent counter 1
[   1.001] CAN  ch0 counter  count 1
[   2.000] LOG  sent counter 2
[   2.001] CAN  ch0 counter  count 2
--- sim finished: 3.000 s simulated, 300 loops of 10 ms ---
CAN ch0 counter: 2 frames, 0.7 per second
CAN descriptions: 38 frames, 12.7 per second; the receiver rebuilt 1 of 1 channels, each equal to what was registered
bus load of this node: about 0 % of a 500 kbit/s bus (app 1 frames/s, descriptions 13 frames/s, heartbeat 1 frame/s)
```

The template is in `apps/brake_node/app.c`. It already shows the idea behind everything that follows. `user_setup()`
runs once. `user_loop()` runs every 10 ms and must return quickly. The template does something once a second without
ever waiting: it asks `node_millis()` what time it is and compares it with the time of the last send. This is
**non-blocking timing**. The wrong way is `node_sleep_ms(1000)` inside `user_loop()`: the whole app would stand still for
a second, and a button or a pulse arriving in that second would be seen late. Remember the pattern: keep the time of the
last action in a variable, and act only when enough time has passed.

The lines starting with `CAN` are the simulator decoding what your node puts on the bus. The `LOG` lines are your own
`node_log()` calls. After the run it prints how many frames each channel sent.

### Step 2: read the switch and send it

Replace `apps/brake_node/app.c` with this. It has one channel with one value, the brake state, and sends it whenever the
pin changes.

```c
#include "node_api.h"

#define BRAKE_PIN  PIN_CS2

/* One row per value: name, unit, type, scale. */
static const struct node_field chassis_fields[] = {
    { "brake", "", NODE_U8, 0 },        /* 1 = pressed, 0 = released */
};

static bool brake_down;

void user_setup(void)
{
    node_channel(0, "chassis", chassis_fields, 1);
    node_pin_mode(BRAKE_PIN, NODE_INPUT_PULLUP);    /* the switch connects the pin to GND */
}

void user_loop(void)
{
    bool down = !node_pin_read(BRAKE_PIN);          /* low = pressed */

    if (down != brake_down) {
        brake_down = down;
        node_send(0, down ? 1 : 0);
        node_log("brake %s", down ? "down" : "up");
    }
}
```

Three new ideas:

- **The pin.** `PIN_CS2` is header J4 pin 9 (see [Pins](#pins)). The switch goes between that pin and GND. `NODE_INPUT_PULLUP`
  switches a resistor on inside the chip that pulls the pin up to 3.3 V, so the pin reads high when the switch is open
  and low when it is closed. That is why the code inverts the reading.
- **The `static const` table.** A channel is described by a table with one row per value. The node does not copy it, it
  keeps a pointer, so the table and the strings in it must live forever. `static const` does that. A table on the stack
  is refused with a log line.
- **Type and scale.** `NODE_U8` means the value travels as one unsigned byte, 0 to 255. Scale 0 means "1": the number you
  send is the number on the wire.

To test it you need a fake switch. Create `apps/brake_node/sim_inputs.c`. The simulator calls `sim_pin()` whenever your
code reads a pin, and your answer is the level on the pin. This one presses the switch at 1.0 s and releases it at
2.5 s, and the contacts bounce for 30 ms each time, like a real switch:

```c
/* Simulator only: the brake switch is pressed at 1.0 s and released at 2.5 s. Contacts bounce for 30 ms. */
#include "sim.h"

#define BOUNCE_MS  30U

bool sim_pin(enum node_pin pin, uint32_t ms)
{
    bool pressed;

    if (pin != PIN_CS2) {
        return true;                                /* other pins: pull-up, nothing connected */
    }
    if ((ms >= 1000U && ms < 1000U + BOUNCE_MS) || (ms >= 2500U && ms < 2500U + BOUNCE_MS)) {
        pressed = ((ms / 3U) & 1U) != 0U;           /* bouncing: flips every 3 ms */
    } else {
        pressed = ms >= 1000U + BOUNCE_MS && ms < 2500U;
    }
    return !pressed;                                /* the pull-up makes it high when not pressed */
}
```

```sh
./node sim brake_node --seconds 3
```

```
[   0.000] CAN  channel 0 "chassis": brake (u8), 1 bytes, DATA id 0x400
[   1.000] LOG  brake down
[   1.001] CAN  ch0 chassis  brake 1
[   1.010] LOG  brake up
[   1.011] CAN  ch0 chassis  brake 0
[   1.030] CAN  ch0 chassis  brake 1
[   1.030] LOG  brake down
[   2.510] CAN  ch0 chassis  brake 0
[   2.510] LOG  brake up
...
CAN ch0 chassis: 4 frames, 1.3 per second
```

The vehicle would see the brake go down, up, and down again within 30 ms. A real switch does exactly this. The next step
fixes it.

### Step 3: debounce without waiting

A new level counts only after it has stayed the same for 20 ms. You cannot do that with `node_sleep_ms(20)`; you use
`node_millis()` again and remember when the pin last changed. Changes to `app.c` (the rest stays):

```diff
-#define BRAKE_PIN  PIN_CS2
+#define BRAKE_PIN    PIN_CS2
+#define DEBOUNCE_MS  20U
 ...
-static bool brake_down;
+static bool brake_down;                             /* the debounced state: what we trust */
+static bool raw_down;                               /* what the pin said last time */
+static uint32_t raw_changed_ms;                     /* when the pin last changed */
 ...
 void user_loop(void)
 {
-    bool down = !node_pin_read(BRAKE_PIN);          /* low = pressed */
+    uint32_t now = node_millis();
+    bool down = !node_pin_read(BRAKE_PIN);          /* low = pressed */
 
-    if (down != brake_down) {
-        brake_down = down;
-        node_send(0, down ? 1 : 0);
-        node_log("brake %s", down ? "down" : "up");
+    if (down != raw_down) {
+        raw_down = down;
+        raw_changed_ms = now;                       /* it moved: start timing again */
+    }
+    if (raw_down != brake_down && now - raw_changed_ms >= DEBOUNCE_MS) {
+        brake_down = raw_down;                      /* stable for 20 ms: believe it */
+        node_send(0, brake_down ? 1 : 0);
+        node_log("brake %s", brake_down ? "down" : "up");
     }
 }
```

`now - raw_changed_ms` is an unsigned subtraction, so it stays correct when the millisecond counter wraps after 49 days.

```
[   1.050] CAN  ch0 chassis  brake 1
[   1.050] LOG  brake down
[   2.530] CAN  ch0 chassis  brake 0
[   2.530] LOG  brake up
...
CAN ch0 chassis: 2 frames, 0.7 per second
```

One press, one frame, 20 ms after the contacts settled.

### Step 4: add the wheel speed

A hall sensor on the wheel gives a pulse for each tooth. Counting pulses is fast work that must not be missed, so the
firmware does it in the background: `node_counter_begin()` starts it, and `node_counter_hz()` tells you how many pulses
per second there are now. We put speed in km/h and the pulse rate on the same channel as the brake, so the channel gets
three values. The complete `app.c` now:

```c
#include "node_api.h"

#define BRAKE_PIN       PIN_CS2         /* switch between the pin and GND */
#define WHEEL_PIN       PIN_SCK         /* hall sensor, open collector */
#define DEBOUNCE_MS     20U
#define SEND_MS         100U
#define TEETH_PER_REV   20.0f
#define TIRE_M          1.60f

/* brake 1 byte + speed 2 bytes + pulses 2 bytes = 5 of the 8 bytes a channel may have. */
static const struct node_field chassis_fields[] = {
    { "brake",  "",     NODE_U8,  0 },
    { "speed",  "km/h", NODE_U16, 0.01f },      /* 0 .. 655.35 km/h in steps of 0.01 */
    { "pulses", "Hz",   NODE_U16, 0.1f },       /* 0 .. 6553.5 Hz in steps of 0.1 */
};

static bool brake_down;                         /* debounced */
static bool raw_down;
static uint32_t raw_changed_ms;
static uint32_t last_send_ms;

static void send_chassis(void)
{
    float pulses_hz = node_counter_hz(WHEEL_PIN);
    float speed_kmh = pulses_hz / TEETH_PER_REV * TIRE_M * 3.6f;

    if (!node_send(0, brake_down ? 1 : 0, speed_kmh, pulses_hz)) {
        node_log("send failed");                /* the reason is in the log, one line before */
    }
}

void user_setup(void)
{
    if (!node_channel(0, "chassis", chassis_fields, 3)) {
        node_log("channel refused");
    }
    if (!node_pin_mode(BRAKE_PIN, NODE_INPUT_PULLUP)) {
        node_log("brake pin not available");
    }
    if (!node_counter_begin(WHEEL_PIN, 100)) {  /* ignore edges closer than 100 us */
        node_log("wheel pin not available");
    }
}

void user_loop(void)
{
    uint32_t now = node_millis();
    bool down = !node_pin_read(BRAKE_PIN);

    if (down != raw_down) {
        raw_down = down;
        raw_changed_ms = now;
    }
    if (raw_down != brake_down && now - raw_changed_ms >= DEBOUNCE_MS) {
        brake_down = raw_down;
        node_log("brake %s", brake_down ? "down" : "up");
        send_chassis();                         /* a change goes out at once */
        last_send_ms = now;
    } else if (now - last_send_ms >= SEND_MS) {
        send_chassis();
        last_send_ms = now;
    }
}
```

What is new:

- **Types and scale, again.** The speed has two decimals and never goes negative, so `NODE_U16` with scale 0.01: the
  wire carries `round(speed / 0.01)`, a number up to 65 535, and the receiver multiplies by 0.01 again. Two bytes
  instead of the four of a float. All the fields of a channel together must fit in 8 bytes: 1 + 2 + 2 = 5 here.
  The [Channels](#channels-getting-your-data-to-the-vehicle) section has the [table of types](#types).
- **Checking return values.** Every call that can fail returns `bool`. When it returns `false`, the harness has already
  written the reason into the log. Checking costs one `if`, and without it a wrong pin number looks like a sensor that
  reads zero. Step 5 shows what that looks like.
- **Sending often and on change.** The channel goes out every 100 ms, and at once when the brake changes. A channel can
  send at most once every 10 ms; if you send faster, the newest value replaces the one still waiting.

The `sim_inputs.c` now fakes both inputs. Add the wheel to the file from step 2 (the `sim_pin()` function stays as it
is). The simulator calls `sim_pulse_hz()` for a pin that you counted with `node_counter_begin()`, and generates that many
pulses per second:

```c
/* The wheel is still for 0.5 s, then speeds up by 50 Hz per second. */
float sim_pulse_hz(enum node_pin pin, uint32_t ms)
{
    if (pin != PIN_SCK || ms < 500U) {
        return 0.0f;
    }
    return (float)(ms - 500U) / 20.0f;
}
```

```sh
./node sim brake_node --seconds 3
```

```
[   0.000] SIM  app brake_node, node 0, drivers none, loop 10 ms, 3.0 s
[   0.000] LOG  app brake_node, node id 0
[   0.000] CAN  channel 0 "chassis": brake (u8), speed (u16, km/h, x0.01), pulses (u16, Hz, x0.1), 5 bytes, DATA id 0x400
[   0.100] CAN  ch0 chassis  brake 0  speed 0.00 km/h  pulses 0.0 Hz
...
[   0.800] CAN  ch0 chassis  brake 0  speed 3.48 km/h  pulses 12.1 Hz
[   0.900] CAN  ch0 chassis  brake 0  speed 4.92 km/h  pulses 17.1 Hz
[   1.001] CAN  ch0 chassis  brake 0  speed 6.41 km/h  pulses 22.2 Hz
[   1.050] LOG  brake down
[   1.050] CAN  ch0 chassis  brake 1  speed 7.34 km/h  pulses 25.5 Hz
[   1.150] CAN  ch0 chassis  brake 1  speed 8.36 km/h  pulses 29.0 Hz
...
[   2.530] LOG  brake up
[   2.530] CAN  ch0 chassis  brake 0  speed 28.65 km/h  pulses 99.5 Hz
...
--- sim finished: 3.000 s simulated, 300 loops of 10 ms ---
CAN ch0 chassis: 30 frames, 10.0 per second
CAN descriptions: 47 frames, 15.7 per second; the receiver rebuilt 1 of 1 channels, each equal to what was registered
bus load of this node: about 1 % of a 500 kbit/s bus (app 10 frames/s, descriptions 16 frames/s, heartbeat 1 frame/s)
```

That is the whole app: a debounced switch, a pulse counter, one channel. The node would send this to the vehicle ECU,
which shows the channel `chassis` in the dashboard and records it. Add `--can-log FILE` to also get the raw frames
(`time_ms id_hex data_hex`).

### Step 5: break it on purpose

A simulator is for making mistakes cheaply. Change `#define WHEEL_PIN` to `PIN_CS2`, the pin the brake already uses, and
run again:

```
[   0.000] LOG  PIN_CS2 is already used by node_pin_mode()
[   0.000] LOG  wheel pin not available
[   0.100] LOG  PIN_CS2: node_counter_begin() first
[   0.100] CAN  ch0 chassis  brake 0  speed 0.00 km/h  pulses 0.0 Hz
```

The first line is the harness telling you why `node_counter_begin()` returned `false`. The second is your own check. The
third is the harness again: you went on to read a counter that was never started. The app did not crash and sent
zeros, which is exactly the failure that is hard to see when you do not read the log. Every message you can get is
explained in [Log messages](#log-messages).

Next steps: `./node build brake_node` to check that it fits, `./node flash brake_node` to program a board, and
`./node log` to see your `node_log()` lines from the real node. Give the node a unique `APP_NODE_ID` in `app.cmake`
first if there are several nodes on the bus. The pulse counter has not been tried on a board yet (see [What has been
tested on hardware](#what-has-been-tested-on-hardware)), so check the speed against a known wheel speed before you trust it.

## The three functions

Your app is `apps/my_app/app.c`:

```c
void user_setup(void);                              /* once at power-up */
void user_loop(void);                               /* every APP_LOOP_MS */
void user_on_can(const struct node_can_msg *msg);   /* optional: a message you listen to arrived */
```

There is one more optional function, `user_on_command()`: the vehicle sent this node a command (see [Commands from the
vehicle](#commands-from-the-vehicle)). All of them run in one thread, one at a time. Your variables need no locking (background tasks are the exception, see
below).

Each period the node first calls `user_on_can()` for every message that is waiting, then `user_on_command()` for every
command that is waiting, then `user_loop()`. If your loop
takes longer than the period, the missed calls are skipped and the next one comes a full period later (no catching up).

Settings are in `apps/my_app/app.cmake`:

```cmake
set(APP_NODE_ID 0)              # 0..15, unique on the bus
set(APP_LOOP_MS 10)             # 1..1000
set(APP_DRIVERS gps bno086)     # ready-made drivers from drivers (default: none)
```

The build also accepts `-DNODE_ID=` to override the node id. A name in `APP_DRIVERS` that does not exist stops the
build and lists the drivers there are (`./node list` shows them too).

Other `.c` files in your app folder are built too. `sim_inputs.c` is only for the simulator.

## Coming from Arduino

| Arduino | Here | Note |
|---|---|---|
| `setup()` | `user_setup()` | Runs once. Register channels, set up pins and buses here. |
| `loop()` | `user_loop()` | Called every `APP_LOOP_MS` (10 ms by default), not as fast as possible. |
| `pinMode(p, INPUT_PULLUP)` | `node_pin_mode(PIN_CS2, NODE_INPUT_PULLUP)` | Pins are `PIN_SCK`, `PIN_MISO`, `PIN_MOSI`, `PIN_CS0`, `PIN_CS1`, `PIN_CS2`, not numbers. Also `NODE_INPUT`, `NODE_INPUT_PULLDOWN`, `NODE_OUTPUT`. |
| `digitalWrite(p, HIGH)` | `node_pin_write(pin, true)` | The pin must be set to `NODE_OUTPUT` first. |
| `digitalRead(p)` | `node_pin_read(pin)` | Returns `bool`. |
| `analogRead(p)` | none | The node has no analog inputs. Use an I2C or SPI ADC chip, see `examples/04_i2c_adc`. |
| `analogWrite(p, v)` (PWM) | none | There is no PWM output. |
| `delay(ms)` | `node_sleep_ms(ms)` | Only for short waits. For anything periodic use `node_millis()` as in the [Tutorial](#tutorial-your-first-sensor-node). |
| `millis()` | `node_millis()` | Same meaning. Wraps after 49 days. |
| `micros()` | none | The clock counts milliseconds. |
| `Serial.print`, `Serial.println` | `node_log("text %d", x)` | printf style, adds the newline. Read it with `./node log` or `./node sim`. It does not go out of a pin. |
| `Serial1`, `SoftwareSerial` | `node_uart_begin(baud)`, `node_uart_write()`, `node_uart_read()` | One UART: TX is `PIN_CS0`, RX is `PIN_CS1`. 8N1. Reading never waits. |
| `Wire.begin()` | `node_i2c_begin(400000)` | Header J5. 100 kHz or 400 kHz, shared by all devices. |
| `Wire.beginTransmission()`, `Wire.write()`, `Wire.endTransmission()` | `node_i2c_write(addr, data, len)` | One call sends the whole message. `node_i2c_write_reg(addr, reg, value)` writes one register. |
| `Wire.requestFrom()`, `Wire.read()` | `node_i2c_read(addr, buf, len)` | `node_i2c_read_regs(addr, first_reg, buf, len)` reads from a register. Addresses are 7-bit, as in Wire. |
| `SPI.begin()` | `node_spi_begin(cs, hz, mode)` | Once per chip. The chip select is one of `PIN_CS0`, `PIN_CS1`, `PIN_CS2`. |
| `SPI.transfer()` | `node_spi_transfer(cs, tx, rx, len)` | Sends and receives `len` bytes in one call and handles the chip select for you. Speed and mode are given in `node_spi_begin`, there is no `SPISettings`. |
| `attachInterrupt()` | `node_counter_begin(pin, min_gap_us)`, `node_counter_hz(pin)`, `node_counter_read(pin)` | For counting pulses. For anything else: read the pin in `user_loop()`, or wait for it with `node_pin_wait()` in a background task. You cannot run your own code in an interrupt. |
| `LED_BUILTIN` | `node_led(true)` | The status LED D2, not a pin number. `node_led_auto()` gives it back to the base. |
| `String`, `malloc`, `new` | none | Use `static` arrays and `char` buffers. |
| `float x = 0.5;`, `double` | `float x = 0.5f;` | Write every number with a decimal point with an `f`. See [Float, not double](#float-not-double). |

The real differences. `user_loop()` has a fixed period and the node does other work in between, so never wait in it: keep
time with `node_millis()` and come back next time (see the [Tutorial](#tutorial-your-first-sensor-node)). All pins are 3.3 V only, and J4 pin 1 is the raw
12 V battery, so a wrong wire can destroy the chip. The code is C, not C++: no classes, no `String`, no overloaded
functions, no `Serial.print(x)` that guesses the type. There is no `Serial` to a PC at all; the output of `node_log()`
goes to a buffer that `./node log` reads through the debug probe. And your data leaves the node as CAN channels, not as
text.

## Float, not double

The CPU of the node has hardware for `float` (32 bit) and none for `double` (64 bit). Every `double` calculation is done
by slow software and costs flash: about 7.5 KB of the 64 KB you may use. So the whole API uses `float`. A float has
about 7 significant digits, which is plenty for a sensor.

The trap is the plain number. In C, `0.5` is a `double` and `0.5f` is a `float`. `speed * 0.5` is a double calculation,
`speed * 0.5f` is a float one. So write `0.5f`, `0.01f`, `3.6f`, `1e-7f`, always with the `f`, and use `float` for your
variables, never `double`.

- Your app is compiled with `-fsingle-precision-constant`: a plain `0.5` in app code is turned into a float for you.
  The simulator builds your app the same way. Do not count on it: it does not change a variable you declared `double`.
- `./node check` looks into the finished firmware of every app and fails when it finds a double routine (`__aeabi_dadd`,
  `__aeabi_dmul`, ...). It says so when you pulled one in by mistake. Converting a float to a double for `node_log()` is
  allowed.
- `node_log("%f")` takes a float: C passes it as a double, the node turns it back. Cast with `(double)x` if the compiler
  warns. Precision is about 7 digits.
- For whole numbers that must be exact, use the raw calls: `node_send_raw()` and `node_get_raw()` ([Channels](#channels-getting-your-data-to-the-vehicle)).

## Recipes

| You want to | Read |
|---|---|
| Blink the LED without sleeping | `examples/01_blink` |
| Read a button, debounce, send changes | `examples/02_button` |
| Measure wheel speed from a pulse sensor | `examples/03_wheel_speed` |
| Read an analog sensor through an I2C ADC | `examples/04_i2c_adc` |
| Listen to another node, react, handle a timeout (shares a field table with 03 through a header) | `examples/05_two_nodes` |
| Use the ready IMU and GPS drivers, filter, send a peak as 16-bit integers with a scale | `examples/06_imu_gps` |
| Talk to an SPI chip with your own driver code, send 16-bit values with a scale | `examples/07_spi_thermocouple` |
| Send the vehicle's GPS and IMU on channels (and your own data next to them) | `telemetry_node` |

`telemetry_node` is the real app of the vehicle's GPS and IMU node. It starts the two drivers, decides what is due
(GPS channels per new position, IMU samples at `TELEMETRY_IMU_RATE_HZ`, status once a second) and sends ten ordinary
channels, named as `common/Inc/std_channels.h` says (see [Well-known channels](#well-known-channels) below). It also shows
the GPS fix on the LED. The driver values are integers in the units of its field tables, so it sends them as they are with
`node_send_raw()`: exact, and with no float conversion. What it sends is set in its `config.h`; a part that is switched off registers no channels.
`./node sim telemetry_node` prints every frame with its values.

Run any of them: `./node sim examples/03_wheel_speed`. Each one with a sensor has a `sim_inputs.c` that fakes it.
In the simulator you will see lines like these (a channel is printed once when you register it, then every frame
decoded with its names and units):

```
[   0.000] CAN  channel 0 "wheel": speed (f32, km/h), pulses (f32, Hz), 8 bytes, DATA id 0x401
[   0.950] CAN  ch0 wheel  speed 6.100 km/h  pulses 21.180 Hz
[   1.025] LOG  button pressed
[   3.050] LED  on
[   1.025] PIN  PIN_CS2 = high
```

## Channels: getting your data to the vehicle

A channel is a named group of 1 to 8 values that you send together. You describe it once, then send values. The vehicle
ECU learns the description from the bus, so your channel shows up and is recorded without any change anywhere else.

A complete small example, a node with a temperature sensor and a fan:

```c
#include "node_api.h"

/* One row per value: name, unit, type, scale. "static const": the node keeps pointers to this table and to the
 * strings in it, so it must not live on the stack. */
static const struct node_field engine_fields[] = {
    { "temp", "deg C", NODE_I16, 0.01f },       /* sent as a 16-bit integer in steps of 0.01 deg C */
    { "fan",  "",      NODE_U8,  0 },           /* 0 or 1; scale 0 means 1 */
};

void user_setup(void)
{
    /* channel number 0..31, name, the table, how many rows it has */
    node_channel(0, "engine", engine_fields, 2);
}

void user_loop(void)
{
    float temp_c = 87.25f;                      /* read your sensor here */

    node_send(0, temp_c, 1);                    /* one value per row, in the order of the table */
}
```

`node_send` takes any number type, turns it into a float, divides by the scale and does the rounding for you. Write float
numbers with an `f` (`87.25f`, see [Float, not double](#float-not-double)). Send when you have a new value; each channel goes out at
most once every 10 ms, and if you send faster only the newest value goes out. In the simulator the registration shows
once, then every frame decoded:

```
[   0.000] CAN  channel 0 "engine": temp (i16, deg C, x0.01), fan (u8), 3 bytes, DATA id 0x400
[   0.001] CAN  ch0 engine  temp 87.25 deg C  fan 1
```

### Types

| Type | Bytes | Range of the raw value | Use it for |
|---|---|---|---|
| `NODE_F32` | 4 | about -3.4e38 .. 3.4e38, 7 digits | any measurement, when you do not need to save bytes |
| `NODE_I32` | 4 | -2 147 483 648 .. 2 147 483 647 | big signed numbers: positions, encoder counts (send with `node_send_raw`) |
| `NODE_U32` | 4 | 0 .. 4 294 967 295 | counters, time stamps (send with `node_send_raw`) |
| `NODE_I16` | 2 | -32 768 .. 32 767 | a measurement with a scale (see below) |
| `NODE_U16` | 2 | 0 .. 65 535 | a positive measurement with a scale, counts |
| `NODE_I8` | 1 | -128 .. 127 | small signed numbers |
| `NODE_U8` | 1 | 0 .. 255 | states, flags, buttons, percent |

The scale turns the raw integer into the physical value: physical = raw x scale. The range you can send is the raw range
times the scale, and the smallest step is the scale. `{ "temp", "deg C", NODE_I16, 0.01f }` sends -327.68 .. 327.67 in
steps of 0.01. A value outside the range is limited to the end of the range (it does not wrap around), and a value
between two steps is rounded to the nearest one.

Use `NODE_I16` or `NODE_U16` with a scale when you know the range and the step you need. All the values of a channel
must fit in 8 bytes together, and 4 floats do not: 4 x i16 do. Fewer bytes also means less load on the bus. Use `NODE_F32`
when the range is wide or unknown, and an integer type with scale 0 for counts and states. If the fields need more than
8 bytes, the node refuses the channel and the log lists the sizes: use a smaller type with a scale, or split it into two
channels.

### Exact whole numbers: node_send_raw

A float holds whole numbers exactly only up to 16 777 216 (2^24). A latitude in 1e-7 degrees (up to 900 000 000) or the
milliseconds of a day (up to 86 400 000) do not fit, and `node_send` would round them. For these, send the raw integers
yourself with `node_send_raw`. The scale is not applied, the value goes on the wire as it is:

```c
static const struct node_field pos_fields[] = {
    { "lat", "deg", NODE_I32, 1e-7f },          /* the wire carries 1e-7 degrees; the scale tells the receiver */
    { "lon", "deg", NODE_I32, 1e-7f },
};

void user_loop(void)
{
    int32_t lat_e7 = 473456789;                 /* 47.3456789 degrees, exactly */
    int32_t lon_e7 = -1223456789;

    node_send_raw(1, lat_e7, lon_e7);           /* one raw integer per row, no scale */
}
```

The values are `int64_t` inside, so every `NODE_I32` and `NODE_U32` number is exact, with no cast. A value outside the range
of the type is limited, like in `node_send`. Use it for any field that is an integer already: counters, ADC counts, a
driver's integer units. Do not use it on a `NODE_F32` field (the integer is converted to a float): send floats with
`node_send`. The receiver reads a field with `node_get_raw` (exact integer) or `node_get` (the float value).

### Rules

All of them are checked. A mistake gives `false` and one line in the log that says what to change (`./node sim` shows
the same line). The lines are in [Log messages](#log-messages).

- Channel numbers 0 to 31, each used once on your node. Names are unique on your node too.
- Channel name: 1 to 15 characters. Field name: 1 to 11, unique in the channel. Unit: 0 to 7 (`""` for none). Only
  printable ASCII, no `"` and no `\`.
- 1 to 8 fields, 8 bytes in total.
- The table and every string in it are not copied. Make the table `static const` and write the names as string literals.
  A table or a name on the stack is refused.
- Register in `user_setup()` (later is allowed). Calling `node_channel()` again for the same channel with the same content
  is fine, with different content it is refused. Send only after registering.
- `node_send` and `node_send_raw` need exactly one value per field.
- A node that has registered a channel says so in its heartbeat (`CAN_CAP_USER`).
- If you change what a channel means, give it another name. When a node starts with new firmware, the vehicle forgets
  what it learned from the old one.

IDs, in case you watch the bus with an adapter: data is `0x400 | channel << 4 | node id`. Node 3, channel 2 is
`0x400 | 0x20 | 0x3 = 0x423`. The descriptions go on `0x700 | node id`, the lowest priority. The node sends them by
itself, quickly at first (one piece every 20 ms for two rounds) and then slowly (every 100 ms), and only when no data is
due, so a description never delays your data. If you send so much that data is due in every millisecond, no description
fits in, and the vehicle cannot name your channels: the simulator tells you. The wire format is in
`common/Inc/can_channels.h`. `./node sim <app> --can-log FILE` writes every frame to a file, one per line:
`time_ms id_hex data_hex`.

### Well-known channels

The dashboard and the recorder do more than list a channel when its name and field names are the ones in
`common/Inc/std_channels.h`: `gps_pos` and `gps_vel` and `gps_fix` draw the map and the GPS card, `imu_quat` the horizon,
`imu_acc` / `imu_lin` / `imu_gyro` / `imu_peak` / `imu_stat` the motion charts, and the recorder takes the date from
`gps_time`. They are found by name on any node and with any channel number, so a second GPS node works too. The header
lists every name, field, unit and the recommended type and scale. If you register one of these names, use exactly its
fields. `apps/telemetry_node` sends all ten and is the model for your own app. Your other channels need no entry
anywhere.

### What happens on the vehicle

The vehicle ECU listens to all nodes. It collects the descriptions, learns each channel by node and name, and keeps the
latest values. The channel then appears in the dashboard's Sensors view, and the SD recorder writes its values. You change
nothing there. Data that arrives before its description is kept raw until the description is known.

### Listening to other nodes

```c
node_can_listen(1, 0);                              /* in user_setup(): node 1, its channel 0. At most 8 */

void user_on_can(const struct node_can_msg *msg)    /* msg->from_node, msg->channel, msg->data */
{
    speed_kmh = node_get(wheel_fields, 2, msg->data, 0);   /* the value in field 0, in physical units */
}
```

`node_get(fields, count, data, index)` reads value number `index` with the same table the sender used and gives a
`float`. `node_get_raw` gives the integer on the wire, exact (use it for a `NODE_I32` or `NODE_U32` that a float cannot
hold). So put the table
(and the channel number) in a header that both apps include: then the two can never disagree. `examples/03_wheel_speed`
and `examples/05_two_nodes` do this with `wheel_channel.h`. `node_get_f32`, `node_get_i32` and `node_get_i16` read the
raw bytes without a table. You cannot listen to your own node id, and messages you did not ask for are never delivered.
Up to 15 received messages can wait on the board (16 in the simulator) for the next `user_on_can()` round; more are dropped and the log says so.

## Commands from the vehicle

A command is how the vehicle tells a node to do something: set a motor speed, switch a relay, change a setting. It
is 8 data bytes on one of 16 command channels, 0 to 15. It goes from the vehicle ECU to one node (the node id is in the
CAN ID). It is the opposite way round to a channel: a channel carries your data to the vehicle, a command carries a
request to you. The base firmware lets only the commands for your node id through. You do not call
`node_can_listen()` for them.

You write one function to receive them:

```c
static const struct node_field motor_cmd[] = { { "speed", "", NODE_F32, 0 } };   /* one float: -1 .. 1 */
static float commanded;

void user_on_command(const struct node_command *cmd)    /* cmd->channel 0..15, cmd->data 8 bytes */
{
    if (cmd->channel == 0) {
        commanded = node_get(motor_cmd, 1, cmd->data, 0);
    }
}
```

It runs in the app thread, right before `user_loop()`, like `user_on_can()`, so your variables need no locking. Up to 7
commands can wait for the next round; more are lost and the log says so.

**The data is packed like a channel.** The fields are one after the other, little endian, unused bytes 0. So you decode
them with `node_get()` and a field table, and the sender uses the same table to pack them. The vehicle `cmd` service does
not know your table: you give it the 8 bytes as 16 hex digits. `0000803f00000000` is the float 1.0 followed by 4 zero
bytes.

**A command is sent once.** It is not acknowledged and not repeated. A sender that needs the node to keep doing
something (keep the motor turning) sends the command again and again, for example 20 times a second. The node then has
to treat a command that stops coming as "stop". That is the deadman pattern, and `node_command_age_ms(channel)` is
made for it:

```c
void user_loop(void)
{
    if (node_command_age_ms(0) > 500) {         /* no command on channel 0 for 500 ms, or never */
        stop_the_motor();
    }
}
```

`node_command_age_ms()` gives the milliseconds since the last command on that channel. It gives `UINT32_MAX` if there has
been none since power-up, or if the channel is not 0 to 15. So "age is more than the timeout" also means stop before the
first command. Always do this for anything that moves or heats. A lost radio link or a crashed laptop must never leave a
motor running.

**How to send one.** On the vehicle ECU there is a UDP service on port 4210. The line is `cmd <node> <channel> <16 hex
digits>`. From a PC on the vehicle network:

```sh
echo -n "cmd 2 0 0000803f00000000" | nc -u -w1 192.168.1.51 4210      # node 2, channel 0, speed 1.0
echo -n "cmd 2 0 000000bf00000000" | nc -u -w1 192.168.1.51 4210      # speed -0.5
```

The ECU repo has `tools/node_cmd.py`, which packs the values and repeats the command for you. See the ECU repo README for
its options. The node only takes commands if its app defines `user_on_command()`: the heartbeat then has the capability
bit `CAN_CAP_CMD`, so the ECU knows. The wire format is in `common/Inc/can_proto.h`, "Node commands".

To try your app without a vehicle, define `sim_command()` in `sim_inputs.c`. It is asked once per loop and returns the
command to deliver (see [Testing without a board](#testing-without-a-board)). `examples/08_pwm_command` does this.
Commands have not been tried on a real node yet.

## Pins

| Header | Pin | Signal | Free for | Taken by the ready drivers |
|---|---|---|---|---|
| J4 | 1 | 12 V battery (raw) | nothing: never connect it to a node pin | |
| J4 | 2, 10 | GND | | |
| J4 | 3 | 3V3 | | |
| J4 | 4 | SCK (`PIN_SCK`, PB3) | pin, counter, SPI clock (no PWM) | |
| J4 | 5 | MISO (`PIN_MISO`, PB4) | pin, counter, PWM, SPI data in | `bno086`: RST, an output |
| J4 | 6 | MOSI (`PIN_MOSI`, PB5) | pin, counter, PWM, SPI data out | `bno086`: INT, an input with pull-up |
| J4 | 7 | CS0 (`PIN_CS0`, PB6) | pin, counter, PWM, SPI chip select, UART TX | `gps`: UART TX |
| J4 | 8 | CS1 (`PIN_CS1`, PB7) | pin, counter, PWM, SPI chip select, UART RX | `gps`: UART RX |
| J4 | 9 | CS2 (`PIN_CS2`, PB8) | pin, counter, PWM, SPI chip select | |
| J5 | 1 | 3V3 | | |
| J5 | 2, 3 | SDA, SCL | I2C (its own pins: no conflict with J4) | `bno086`: I2C at 400 kHz |
| J5 | 4 | GND | | |

- All pins are 3.3 V only. Never connect 5 V or 12 V. J4 pin 1 is the raw battery voltage.
- Every pin is free until something claims it: `node_pin_mode()`, a pulse counter, PWM, SPI (the three data pins and a
  chip select) or the UART (CS0 and CS1). Claiming a pin that something else uses gives `false` and a log line like
  `PIN_CS0 is already used by the UART`. Fix it by choosing other pins or dropping the other use.
- `node_pin_mode()` may change a pin you already set up with `node_pin_mode()`.
- There are no analog inputs. Use an I2C or SPI ADC (see example 04, it also shows a voltage divider).
- `node_counter_begin/_hz/_read`: counts pulses in the background (pull-up on, falling edges).
- `node_pwm_begin(pin, hz)` and `node_pwm_write(pin, duty)`: PWM for motors, LEDs and servos, see [PWM](#pwm-motors-leds-servos).
- `node_i2c_begin(100000)` or `400000`. All devices on the bus share the speed. 7-bit addresses.
- `node_spi_begin(cs, hz, mode)` once per chip. Each chip has its own speed (10 kHz to 1 MHz) and mode 0..3.
- `node_uart_begin(baud)`: 8N1, 1200 to 921600 baud. Reading never waits: bytes wait in a 512 byte ring buffer for you
  (511 of them fit, see [Is it fast enough](#is-it-fast-enough)).

## PWM: motors, LEDs, servos

PWM is a square wave with a fixed frequency. The duty is the fraction of each period that the pin is high: 0.25 means
high for a quarter of the time. A motor, an LED or a heater sees the average, so the duty sets its power. A hardware
timer makes the wave, so your app only sets the duty. Start a pin once, then change the duty as often as you want:

```c
void user_setup(void) { node_pwm_begin(PIN_CS0, 1000); }          /* 1 kHz on PB6, starts at duty 0 (low) */
void user_loop(void)  { node_pwm_write(PIN_CS0, 0.25f); }         /* 0.0 .. 1.0 */
```

Five of the six J4 pins can do it. Each one is the output of a timer:

| Pin | Pad | Timer | Shares its frequency with |
|---|---|---|---|
| `PIN_MISO` | PB4 | TIM1 channel 2 | `PIN_CS1` |
| `PIN_CS1` | PB7 | TIM1 channel 1 | `PIN_MISO` |
| `PIN_MOSI` | PB5 | TIM3 channel 2 | `PIN_CS0` |
| `PIN_CS0` | PB6 | TIM3 channel 3 | `PIN_MOSI` |
| `PIN_CS2` | PB8 | LPTIM2 channel 1 | nobody |
| `PIN_SCK` | PB3 | none | no PWM on this pin |

- **Two pins on the same timer have the same frequency.** The second `node_pwm_begin()` with another frequency fails and
  the log says which pin set it. The same frequency is fine, and each pin has its own duty. Pins on different timers
  are free of each other.
- **Frequency:** 1 Hz to 100 kHz (30 Hz to 100 kHz on `PIN_CS2`, its counter is too short for less). The timer counts the
  250 MHz clock. The node picks the prescaler that gives the most steps, so the duty has up to 65535 steps (12500 at
  20 kHz, 2500 at 100 kHz). Duty 0 (always low) and duty 1 (always high) are exact. The real frequency can be a tiny bit
  off the one you ask for.
- **A new duty is loaded at the end of the current period,** so a pulse is never cut short. At 20 kHz that is 50 us. At
  1 Hz it can take a second. A write is a few register writes: calling it every loop is fine.
- **The pin is then used by PWM alone.** The pin calls, the counter, SPI and the UART refuse it, and PWM refuses a pin they
  use. The log names who has it. SPI needs `PIN_SCK`, `PIN_MISO` and `PIN_MOSI`, so a PWM on `PIN_MISO` or `PIN_MOSI` rules
  SPI out.
- **Current:** a pin gives a few mA. Drive a motor, a big LED or a servo supply through a driver or a transistor.

### A DC motor on a DRV8871

The DRV8871 is a small H-bridge (up to 3.6 A). It has two inputs, IN1 and IN2, and no enable pin:

| IN1 | IN2 | Motor |
|---|---|---|
| PWM | low | forward, speed = duty |
| low | PWM | reverse, speed = duty |
| low | low | coast (spins down freely) |
| high | high | brake (shorts the motor) |

Wire IN1 to `PIN_CS2` (J4 pin 9) and IN2 to `PIN_CS1` (J4 pin 8), the driver's supply to the motor battery, and the
grounds together. Keep the other input at duty 0 while you PWM one, and switch the side that goes off first:

```c
#define IN1  PIN_CS2
#define IN2  PIN_CS1

void user_setup(void)
{
    node_pwm_begin(IN1, 20000);                 /* 20 kHz is above what you can hear */
    node_pwm_begin(IN2, 20000);                 /* different timers, so the frequencies need not match */
}

void drive(float speed)                         /* -1 (full reverse) .. 1 (full forward) */
{
    if (speed > 0.0f) {
        node_pwm_write(IN2, 0.0f);
        node_pwm_write(IN1, speed);
    } else {
        node_pwm_write(IN1, 0.0f);
        node_pwm_write(IN2, -speed);
    }
}
/* Brake: node_pwm_write(IN1, 1.0f); node_pwm_write(IN2, 1.0f); */
```

`examples/08_pwm_command` is this driver with the speed taken from a command, and a 500 ms deadman. PWM has not been tried
on a real node yet: the first time, run the motor without a load and look at the pins with a scope.

## Drivers

A driver is code that talks to one chip with the node calls. The firmware does not know it exists. That is why a GPS or
an IMU is no different from the sensor you write yourself. A driver includes only `node_api.h` and the standard
library: no HAL, no ThreadX.

### Using a ready driver

Two are in `drivers`. Add them to `app.cmake`, include the header, start them in `user_setup()`:

```cmake
set(APP_DRIVERS gps bno086)
```

```c
#include "gps.h"
#include "bno086.h"

void user_setup(void) { gps_begin(); bno086_begin(50); }

void user_loop(void)
{
    struct gps_data g;
    struct bno086_data imu;

    gps_poll();                            /* the GPS driver works inside your loop: call it every time */
    if (gps_read(&g)) { /* g.lat_deg, g.lon_deg (floats, about 0.5 m), g.speed_mps ... */ }
    if (bno086_read(&imu)) { /* imu.accel[3], imu.linear_accel[3], imu.gyro[3] */ }
}
```

| Driver | Chip | Takes | Calls |
|---|---|---|---|
| `gps` | MTK3339 GPS receiver, 9600 baud | the UART: `PIN_CS0`, `PIN_CS1` | `gps_begin`, `gps_poll` in every `user_loop`, `gps_read` (false = no fix in the last 3 s), `gps_get_snapshot` (integer units) |
| `bno086` | BNO086 IMU | I2C at 400 kHz, `PIN_MISO` (reset), `PIN_MOSI` (interrupt), one background task named `imu` | `bno086_begin(rate_hz)` (1..100), `bno086_read` (false = not running yet), `bno086_get_snapshot` |

The headers have all the details. `examples/06_imu_gps` uses both. The `bno086` driver runs in a background task
because the chip is slow and needs waits. You do not see that in your code. It also switches the "I2C: no answer" log
lines off for the whole bus (`node_i2c_log_errors(false)`), because the chip does not answer while it is busy.

### Writing your own

Put the driver in your app folder (any `.c` file there is built, see `examples/07_spi_thermocouple`). If other apps
should share it, make `drivers/<name>/<name>.c` and `<name>.h` and list it in `APP_DRIVERS`.

A small I2C driver for an LM75 temperature sensor (address 0x48, the temperature is in register 0, 0.125 C per step,
11 bits, most significant byte first):

```c
#include "node_api.h"

#define LM75_ADDR   0x48

bool lm75_begin(void)
{
    return node_i2c_begin(100000);          /* the bus is shared: use one speed that all your chips accept */
}

bool lm75_read(float *celsius)
{
    uint8_t reg[2];

    if (!node_i2c_read_regs(LM75_ADDR, 0x00, reg, 2)) {
        return false;                       /* the reason is in the log */
    }
    *celsius = (float)((int16_t)((reg[0] << 8) | reg[1]) >> 5) * 0.125f;   /* signed: cold gives negative */
    return true;
}
```

Rules for a driver:

- Include only `node_api.h`. Keep its state in `static` variables.
- Do not wait in a loop. Either offer a function the app calls often (like `gps_poll()`), or start a background task
  (see below) if the chip needs long waits.
- Check every return value. Every call that fails explains itself in the log.
- Claim the pins in the `begin` function, so a clash shows up at start-up, not later.
- Give the driver a model of the chip for the simulator, so it can be tested without a board (see [Testing without a
  board](#testing-without-a-board)).

## Testing without a board

`./node sim <app>` runs your real code on your PC: your app, your drivers and the real harness logic. Only the world
around it is fake: the pins, the I2C and SPI chips, the serial device, the other nodes on the bus. Time is virtual, so a
run takes a moment. Options: `--seconds N` (default 5), `--can-log FILE` (every frame, one per line).

You describe the fake world in `apps/<your app>/sim_inputs.c`. It is built only for the simulator, never into the
firmware. Define only the hooks you need; each has a default. The full descriptions are in `harness/sim/sim.h`.

| Hook | What it fakes | Default |
|---|---|---|
| `sim_pin(pin, ms)` | the level of an input pin | high with a pull-up, else low |
| `sim_pulse_hz(pin, ms)` | the pulse rate on a pin counted with `node_counter_begin()` | 0 |
| `sim_i2c(addr, tx, ntx, rx, nrx)` | an I2C device (example 04) | nobody there, a NACK |
| `sim_spi(cs, tx, rx, len)` | an SPI chip (example 07) | no chip: reads give 0xFF |
| `sim_uart(ms, out, max)`, `sim_uart_tx(data, len)` | a serial device: what it sends, and what the app sent | nothing |
| `sim_every_ms(ms)` | a script, called once per simulated millisecond | nothing |
| `sim_can_inject(from_node, channel, data)` | another node sends a message (call it from `sim_every_ms`) | not used |
| `sim_pin_mode(pin)`, `sim_pin_output(pin, &level)` | read back what the app set on a pin | |
| `sim_command(ms, &cmd)` | a command from the vehicle, once per loop: return true and fill `cmd` (example 08) | none |
| `sim_pwm_duty(pin)` | read back the duty the app set on a PWM pin, to model a motor (call it from `sim_every_ms`) | |

An app that listens to another node, tested with no second node. The app lights the LED above 10 km/h when node 1 sends
its speed on channel 0:

```c
/* app.c */
#include "node_api.h"

/* The table of the sender (node 1, channel 0). In a real project it lives in a shared header. */
static const struct node_field wheel_fields[] = {
    { "speed", "km/h", NODE_U16, 0.01f },
};

void user_setup(void)
{
    node_can_listen(1, 0);                          /* node 1, channel 0 */
}

void user_loop(void)
{
}

void user_on_can(const struct node_can_msg *msg)
{
    float speed = node_get(wheel_fields, 1, msg->data, 0);

    node_led(speed > 10.0f);                        /* LED on above 10 km/h */
    node_log("wheel speed %.1f km/h", (double)speed);
}
```

```c
/* sim_inputs.c: node 1 sends its speed every 500 ms, rising by 5 km/h each time. */
#include "sim.h"

void sim_every_ms(uint32_t ms)
{
    if (ms > 0U && ms % 500U == 0U) {
        uint8_t data[8] = { 0 };
        uint32_t raw = ms;                          /* speed = ms / 100 km/h, in steps of 0.01 */

        data[0] = (uint8_t)(raw & 0xFFU);           /* u16, little endian */
        data[1] = (uint8_t)(raw >> 8);
        sim_can_inject(1, 0, data);
    }
}
```

```
[   0.000] SIM  app wheel_listener, node 0, drivers none, loop 10 ms, 2.2 s
[   0.000] LOG  app wheel_listener, node id 0
[   0.500] LED  off
[   0.500] LOG  wheel speed 5.0 km/h
[   1.000] LOG  wheel speed 10.0 km/h
[   1.500] LED  on
[   1.500] LOG  wheel speed 15.0 km/h
[   2.000] LOG  wheel speed 20.0 km/h
```

`sim_can_inject` takes the raw 8 bytes of the frame, laid out as the channel's fields say. A message is delivered only if
the app called `node_can_listen()` for it.

Commands from the vehicle are tested the same way. `sim_command()` is asked once per loop. It fills the command and
returns true to deliver it: the app gets it in `user_on_command()`, and `node_command_age_ms()` counts from then. With
`--can-log` the command is written as the frame the ECU would send (ID `0x300 | channel << 4 | node`). Silence is a
feature: stop returning true, and the app's deadman must stop the motor (example 08 does exactly this). The simulator
stores the duty of a PWM pin and checks the same rules as the board (pins, shared timer frequency, range). It does
not make a wave: read the duty with `sim_pwm_duty()`.

For a chip of your own, put the model in `sim_i2c()`, `sim_spi()` or `sim_uart()` and run your driver against it. For
I2C and the UART your hook is asked first; a device model gets the call when it does not answer. A driver in
`drivers/<name>/` can bring its model as `sim_device.c`, which registers itself with `sim_device_add()`. It is built
into the simulator when the app lists the driver, never into the firmware. The two ready drivers have one, written from
the chip's data, not from the driver code.

The simulated BNO086 can misbehave, to test the driver's recovery: `SIM_BNO=absent ./node sim telemetry_node`
(nobody on the bus), `SIM_BNO=nack` (random NACKs), `SIM_BNO=dies` (stops at 3 s until a hardware reset).
`./node check` runs all three.

What the simulator does not do: I2C and SPI calls take no simulated time (on the board they do, see [Is it fast enough](#is-it-fast-enough)),
it never makes an I2C bus error, and it does not crash. A loop that is on time in the simulator can still be late on the
board.

## Background tasks and node_lock

`user_loop()` must come back quickly. Some chips are slow: a conversion takes 100 ms, a status flag must be polled. You
could write a state machine in `user_loop()`. Or you start a task: a second function that runs next to `user_loop()`
and may sleep as long as it likes.

```c
static void slow_sensor(void)               /* a task: loops forever, sleeps a lot */
{
    for (;;) {
        start_conversion();
        node_sleep_ms(100);                 /* user_loop() runs while this sleeps */
        float value = read_result();
        node_sleep_ms(400);
    }
}

void user_setup(void) { node_task_start("sensor", slow_sensor); }
```

- At most 2 tasks (`NODE_TASKS_MAX`). Each has a 2 KB stack. Start them in `user_setup()`.
- A task must call `node_sleep_ms()` or `node_pin_wait()` regularly. Both give the processor to the others.
- `user_loop()` always goes first. A task runs when `user_loop()` is done or sleeping. Two tasks share the time.
- In the simulator the tasks also run one at a time, in a fixed order, so the output is the same on every run.

**The problem.** A task and `user_loop()` take turns in the middle of their work. Suppose the task updates two
variables with a sleep in between, and `user_loop()` reads them in that moment: it sees the new `x` with the old `y`.
Wrap every place where the shared values are written and every place where they are read in `node_lock()` and
`node_unlock()`. Only one piece of code can hold the lock at a time. The other waits.

```c
static struct { float x, y; } latest;       /* shared with the task */

/* in the task */
float x = read_x();                         /* the slow part, outside the lock */
float y = read_y();
node_lock();
latest.x = x;
latest.y = y;
node_unlock();

/* in user_loop() */
node_lock();
float x = latest.x, y = latest.y;
node_unlock();
```

**The typical mistake.** Sleeping or waiting while you hold the lock:

```c
node_lock();
latest.x = read_x();                        /* read_x() sleeps inside: user_loop() waits for the lock all that time */
node_unlock();
```

`user_loop()` then stops for as long as the task sleeps, and your loop runs late. Keep the locked part short and never
call `node_sleep_ms()`, `node_pin_wait()` or a slow driver call in it. The simulator logs it:
`node_sleep_ms() while holding node_lock(): everybody who needs the lock waits. Call node_unlock() first`.

The second mistake is forgetting the lock on one side. The result is a value that is wrong once in a thousand reads,
which is the worst kind of bug. Lock in both places, or use a variable that holds one 32-bit value (that one is never
torn).

## Is it fast enough?

The numbers an app author needs. All of them are read from the firmware source; the bus times are computed from the bus
speed and are approximate (add some software overhead).

**The loop.**

- `user_loop()` is called every `APP_LOOP_MS` (1 to 1000 ms, default 10). The time is kept with a 1 kHz tick, so
  `node_millis()` has a resolution of 1 ms.
- If a call takes longer than the period, the next call comes one full period after it ended. Missed calls are not made
  up. A loop that is regularly late runs slower than you set, not faster in bursts.
- Each period `user_on_can()` runs for every waiting message first, then `user_loop()`. A slow `user_on_can()` makes the
  loop late too.
- Stuck: if one call of your code (`user_setup()`, `user_loop()` or `user_on_can()`) runs more than 2 s without sleeping
  or returning, the LED shows 3 blinks and the log says `app stuck`. A call to `node_sleep_ms()` or `node_pin_wait()`
  starts the 2 s again. On the board `user_setup()` is covered too, the simulator does not warn about it.

**CAN.**

- Each channel goes out at most once every 10 ms. The node sends at most one data frame per millisecond, all channels
  together.
- At most 8 channels can be listened to. Up to 15 received messages (16 in the simulator) can wait between two loops. More are lost and the
  log says `CAN receive queue full`.

**I2C** (header J5). A byte takes 9 clock periods (8 bits and the acknowledge). A register read sends the address and the
register number, then the address again, then reads. About, without software overhead:

| Call | At 100 kHz | At 400 kHz |
|---|---|---|
| `node_i2c_read_regs`, 2 bytes (a temperature) | 0.5 ms | 0.1 ms |
| `node_i2c_read_regs`, 6 bytes | 0.8 ms | 0.2 ms |
| `node_i2c_read_regs`, 32 bytes | 3.2 ms | 0.8 ms |
| `node_i2c_read_regs`, 128 bytes | 12 ms | 3 ms |
| `node_i2c_write`, 2 bytes | 0.3 ms | 0.07 ms |

A device may hold the clock line (clock stretching). A transfer then waits for it, up to 150 ms, and then fails. After a
bus error the node resets the bus, which can take up to about 200 ms more while it waits for a stretching device. So one
bad I2C call can take a third of a second, well below the 2 s stuck limit but long for a 10 ms loop. The bus is shared:
while one thread uses it, the others wait for it.

**SPI** (header J4). The node generates the clock itself, bit by bit. A byte takes about 8 / hz seconds, and the speed you
give is a maximum. At 1 MHz 4 bytes take about 0.03 ms and 16 bytes about 0.13 ms. At 100 kHz 4 bytes take about 0.3 ms
and 16 bytes about 1.3 ms. At the lowest speed, 10 kHz, one byte takes 0.8 ms. The call returns when the transfer is done.

**UART** (header J4). A byte is 10 bits on the wire: 1 start, 8 data, 1 stop. `node_uart_write()` waits until
everything is sent, so it takes about len x 10 / baud: at 9600 baud 1.04 ms per byte (a 20 byte command takes 21 ms), at
115200 baud 0.09 ms per byte (100 bytes take 8.7 ms). `node_uart_read()` never waits.

The receive buffer has 512 slots and holds up to 511 bytes. Bytes that arrive when it is full are lost and counted in
`node_uart_errors()`. How long you can stay away from reading: 511 bytes at 9600 baud arrive in about 0.5 s, at 115200
baud in about 44 ms, at 921600 baud in about 5.5 ms. Read in every `user_loop()` and you are safe at any speed with a
10 ms loop.

**Log.** The log buffer on the board holds 2 KB, about 20 lines. Older lines are overwritten when the app logs more than
that between two reads of `./node log`. A line is cut at 119 characters.

## All the calls

Everything is in `harness/Inc/node_api.h`, with a comment on each. `./node docs` opens the same text as a searchable
reference with an example per call (see the top of this guide). A call that can fail returns `bool`, and on `false` the
reason is in the log.

| Group | Calls |
|---|---|
| Your functions | `user_setup`, `user_loop`, `user_on_can`, `user_on_command` |
| Time | `node_millis`, `node_sleep_ms` |
| Log | `node_log` (like printf: `%d %u %x %c %s %f`, width, precision; `%f` is a float, 7 digits) |
| LED | `node_led`, `node_led_auto` |
| CAN send | `node_channel`, `node_send` (`node_send_values`), `node_send_raw` (`node_send_raw_values`), `struct node_field`, `enum node_type` |
| CAN receive | `node_can_listen`, `node_get`, `node_get_raw`, `node_get_f32`, `node_get_i32`, `node_get_i16`, `node_id`, `struct node_command`, `node_command_age_ms` |
| Pins | `node_pin_mode`, `node_pin_write`, `node_pin_read`, `node_pin_wait` |
| Pulse counter | `node_counter_begin`, `node_counter_read`, `node_counter_hz` |
| PWM (header J4) | `node_pwm_begin`, `node_pwm_write` |
| I2C (header J5) | `node_i2c_begin`, `node_i2c_write`, `node_i2c_read`, `node_i2c_write_reg`, `node_i2c_read_regs`, `node_i2c_last_error`, `node_i2c_log_errors` |
| SPI (header J4) | `node_spi_begin`, `node_spi_transfer` |
| UART (header J4) | `node_uart_begin`, `node_uart_write`, `node_uart_read`, `node_uart_errors` |
| Background tasks | `node_task_start`, `node_lock`, `node_unlock` |

## Rules

- Give every node on the bus a unique `APP_NODE_ID`.
- Never loop forever and never wait for long in `user_loop()`. Use `node_millis()` to time things (example 01).
  `node_sleep_ms()` is fine for short waits, such as waiting for an ADC. For long waits use a task.
- No `malloc`. Make big arrays `static`: the app stack is only 3 KB and a task stack 2 KB.
- Use `node_sleep_ms()`, not `HAL_Delay()`.
- Do not edit `Core/` or `harness/`. If you need something they do not offer, ask the firmware lead.
- Return values: check them while you develop. `false` always has a reason in the log.

## RAM and flash

The node has 32 KB of RAM and the app image may use 64 KB of flash (the other half holds the update). `./node build`
prints what you use. Roughly:

- The base firmware with ThreadX and an empty app: about 15 KB of RAM, 31 KB of flash.
- The app thread stack: 3 KB. Inside, `user_setup()`, `user_loop()`, `user_on_can()` and everything they call must fit.
- Each background task: 2 KB of stack. The memory is only there if an app starts a task.
- The UART buffer: 512 bytes.
- Channels: about 1.4 KB of RAM for 32 of them (12 bytes to register one, 16 for its latest value, descriptions are
  made on the fly and never stored). Flash: about 5 KB more in an app that uses channels
  (single precision floating point and the checks; no double math, see [Float, not double](#float-not-double)). The harness is built for size (`-Os`) in every build type.
- The two ready drivers with their tasks and buffers add about 5 KB of RAM and 18 KB of flash.

A stack overflow resets the node and the log says so, with the name of the thread or task. Make big local arrays
`static`.

## LED (D2)

| Pattern | Meaning |
|---|---|
| Your own, with `node_led()` | The app owns the LED. `node_led_auto()` gives it back. |
| Mostly on (900 ms on, 100 ms off) | Base, running |
| 5 Hz fast blink | CAN failed to start |
| 3 short blinks, pause | Safe mode, or the app is stuck |

The base knows no GPS: `telemetry_node` shows its GPS fix on the LED itself with `node_led()` (500 / 500 ms without a
fix, 900 / 100 ms with one). A fault pattern overrides your `node_led()`. When it ends, the LED goes back to what your
app asked.

## When the app crashes or hangs

- Stuck: if your code is running for more than 2 s without sleeping or returning, the LED shows 3 blinks and the log says
  `app stuck: user_loop() has not returned for 2 s`. The base keeps running.
- Crash (HardFault, stack overflow, watchdog): the node resets and the log starts with
  `last reset: HardFault in thread "app" pc=0x... ` (a task has its own name). `./node log` then prints the function and line.
- Three crashes in a row: **safe mode**. The base runs, your app does not, and the log says so. Fix the app and flash
  again, or press reset to try once more. A run that lasts longer than 30 s starts the count again.
- Crash recovery and safe mode have not been tried on a board yet (see [What has been tested on hardware](#what-has-been-tested-on-hardware)).

## Escape hatch

The harness is built on STM32 HAL and ThreadX. Your app can include `main.h` or `tx_api.h` and call them
directly if the API has a gap (a second timer, a DAC). You then own the consequences: the harness does not know about
pins or peripherals you take behind its back. Ask the firmware lead first. A driver in `drivers` never does
this: it stays on `node_api.h`, so the simulator can run it.

## Log messages

Paste the line you got into the search box of `./node docs`, or look it up here. The text is as in the source, with
example values where the source prints a number or a name. The board and the simulator print the same lines, except
where a table says otherwise. On the board each line starts with the time (`[    1.025] `), in the simulator with the
time and `LOG`. `./node log` shows the last 2 KB of the log.

Two things help when reading it. A mistake in a fast loop does not flood the log: the channel and send messages come at
most once per second per channel, the pin warnings once per pin, and the I2C messages at most once per second. So a line
you see once may be happening every loop. And the line is the first thing to read: when a call returned `false`, the
reason is the line just before your own message.

### Channels and sending

| Message | Why | What to do |
|---|---|---|
| `node_channel: channel 40 does not exist, use 0 to 31` | The channel number is above 31. | Use 0 to 31. |
| `node_channel 0: the name is NULL` (or `the field table is NULL`) | A NULL pointer was passed. | Pass a string literal and the table. |
| `node_channel 0: a channel needs 1 to 8 fields, you gave 0` | The field count is 0 or more than 8. | Pass the number of rows in the table, 1 to 8. |
| `node_channel 0: the name is not in static memory (on the stack?). Use a string literal like "wheel"` | The channel name is in RAM that may change, for example a local array. | Write the name as a string literal. |
| `node_channel 0: the field table is not static (on the stack?). Declare it "static const struct node_field fields[]"` | The table is a local variable. The node keeps a pointer to it. | Declare the table `static const` outside any function. |
| `node_channel 0: the channel name is longer than 15 characters` | The channel name is too long. Field names have a limit of 11 and units of 7, the line then says `the name of field 1` or `the unit of field 1`. | Shorten it. |
| `node_channel 0: the channel name is empty` | A channel name or field name has no characters. Units may be empty. | Give it a name. |
| `node_channel 0: the channel name has a character that is not allowed (position 4). Use printable ASCII, no " and no \` | A name or unit contains a non-ASCII character, a control character, a `"` or a `\`. The position counts from 0. | Use plain letters, digits and punctuation. |
| `node_channel 0: the name or the unit of field 1 is NULL or not static (on the stack?). Use string literals` | A field's name or unit is a NULL pointer or in RAM that may change. | Use string literals, `""` for no unit. |
| `node_channel 0: field 1 (speed) has no valid type. Use NODE_F32, NODE_I16 ...` | The type is not one of the `enum node_type` values (usually an uninitialised field). | Use a `NODE_` type. |
| `node_channel 0: the scale of field 1 (speed) is not a number` | The scale is NaN or infinite. | Use a finite number, 0 for "1". |
| `node_channel 0: two fields are called "speed". Field names must differ` | Two rows have the same name. | Rename one. |
| `node_channel 0: the fields need 12 bytes, 8 fit. Use i16 or i8 with a scale. Sizes: x 4 + y 4 + z 4` | The fields do not fit in one frame. The line lists the bytes of each. | Use `NODE_I16` with a scale, or split into two channels. |
| `node_channel 0: this channel is already registered as "wheel" with other fields. Use another channel number` | The channel number was registered before with a different name or table. | Give each channel its own number. |
| `node_channel 1: the name "wheel" is already used by channel 0. Names must differ` | Two channels of your node have the same name. | Rename one. |
| `node_channel 0: ` followed by a reason | The shared check in `can_channels.c` refused it after the checks above passed. This should not happen. | Tell the firmware lead. |
| `node_send: channel 40 does not exist, use 0 to 31` | The channel number is above 31. | Use 0 to 31. |
| `node_send(3): channel 3 is not registered. Call node_channel(3, ...) in user_setup() first` | `node_channel()` did not run or was refused. | Call it in `user_setup()` and read the lines before this one. |
| `node_send(0): 2 values given but channel 0 (chassis) has 3 fields` | One value per row of the table, no more, no less. `node_send_raw(0): ...` is the same message for `node_send_raw`. | Give exactly one value per field. |

### Receiving

| Message | Why | What to do |
|---|---|---|
| `node_can_listen: the node must be 0..15 and the channel 0..31` | A number is out of range. | Node ids are 0 to 15, channels 0 to 31. |
| `node_can_listen: node 1 is this node: you cannot listen to yourself` | You asked for your own node id. | Use the other node's id. |
| `node_can_listen: at most 8 channels` | The ninth `node_can_listen()`. | Listen to fewer channels. |
| `node_get: index 3 is not a field of this table (2 fields)` (also `node_get_raw:`) | The index is beyond the table, or a pointer is NULL. The result is 0. | Use an index below the field count. |
| `node_get: the field table is not valid (a bad type, or more than 8 bytes)` | The table has a bad type or needs more than 8 bytes. The result is 0. | Pass the same table the sender registered. |
| `CAN receive queue full: 5 messages lost` | More than 15 messages (16 in the simulator) arrived between two loops. Said at most once a second. | Make `user_loop()` and `user_on_can()` faster, listen to fewer channels. |

### Commands and PWM

| Message | Why | What to do |
|---|---|---|
| `CAN command queue full: 3 commands lost` | More than 7 commands arrived between two loops. Said at most once a second. | Make `user_loop()` faster, or send commands less often. |
| `PIN_SCK has no PWM: use PIN_MISO, PIN_MOSI, PIN_CS0, PIN_CS1 or PIN_CS2` | `node_pwm_begin(PIN_SCK, ...)`. | Use one of the five PWM pins. |
| `node_pwm_begin: PIN_CS0 needs hz 1..100000` | The frequency is out of range. `PIN_CS2` says `30..100000`. | Use a frequency in the range. |
| `PIN_CS1 shares a timer with PIN_MISO, which runs at 1000 Hz: use the same frequency` | The two pins are on one timer (TIM1 or TIM3) and have one frequency. | Ask for the frequency the log names, or use a pin of the other timer. |
| `PIN_CS0 is already used by SPI` | The same line as for other pins: SPI, the counter, `node_pin_mode()` or the UART has the pin. The other way round, a pin that PWM has is `already used by PWM`. | Use another pin, or drop the other use. |
| `PIN_CS0: node_pwm_begin() first` | `node_pwm_write()` on a pin that PWM did not start. Said once per pin. | Call `node_pwm_begin()` in `user_setup()` and check its result. |
| `node_pwm_begin: PIN_CS2: the timer did not start` | The timer of `PIN_CS2` did not answer (board only). | Reset the node. Tell the firmware lead if it stays. |

### Pins and counters

| Message | Why | What to do |
|---|---|---|
| `bad pin number 9` | The pin is not one of `PIN_SCK` to `PIN_CS2`. Said once. | Use the `PIN_` names. |
| `PIN_CS0 is already used by the UART` | The pin has another use: `node_pin_mode()`, `the pulse counter`, `SPI`, `PWM` or `the UART`. | Use another pin, or drop the other use. The `gps` driver takes CS0 and CS1. |
| `PIN_CS2: unknown pin mode` | The mode is not one of the `NODE_INPUT...` values. | Use `NODE_INPUT`, `NODE_INPUT_PULLUP`, `NODE_INPUT_PULLDOWN` or `NODE_OUTPUT`. |
| `PIN_CS2: write ignored, call node_pin_mode(pin, NODE_OUTPUT) first` | `node_pin_write()` on a pin that is not an output. Said once per pin. | Set the pin to `NODE_OUTPUT` in `user_setup()`. |
| `PIN_CS2: read gives false, call node_pin_mode() first` | `node_pin_read()` on a pin that was never set up. Said once per pin. | Call `node_pin_mode()` first. |
| `PIN_CS2: wait gives false, call node_pin_mode() first` | The same for `node_pin_wait()`. | Call `node_pin_mode()` first. |
| `PIN_SCK: node_counter_begin() first` | `node_counter_read()` or `node_counter_hz()` on a pin without a counter. Said once per pin. | Call `node_counter_begin()` in `user_setup()` and check its result. |
| `node_counter_begin: min_gap_us can be at most 500000` | The bounce gap is larger than 0.5 s. | Use 100 for a hall sensor, up to a few thousand for a switch. |

### I2C

| Message | Why | What to do |
|---|---|---|
| `node_i2c_begin: hz must be 100000 or 400000` | Other speeds are not supported. | Use one of the two. |
| `I2C: could not start the bus` | The I2C peripheral could not be started or reset (board only). | Check that nothing holds SDA or SCL low. Tell the firmware lead if it stays. |
| `I2C: call node_i2c_begin() first` | A transfer before `node_i2c_begin()`. Said once. | Call `node_i2c_begin()` in `user_setup()` (or in a driver's `begin`). |
| `I2C: the address is 7 bits (0..0x7F) and at most 65535 bytes at a time` | The address is above 0x7F (for example the 8-bit form with the read/write bit), or the length is too large. | Use the 7-bit address. Datasheets often list the 8-bit form: shift it right by one. |
| `I2C: no answer from address 0x48` | Nobody acknowledged the address. | Wiring, pull-ups, power, the address (check the address pin), and `node_i2c_begin()`. `node_i2c_last_error()` tells the cause. A driver that expects the silence turns this line off with `node_i2c_log_errors(false)`, the `bno086` does. |
| `I2C: bus error talking to 0x48, bus reset` | The transfer failed in another way than a missing answer: a noisy or stuck bus (board only). The node reset the bus. The call returned `false` and was not repeated. | Check wiring and pull-ups. Try 100 kHz. Repeat the call in your code if the device is flaky. |

### SPI

| Message | Why | What to do |
|---|---|---|
| `PIN_SCK is an SPI data pin: use PIN_CS0, PIN_CS1 or PIN_CS2 as chip select` | The first argument of `node_spi_begin()` was SCK, MISO or MOSI. | Pass the chip select pin. |
| `node_spi_begin: hz must be 10000..1000000 and mode 0..3` | A value is out of range. | Use 10 kHz to 1 MHz and a mode 0 to 3. |
| `PIN_MISO is already used by node_pin_mode()` (or another use) | SPI needs SCK, MISO, MOSI and the chip select. One of them is taken. | See [Pins and counters](#pins-and-counters). |
| `node_spi_transfer: call node_spi_begin(PIN_CS2) first` | A transfer to a chip that was never started. | Call `node_spi_begin()` for that chip select in `user_setup()`. |

### UART

| Message | Why | What to do |
|---|---|---|
| `node_uart_begin: baud must be 1200..921600` | The baud rate is out of range. | Use 1200 to 921600. |
| `PIN_CS0 is already used by node_pin_mode()` (or another use) | The UART needs `PIN_CS0` (TX) and `PIN_CS1` (RX). | Free the pins, or do not use the UART. |
| `UART: could not start` | The peripheral did not start (board only). | Tell the firmware lead. |
| `UART: call node_uart_begin() first` | `node_uart_write()` before `node_uart_begin()`. Said once. | Call `node_uart_begin()` in `user_setup()`. |
| `UART: sending timed out` | The send took longer than the baud rate allows, plus 10 % and 20 ms (board only). | Should not happen. Tell the firmware lead. |

### Tasks and lock

| Message | Why | What to do |
|---|---|---|
| `node_task_start: no function given` | The function pointer is NULL. | Pass the task function. |
| `node_task_start: at most 2 tasks` | A third task. The `bno086` driver uses one. | Combine the work into one task, or into `user_loop()`. |
| `node_task_start: could not start the task` | The kernel refused the task (board only). | Tell the firmware lead. |

The lock mistakes (sleeping while holding `node_lock()`, a missing unlock) are reported by the simulator only: see
[Simulator only](#simulator-only).

### Start-up and crashes

| Message | Why | What to do |
|---|---|---|
| `app telemetry_node, node id 1` | The first line after every start: the app name and its node id. | Check that it is the app and the id you flashed. |
| `app stuck: user_loop() has not returned for 2 s` | Your code has run for more than 2 s without sleeping or returning. The LED shows 3 blinks. The base keeps running. | Find the endless loop or the long wait. Use `node_millis()`, or a task. |
| `last reset: watchdog` | The watchdog reset the node: a base thread (led, can or ota) did not report in for about 2 s. | Look for code that keeps the processor from running other threads. Tell the firmware lead. |
| `last reset: stack overflow in thread "app": make big local arrays static` | The app thread or a task ran out of stack (3 KB, 2 KB). The name is the thread or task. | Make big local arrays `static`, call less deeply. |
| `last reset: HardFault in thread "app" pc=0x08004a1c lr=0x08004a05 cfsr=0x00020000` | A crash: a bad pointer or similar. The kinds are `HardFault`, `MemManage`, `BusFault`, `UsageFault` and `NMI`. `./node log` adds the function and line of `pc`. | Look at that function. Check pointers and array indexes. |
| `SAFE MODE: the app crashed 3 times in a row and is switched off. Fix it and flash again, or press reset to retry.` | Three crashes in a row. The base runs, your app does not. | Fix the app and flash again. |

### GPS and IMU drivers

The drivers log very little by themselves. What you see comes from the calls they make (see the other tables), and the
state is on the channels `gps_fix` and `imu_stat` of `telemetry_node`.

| Message | Why | What to do |
|---|---|---|
| `bno086_begin: rate_hz must be 1..100` | The rate is out of range. | Use 1 to 100. |
| `bno086_begin: already started` | `bno086_begin()` was called twice. | Call it once, in `user_setup()`. |
| `PIN_CS0 is already used by node_pin_mode()` (or another use), after `gps_begin()` | The GPS needs the UART, which is `PIN_CS0` and `PIN_CS1`. `gps_begin()` returned `false`. | Free the two pins. |
| `PIN_MISO is already used by node_pin_mode()` (or another use), after `bno086_begin()` | The IMU needs `PIN_MISO` (reset) and `PIN_MOSI` (interrupt). `bno086_begin()` returned `false`. | Free the two pins. |
| `node_task_start: at most 2 tasks`, after `bno086_begin()` | The IMU driver needs one of the two tasks, and your app already started two. | Use at most one task of your own with the IMU. |

Unplugging a GPS or an IMU gives no log line. After 3 s `gps_read()` returns `false` (no fix); the IMU driver resets the
sensor and tries again, and `bno086_read()` returns `false` meanwhile. The IMU driver also hides the "no answer" lines
(see [I2C](#i2c)). Recovery after an unplug has not been tried on a board yet.

### Simulator only

These lines come from `./node sim` and not from the board.

| Message | Why | What to do |
|---|---|---|
| `SIM  app brake_node, node 0, drivers none, loop 10 ms, 3.0 s` | The first line: what the simulator runs. | Check app, node id, drivers and loop period. |
| `SIM  message from node 1 channel 0 ignored: the app never called node_can_listen(1, 0)` | `sim_can_inject()` sent a message that the app did not ask for. On the board it would not arrive either. | Call `node_can_listen()` in `user_setup()`. |
| `SIM  sim_command gave channel 16: command channels are 0..15, the command is dropped` | Your `sim_command()` set a channel above 15. | Use 0 to 15. |
| `SIM  a command arrived, but the app does not define user_on_command(): it is ignored` | `sim_command()` delivered a command to an app without a handler. Said once. | Write `user_on_command()`. |
| `PIN  PIN_CS2 = PWM 20000 Hz, duty 0` | `node_pwm_begin()` started a pin. The simulator does not print every duty: read it with `sim_pwm_duty()`. | Nothing. |
| `SIM  no simulated chip on PIN_CS2: reads give 0xFF (define sim_spi() in sim_inputs.c)` | The app talks SPI and `sim_inputs.c` has no `sim_spi()`. | Write `sim_spi()` for the chip (example 07). |
| `SIM  ERROR: the description of channel 0 that goes over the bus differs from the one registered: ...` | The simulator's own receiver, built like the vehicle ECU, could not rebuild the channel. The run stops with exit code 3. | Should not happen. Tell the firmware lead. |
| `node_sleep_ms() while holding node_lock(): everybody who needs the lock waits. Call node_unlock() first` | You slept (or called `node_pin_wait()`) between `node_lock()` and `node_unlock()`. Said once. | Unlock before you sleep. See [Background tasks and node_lock](#background-tasks-and-node_lock). |
| `user_loop() ended while it still held node_lock(): call node_unlock() for every node_lock()` | A function returned with the lock held. It names the function or task. | Add the missing `node_unlock()`. |
| `node_unlock() without node_lock() in the same place` | `node_unlock()` was called by code that did not hold the lock. | Pair every unlock with a lock in the same function. |
| `SIM  user_loop() has run for 2 s without returning: return from it and it will be called again` | A call has run 2 simulated seconds. On the board the LED would show 3 blinks. | Use `node_millis()` instead of waiting. |
| `user_loop() never returned: is there an endless loop?` | The code ran 5 real seconds without time passing, so the simulator stopped (exit code 2). | Find the endless loop. Wait with `node_millis()`, `node_sleep_ms()` or in a task. |
| `task sensor never called node_sleep_ms() or node_pin_wait(): is there an endless loop?` | A task loops without sleeping. The name is the one you gave `node_task_start()`. | Sleep in the task, or wait with `node_pin_wait()`. |
| `node_task_start: no memory for the task` | The PC could not make the task thread. | Run again. |
| `hint: no description went out because data was due in every millisecond, so the vehicle cannot name your channels. Send less often.` | End of run. Your channels use every millisecond, so no description frame fits in. | Send less often. |
| `hint: that is a lot for a bus shared with other nodes. Send less often.` | End of run: your node alone uses more than 20 % of the bus. | Send less often or use fewer channels. |
| `hint: 5 received messages were dropped: user_loop() is too slow` | End of run: the receive queue (16) overflowed. | Make `user_loop()` and `user_on_can()` faster. |

## Troubleshooting

These are the problems that are not a line in the log. For a line you got, see [Log messages](#log-messages).

| Symptom | Likely cause and fix |
|---|---|
| `missing submodules` | Run `git submodule update --init`. |
| `arm-none-eabi-gcc not found` | `sudo apt install gcc-arm-none-eabi` |
| `no Black Magic Probe found` | Plug it in, check `ls /dev/serial/by-id`, or use `--port`. |
| `no permission to open` | `sudo usermod -aG dialout $USER`, log in again. |
| Flash refused: SWAP_BANK | The board's last update came over the air. Ask the firmware lead to unswap it. |
| `board runs different firmware` | `./node log` found no log buffer: run `./node flash <app>` first. |
| `APP_DRIVERS: there is no driver` / `unknown driver` | A typo in `app.cmake`. The message lists the drivers there are. |
| Build error in your code | Fix the first message. Missing declarations and wrong pointer types are errors on purpose. |
| LED shows 3 blinks | Safe mode or stuck app: read `./node log` (see [When the app crashes or hangs](#when-the-app-crashes-or-hangs)). |
| LED blinks fast, 5 Hz | CAN failed to start. Check the bus wiring and the transceiver. |
| No frames seen at all | Did `node_channel()` succeed (check the log), and does `node_send()` run? `./node sim <app> --can-log FILE` shows the frames. |
| Channel shows on the vehicle without names | The descriptions did not get through: you send too much (see the simulator's hint), or the node just started. They repeat by themselves. |
| Messages missing on the receiver | Same table on both sides (use a shared header)? A value sent faster than every 10 ms is replaced. Did the receiver call `node_can_listen()`? |
| A value looks wrong on the vehicle | Check type and scale: a value beyond the range of the type is limited, not wrapped (see [Types](#types)). |
| A pin reads the wrong level | No pull-up or pull-down: set `NODE_INPUT_PULLUP` or `NODE_INPUT_PULLDOWN`. A switch to GND reads low when closed. |
| Works in the simulator, late or stuck on the board | The simulator takes no time for I2C and SPI calls. See [Is it fast enough](#is-it-fast-enough). |
