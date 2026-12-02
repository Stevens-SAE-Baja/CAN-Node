# Writing apps for the CAN node

You write a small C program. The node runs it next to the base firmware. You never edit the base.

```
  your app.c        ready drivers (gps, bno086)       user level: your code, in your app
  your own drivers  can_node/drivers/<name>/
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

**The base does not send GPS or IMU frames.** The vehicle's GPS and IMU frames come from the app `telemetry_node` (the
default app). Any other app, `starter` included, sends only the heartbeat and its own channels. If your node should also
send the GPS or IMU frames, copy `apps/telemetry_node` and add your code, or send your own values on your channels.

Honest limits, today:

- The harness has not been run on real hardware yet. Expect to find bugs, and tell the firmware lead.
- The GPS and IMU drivers were proven on hardware only in their old form, inside the base firmware. As user-level
  drivers on top of the harness they have run only in the simulator so far.
- The vehicle ECU receives app channels but ignores them (it counts them in `g_nodes.rx_bad`), and the dashboard does
  not show them. To see your messages use another node, a USB-CAN adapter, or the simulator.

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
./node new my_app        # copies the template to can_node/apps/my_app
./node sim my_app        # runs it on your PC, no board needed
./node build my_app      # builds the firmware, prints flash and RAM use
./node flash my_app      # programs the board (add --no-power if the board has its own supply)
./node log               # shows what node_log() printed, live (Ctrl-C quits)
```

`./node list` shows all apps. `./node check` tests everything and is what to run before you share code.
`./node log` stops the processor for a few milliseconds every 0.5 s while it reads. The base firmware does not mind.

## The three functions

Your app is `apps/my_app/app.c`:

```c
void user_setup(void);                              /* once at power-up */
void user_loop(void);                               /* every APP_LOOP_MS */
void user_on_can(const struct node_can_msg *msg);   /* optional: a message you listen to arrived */
```

All three run in one thread, one at a time. Your variables need no locking (background tasks are the exception, see
below).

Each period the node first calls `user_on_can()` for every message that is waiting, then `user_loop()`. If your loop
takes longer than the period, the missed calls are skipped and the next one comes a full period later (no catching up).

Settings are in `apps/my_app/app.cmake`:

```cmake
set(APP_NODE_ID 0)              # 0..15, unique on the bus
set(APP_LOOP_MS 10)             # 1..1000
set(APP_DRIVERS gps bno086)     # ready-made drivers from can_node/drivers (default: none)
```

The build also accepts `-DNODE_ID=` to override the node id. A name in `APP_DRIVERS` that does not exist stops the
build and lists the drivers there are (`./node list` shows them too).

Other `.c` files in your app folder are built too. `sim_inputs.c` is only for the simulator.

## Recipes

| You want to | Read |
|---|---|
| Blink the LED without sleeping | `examples/01_blink` |
| Read a button, debounce, send changes | `examples/02_button` |
| Measure wheel speed from a pulse sensor | `examples/03_wheel_speed` |
| Read an analog sensor through an I2C ADC | `examples/04_i2c_adc` |
| Listen to another node, react, handle a timeout | `examples/05_two_nodes` |
| Use the ready IMU and GPS drivers, filter, send a peak | `examples/06_imu_gps` |
| Talk to an SPI chip with your own driver code | `examples/07_spi_thermocouple` |
| Send the vehicle's GPS and IMU frames | `telemetry_node` |

`telemetry_node` is the real app of the vehicle's GPS and IMU node. It starts the two drivers, decides what is due
(GPS group per new position, IMU samples at `TELEMETRY_IMU_RATE_HZ`, status once a second), packs the bytes in
`frames.c` and sends them with `node_telemetry_send()` from `node_telemetry.h`. It also shows the GPS fix on the LED.
What it sends is set in its `config.h`. `node_telemetry.h` is not in `node_api.h` on purpose: apps that do not send GPS
or IMU frames never need it. `./node sim telemetry_node` prints every frame with its values.

Run any of them: `./node sim examples/03_wheel_speed`. Each one with a sensor has a `sim_inputs.c` that fakes it.
In the simulator you will see lines like:

```
[   1.000] CAN  id=0x2A1 ch0  f32  6.100  21.180  (A4 32 C3 40 4A 71 A9 41)
[   1.025] LOG  button pressed
[   3.050] LED  on
[   1.025] PIN  PIN_CS2 = high
```

## All the calls

Everything is in `harness/Inc/node_api.h`, with a comment on each. A call that can fail returns `bool`, and on `false`
the reason is in the log.

| Group | Calls |
|---|---|
| Your functions | `user_setup`, `user_loop`, `user_on_can` |
| Time | `node_millis`, `node_sleep_ms` |
| Log | `node_log` (like printf: `%d %u %x %c %s %f`, width, precision) |
| LED | `node_led`, `node_led_auto` |
| CAN send | `node_can_send_f32`, `node_can_send_i32`, `node_can_send_i16`, `node_can_send_bytes` |
| CAN receive | `node_can_listen`, `node_get_f32`, `node_get_i32`, `node_get_i16`, `node_id` |
| Pins | `node_pin_mode`, `node_pin_write`, `node_pin_read`, `node_pin_wait` |
| Pulse counter | `node_counter_begin`, `node_counter_read`, `node_counter_hz` |
| I2C (header J5) | `node_i2c_begin`, `node_i2c_write`, `node_i2c_read`, `node_i2c_write_reg`, `node_i2c_read_regs`, `node_i2c_last_error`, `node_i2c_log_errors` |
| SPI (header J4) | `node_spi_begin`, `node_spi_transfer` |
| UART (header J4) | `node_uart_begin`, `node_uart_write`, `node_uart_read`, `node_uart_errors` |
| Background tasks | `node_task_start`, `node_lock`, `node_unlock` |

## Sending and choosing channels

You own 6 channels, 0 to 5. A channel is one 8-byte CAN message. Pick a layout for each channel, write it down, and
use the same one in the receiver.

| Call | Bytes (all little endian) |
|---|---|
| `node_can_send_f32(ch, a, b)` | 0..3 float a, 4..7 float b |
| `node_can_send_i32(ch, a, b)` | 0..3 int32 a, 4..7 int32 b |
| `node_can_send_i16(ch, a, b, c, d)` | 0..1 a, 2..3 b, 4..5 c, 6..7 d (int16) |
| `node_can_send_bytes(ch, data, len)` | the bytes, rest zero (len 0..8) |

The CAN ID is `0x200 | (10 + channel) << 4 | node id`. Example: node 3, channel 2 is
`0x200 | 12 << 4 | 3 = 0x200 | 0xC0 | 0x3 = 0x2C3`.

Each channel sends at most once every 10 ms. If you send faster, only the newest value goes out. Send only when you
have something new, and keep the total low: the bus is shared.

Receiving: call `node_can_listen(from_node, channel)` in `user_setup()` (up to 8). Then `user_on_can()` gets each
message, and you unpack with `node_get_f32(msg->data, 0)`, `node_get_i32` or `node_get_i16`. The index counts values, not bytes.
You cannot listen to your own node id. Messages you did not ask for are never delivered.

## Pins

| Header | Pin | Signal | Free for | Taken by the ready drivers |
|---|---|---|---|---|
| J4 | 1 | 12 V battery (raw) | nothing: never connect it to a node pin | |
| J4 | 2, 10 | GND | | |
| J4 | 3 | 3V3 | | |
| J4 | 4 | SCK (`PIN_SCK`, PB3) | pin, counter, SPI clock | |
| J4 | 5 | MISO (`PIN_MISO`, PB4) | pin, counter, SPI data in | `bno086`: RST, an output |
| J4 | 6 | MOSI (`PIN_MOSI`, PB5) | pin, counter, SPI data out | `bno086`: INT, an input with pull-up |
| J4 | 7 | CS0 (`PIN_CS0`, PB6) | pin, counter, SPI chip select, UART TX | `gps`: UART TX |
| J4 | 8 | CS1 (`PIN_CS1`, PB7) | pin, counter, SPI chip select, UART RX | `gps`: UART RX |
| J4 | 9 | CS2 (`PIN_CS2`, PB8) | pin, counter, SPI chip select | |
| J5 | 1 | 3V3 | | |
| J5 | 2, 3 | SDA, SCL | I2C (its own pins: no conflict with J4) | `bno086`: I2C at 400 kHz |
| J5 | 4 | GND | | |

- All pins are 3.3 V only. Never connect 5 V or 12 V. J4 pin 1 is the raw battery voltage.
- Every pin is free until something claims it: `node_pin_mode()`, a pulse counter, SPI (the three data pins and a chip
  select) or the UART (CS0 and CS1). Claiming a pin that something else uses gives `false` and a log line like
  `PIN_CS0 is already used by the UART`. Fix it by choosing other pins or dropping the other use.
- `node_pin_mode()` may change a pin you already set up with `node_pin_mode()`.
- There are no analog inputs. Use an I2C or SPI ADC (see example 04, it also shows a voltage divider).
- `node_counter_begin/_hz/_read`: counts pulses in the background (pull-up on, falling edges).
- `node_i2c_begin(100000)` or `400000`. All devices on the bus share the speed. 7-bit addresses.
- `node_spi_begin(cs, hz, mode)` once per chip. Each chip has its own speed (up to 1 MHz) and mode 0..3.
- `node_uart_begin(baud)`: 8N1, 1200 to 921600 baud. Reading never waits: bytes wait in a 512 byte buffer for you.

## Drivers

A driver is code that talks to one chip with the node calls. The firmware does not know it exists. That is why a GPS or
an IMU is no different from the sensor you write yourself. A driver includes only `node_api.h` and the standard
library: no HAL, no ThreadX.

### Using a ready driver

Two are in `can_node/drivers`. Add them to `app.cmake`, include the header, start them in `user_setup()`:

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
    if (gps_read(&g)) { /* g.lat_deg, g.lon_deg, g.speed_mps ... */ }
    if (bno086_read(&imu)) { /* imu.accel[3], imu.linear_accel[3], imu.gyro[3] */ }
}
```

| Driver | Chip | Takes | Calls |
|---|---|---|---|
| `gps` | MTK3339 GPS receiver, 9600 baud | the UART: `PIN_CS0`, `PIN_CS1` | `gps_begin`, `gps_poll` in every `user_loop`, `gps_read` (false = no fix in the last 3 s), `gps_get_snapshot` (integer units) |
| `bno086` | BNO086 IMU | I2C at 400 kHz, `PIN_MISO` (reset), `PIN_MOSI` (interrupt), one background task named `imu` | `bno086_begin(rate_hz)` (1..100), `bno086_read` (false = not running yet), `bno086_get_snapshot` |

The headers have all the details. `examples/06_imu_gps` uses both. The `bno086` driver runs in a background task
because the chip is slow and needs waits. You do not see that in your code.

### Writing your own

Put the driver in your app folder (any `.c` file there is built, see `examples/07_spi_thermocouple`). If other apps
should share it, make `can_node/drivers/<name>/<name>.c` and `<name>.h` and list it in `APP_DRIVERS`.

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
- Give the driver a model of the chip for the simulator, so it can be tested without a board (next section).

### Testing a driver in the simulator

`./node sim` runs your real driver code. Only the world around it is fake. For a chip of your own, put the model in the
app's `sim_inputs.c`: `sim_i2c()` (example 04), `sim_spi()` (example 07), `sim_uart()` and `sim_uart_tx()`, `sim_pin()`.
Their descriptions are in `harness/sim/sim.h`. A driver in `can_node/drivers/<name>/` can bring its model as
`sim_device.c`, which registers itself with `sim_device_add()`. It is built into the simulator when the app lists the
driver, never into the firmware. The two ready drivers have one, written from the chip's data, not from the driver code.

The simulated BNO086 can misbehave, to test the driver's recovery: `SIM_BNO=absent ./node sim telemetry_node`
(nobody on the bus), `SIM_BNO=nack` (random NACKs), `SIM_BNO=dies` (stops at 3 s until a hardware reset).
`./node check` runs all three.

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

- Stuck: if `user_loop()` is inside your code for more than 2 s without sleeping or returning, the LED shows 3 blinks
  and the log says `app stuck: user_loop() has not returned for 2 s`. The base keeps running.
- Crash (HardFault, stack overflow, watchdog): the node resets and the log starts with
  `last reset: HardFault in thread "app" pc=0x... ` (a task has its own name). `./node log` then prints the function and line.
- Three crashes in a row: **safe mode**. The base runs, your app does not, and the log says so. Fix the app and flash
  again, or press reset to try once more.

## Escape hatch

The harness is built on STM32 HAL and ThreadX. Your app can include `main.h` or `tx_api.h` and call them
directly if the API has a gap (a second timer, a DAC). You then own the consequences: the harness does not know about
pins or peripherals you take behind its back. Ask the firmware lead first. A driver in `can_node/drivers` never does
this: it stays on `node_api.h`, so the simulator can run it.

## Troubleshooting

| Symptom | Likely cause and fix |
|---|---|
| `missing submodules` | Run `git submodule update --init`. |
| `arm-none-eabi-gcc not found` | `sudo apt install gcc-arm-none-eabi` |
| `no Black Magic Probe found` | Plug it in, check `ls /dev/serial/by-id`, or use `--port`. |
| `no permission to open` | `sudo usermod -aG dialout $USER`, log in again. |
| Flash refused: SWAP_BANK | The board's last update came over the air. Ask the firmware lead to unswap it. |
| `board runs different firmware` | `./node log` found no log buffer: run `./node flash <app>` first. |
| `user_loop() never returned` (sim) | An endless loop in your code. Time with `node_millis()` instead. |
| `PIN_CS0 is already used by the UART` | Something else claimed the pin first: the `gps` driver (or your own `node_uart_begin`) has CS0 and CS1. Use `PIN_CS2`, or drop the driver from `APP_DRIVERS`. |
| `I2C: no answer from address 0x48` | Wiring, pull-ups, address, or power. Did you call `node_i2c_begin()`? |
| `APP_DRIVERS: there is no driver` / `unknown driver` | A typo in `app.cmake`. The message lists the drivers there are. |
| `node_sleep_ms() while holding node_lock()` | Unlock before you sleep (see Background tasks). |
| `task NAME never called node_sleep_ms()` (sim) | A task loops without sleeping. Sleep in it, or wait with `node_pin_wait()`. |
| `CAN send: channel 6 does not exist` | Channels are 0 to 5. |
| `ignored: the app never called node_can_listen` (sim) | Call `node_can_listen()` in `user_setup()`. |
| Messages missing on the receiver | Same layout on both sides? A value sent faster than every 10 ms is replaced. |
| LED shows 3 blinks | Safe mode or stuck app: read `./node log`. |
| No frames seen at all | The ECU ignores app channels for now: use another node or a USB-CAN adapter. |
| Build error in your code | Fix the first message. Missing declarations and wrong pointer types are errors on purpose. |
