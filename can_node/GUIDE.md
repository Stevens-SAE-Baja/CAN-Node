# Writing apps for the CAN node

You write a small C program. The node runs it next to the base firmware. You never edit the base.

```
 your app.c  ---- node_api.h ---->  harness  ----> pins J4, I2C J5, LED, log
 (3 functions)                      (ThreadX)  ----> CAN bus (6 channels out, 8 in)
                                       |
 base firmware, always running:   heartbeat, GPS and IMU drivers, firmware update, watchdog
```

The base runs at a higher priority than your app. A slow or stuck app cannot stop the heartbeat, the GPS and IMU
drivers, the firmware update or the watchdog.

**The base does not send GPS or IMU frames.** The vehicle's GPS and IMU frames come from the app
`telemetry_node` (the default app). Any other app, `starter` included, sends only the heartbeat and its own channels.
If your node should also send the GPS or IMU frames, copy `apps/telemetry_node` (`app.c` and `frames.c` do all of it)
and add your code, or send your own values on your channels.

Honest limits, today:

- The vehicle ECU receives app channels but ignores them (it counts them in `g_nodes.rx_bad`), and the dashboard does
  not show them. To see your messages use another node, a USB-CAN adapter, or the simulator.
- The harness has not been run on real hardware yet. Expect to find bugs, and tell the firmware lead.

## Setup

Ubuntu or WSL:

```sh
sudo apt install gcc-arm-none-eabi cmake gcc python3
git submodule update --init third_party/cmsis_core third_party/cmsis_device_h5 \
    third_party/stm32h5xx_hal_driver third_party/threadx
```

The node needs only those four submodules (not `filex`). The simulator needs only `gcc` and `python3`.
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

All three run in one thread, one at a time. Your variables need no locking.

Each period the node first calls `user_on_can()` for every message that is waiting, then `user_loop()`. If your loop
takes longer than the period, the missed calls are skipped and the next one comes
a full period later (no catching up).

Settings are in `apps/my_app/app.cmake`:

```cmake
set(APP_NODE_ID 0)      # 0..15, unique on the bus
set(APP_USE_GPS ON)     # OFF frees PIN_CS0 and PIN_CS1
set(APP_USE_IMU ON)     # OFF frees PIN_MISO, PIN_MOSI and I2C on J5
set(APP_LOOP_MS 10)     # 1..1000
```

The build also accepts `-DNODE_ID=`, `-DNODE_GPS=` and `-DNODE_IMU=` to override these.
Turn off what you do not use: you get the pins, and less traffic on the bus.

Other `.c` files in your app folder are built too. `sim_inputs.c` is only for the simulator.

## Recipes

| You want to | Read |
|---|---|
| Blink the LED without sleeping | `examples/01_blink` |
| Read a button, debounce, send changes | `examples/02_button` |
| Measure wheel speed from a pulse sensor | `examples/03_wheel_speed` |
| Read an analog sensor through an I2C ADC | `examples/04_i2c_adc` |
| Listen to another node, react, handle a timeout | `examples/05_two_nodes` |
| Use the IMU and GPS, filter, send a peak | `examples/06_imu_gps` |
| Send the vehicle's GPS and IMU frames | `telemetry_node` |

`telemetry_node` is the real app of the vehicle's GPS and IMU node: it reads the driver data, decides what is due
(GPS group per new position, IMU samples at `IMU_RATE_HZ`, status once a second), packs the bytes in `frames.c` and
sends them with `node_telemetry_send()` from `node_telemetry.h`. That header is not in `node_api.h` on purpose: apps
that do not send GPS or IMU frames never need it. `./node sim telemetry_node` prints every frame with its values.

Run any of them: `./node sim examples/03_wheel_speed`. Each has a `sim_inputs.c` that fakes its sensor.
In the simulator you will see lines like:

```
[   1.000] CAN  id=0x2A1 ch0  f32  6.100  21.180  (A4 32 C3 40 4A 71 A9 41)
[   1.025] LOG  button pressed
[   3.050] LED  on
[   1.025] PIN  PIN_CS2 = high
```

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

| Header | Pin | Signal | Used by |
|---|---|---|---|
| J4 | 1 | 12 V battery (raw) | nothing: never connect it to a node pin |
| J4 | 2, 10 | GND | |
| J4 | 3 | 3V3 | |
| J4 | 4 | SCK (`PIN_SCK`) | free; SPI clock |
| J4 | 5 | MISO (`PIN_MISO`) | IMU driver, free if `APP_USE_IMU` is OFF |
| J4 | 6 | MOSI (`PIN_MOSI`) | IMU driver, free if `APP_USE_IMU` is OFF |
| J4 | 7 | CS0 (`PIN_CS0`) | GPS driver, free if `APP_USE_GPS` is OFF |
| J4 | 8 | CS1 (`PIN_CS1`) | GPS driver, free if `APP_USE_GPS` is OFF |
| J4 | 9 | CS2 (`PIN_CS2`) | free |
| J5 | 1 | 3V3 | |
| J5 | 2, 3 | SDA, SCL | IMU driver; I2C for you if `APP_USE_IMU` is OFF |
| J5 | 4 | GND | |

- All pins are 3.3 V only. Never connect 5 V or 12 V. J4 pin 1 is the raw battery voltage.
- There are no analog inputs. Use an I2C or SPI ADC (see example 04, it also shows a voltage divider).
- Taking a pin a driver owns gives `false` and a log line that tells you the setting to change.
- `node_pin_mode`, `node_pin_write`, `node_pin_read`: plain digital I/O.
- `node_counter_begin/_hz/_read`: counts pulses in the background (pull-up on, falling edges).
- `node_i2c_*`: 100 kHz, 7-bit addresses. `node_spi_*`: mode 0, about 300 kHz, `PIN_CS0..2` as chip select.

## Rules

- Give every node on the bus a unique `APP_NODE_ID`.
- Never loop forever and never wait for long in `user_loop()`. Use `node_millis()` to time things (example 01).
  `node_sleep_ms()` is fine for short waits, such as waiting for an ADC.
- No `malloc`. Make big arrays `static`: the app stack is only 3 KB.
- Use `node_sleep_ms()`, not `HAL_Delay()`.
- Do not edit `Core/` or `harness/`. If you need something they do not offer, ask the firmware lead.
- Return values: check them while you develop. `false` always has a reason in the log.

## LED (D2)

| Pattern | Meaning |
|---|---|
| Your own, with `node_led()` | The app owns the LED. `node_led_auto()` gives it back. |
| 1 Hz, half on | Base, GPS on, no fix yet |
| Mostly on, short off every second | Base, running (with GPS: has a fix) |
| 5 Hz fast blink | CAN failed to start |
| 3 short blinks, pause | Safe mode, or the app is stuck |

A fault pattern overrides your `node_led()`. When it ends, the LED goes back to what your app asked.

## When the app crashes or hangs

- Stuck: if `user_loop()` is inside your code for more than 2 s without sleeping or returning, the LED shows 3 blinks
  and the log says `app stuck: user_loop() has not returned for 2 s`. The base keeps running.
- Crash (HardFault, stack overflow, watchdog): the node resets and the log starts with
  `last reset: HardFault in thread "app" pc=0x... `. `./node log` then prints the function and line.
- Three crashes in a row: **safe mode**. The base runs, your app does not, and the log says so. Fix the app and flash
  again, or press reset to try once more.

## Escape hatch

The harness is built on STM32 HAL and ThreadX. Your app can include `main.h` or `tx_api.h` and call them
directly if the API has a gap (a second timer, a DAC). You then own the consequences: the harness does not know about
pins or peripherals you take behind its back. Ask the firmware lead first.

## Troubleshooting

| Symptom | Likely cause and fix |
|---|---|
| `missing submodules` | Run the `git submodule update --init ...` line from Setup. |
| `arm-none-eabi-gcc not found` | `sudo apt install gcc-arm-none-eabi` |
| `no Black Magic Probe found` | Plug it in, check `ls /dev/serial/by-id`, or use `--port`. |
| `no permission to open` | `sudo usermod -aG dialout $USER`, log in again. |
| Flash refused: SWAP_BANK | The board's last update came over the air. Ask the firmware lead to unswap it. |
| `board runs different firmware` | `./node log` found no log buffer: run `./node flash <app>` first. |
| `user_loop() never returned` (sim) | An endless loop in your code. Time with `node_millis()` instead. |
| `PIN_CS0 is used by the GPS driver` | Set `APP_USE_GPS OFF` in `app.cmake`. |
| `I2C: no answer from address 0x48` | Wiring, pull-ups, address, or power. Is `APP_USE_IMU` OFF? |
| `CAN send: channel 6 does not exist` | Channels are 0 to 5. |
| `ignored: the app never called node_can_listen` (sim) | Call `node_can_listen()` in `user_setup()`. |
| Messages missing on the receiver | Same layout on both sides? A value sent faster than every 10 ms is replaced. |
| LED shows 3 blinks | Safe mode or stuck app: read `./node log`. |
| No frames seen at all | The ECU ignores app channels for now: use another node or a USB-CAN adapter. |
| Build error in your code | Fix the first message. Missing declarations and wrong pointer types are errors on purpose. |
