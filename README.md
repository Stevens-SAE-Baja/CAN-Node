# CAN-Node

Firmware for the CAN node (STM32H503, ThreadX) on the Baja vehicle, plus a harness for writing your own app on it, a
PC simulator and the `node` command line tool.

```
sensors -> CAN node(s) --CAN 500k--> vehicle ECU (see the ECU repo: Stevens-SAE-Baja/ECU) ~~ radio ~~ base station
```

The nodes only talk CAN. The vehicle ECU, the base station and the dashboard are in the ECU repo
(`git@github.com:Stevens-SAE-Baja/ECU.git`).

On 2026-12-02 `telemetry_node` ran on a real node: channels, the GPS and IMU drivers and an over-the-air update worked.
Some parts have only run in the simulator so far; the list is in
[What has been tested on hardware](GUIDE.md#what-has-been-tested-on-hardware).

## Quick start

```sh
git clone git@github.com:Stevens-SAE-Baja/CAN-Node.git
cd CAN-Node
git submodule update --init                 # the 4 submodules: ThreadX, CMSIS core, cmsis-device-h5, HAL
sudo apt install gcc-arm-none-eabi cmake gcc python3
```

```sh
./node list                          # the apps and the ready-made drivers there are
./node new <name>                    # start your own app from the template
./node sim <app> [--seconds N] [--can-log FILE]   # run it on this PC with fake inputs (no board needed)
./node build <app>                   # build the firmware for the board
./node flash <app> [--no-power]      # build, then program the board through a Black Magic Probe
./node ota <app> [--node N]          # build, then update a node over the air through the vehicle ECU (needs the signing key)
./node ota-info <app|node id>        # show what a node runs, over the air
./node log [--once]                  # show what the app logged (node_log) through the probe
./node docs [--no-open]              # build the searchable docs (guide, every API call, drivers, examples) and open them offline
./node check                         # test everything: host tests, sim and board build of every app, no warnings allowed
```

The simulator needs only `gcc` and `python3`. Building needs `arm-none-eabi-gcc` and `cmake`. Flashing needs a Black
Magic Probe on the board's SWD header.

Read `GUIDE.md` to write an app, or run `./node docs` for the same guide with a search box and the reference of every
API call. The guide has a first-sensor tutorial, a table for people who come from Arduino, the three functions an app
has, recipes, channels (how an app sends its data to the vehicle), pins, drivers (ready-made and your own), testing
without a board, background tasks, timing, the rules, LED codes, every log message and troubleshooting.

The firmware gives an app buses and pins (I2C, SPI, UART, pulse counters, PWM, GPIO, CAN) and the commands that the
vehicle sends to it. It knows no sensors. The GPS
receiver and the IMU are drivers in `drivers`: user-level code that an app lists in `app.cmake`
(`set(APP_DRIVERS gps bno086)`) and calls like any other code of its own.

Suggested workflow: one git branch per app, and run `./node check` before you open a pull request.

## Layout

| Path | What |
|---|---|
| `node` | The command line tool (Python 3, standard library only) |
| `GUIDE.md` | How to write an app (concepts, tutorial, log messages). The reference of each call is in the headers |
| `apps/` | Apps: `starter` (template), `telemetry_node` (default), `examples/01_blink` .. `08_pwm_command` |
| `drivers/` | Ready-made sensor drivers, user-level code that uses only `node_api.h`: `gps/` (MTK3339 on the UART), `bno086/` (IMU on I2C). `sim_device.c` in each is the simulated chip, never built into the firmware |
| `harness/` | `Inc/node_api.h`: the whole API. `Src/`: the layer between apps and the board (`node_board.c` thread and CAN receive, `node_pins.c` pins, counters and SPI, `node_pwm.c` PWM, `node_bus.c` I2C and UART, `node_common.c` log and the channel registry, `node_sched.c` which CAN frame goes next, `node_fault.c`); `sim/`: the PC simulator and host tests |
| `Core/Src/` | Board firmware: `main.c`, `app_threadx.c` (LED and thread setup), `can_if.c` (FDCAN1), `ota.c` + `ota_port.c` (CAN firmware update), `wdg.c` (watchdog) |
| `Core/Inc/board.h` | Pin map (the I2C and UART pins; the J4 pins are in `harness/Src/node_pins.c`) |
| `CMakeLists.txt`, `STM32H503xx_FLASH.ld` | Build and linker script |
| `common/` | The CAN contract (see below): `Inc/can_proto.h`, `Inc/can_channels.h`, `Inc/std_channels.h` (well-known channel names), `Src/can_channels.c` (channel descriptions and value packing), `test/` (host test, `common/test/run.sh`) |
| `cmake/` | `stm32h5_threadx.cmake` (ThreadX + HAL libraries, link, .hex/.bin, `flash`), `arm-none-eabi.cmake` |
| `tools/` | `bmp_flash.py` (probe flasher, used by `node` and the `flash` target), `ota.py` (signing and pushing node images), `docs.py` and `docs_template.html` (build `./node docs`: they read GUIDE.md and the doc comments in the headers and write one offline HTML file, `build/docs/index.html`) |
| `keys/` | `ota_signing_pub.pem`; the private signing key is git-ignored |
| `third_party/` | Submodules: ThreadX, CMSIS core, cmsis-device-h5, stm32h5xx HAL |

Hardware schematics are kept separately from this repo.

## Documenting the API

`./node docs` is generated from `GUIDE.md` and from the doc comments in `harness/Inc/node_api.h`, `harness/sim/sim.h` and
`drivers/<name>/<name>.h`. VS Code shows the same comments when you hover over a call. If you add or change a call, write
its comment in this format (a small subset of Doxygen):

```c
/**
 * Read registers of an I2C device.
 *
 * Details in paragraphs or "- " lists. Inline `backticks` are code; names like node_i2c_begin() link by themselves.
 *
 * @param addr       7-bit address, 0x00..0x7F.
 * @param[out] data  Filled with len bytes.
 * @return true if ...; false if ... (what to do).
 * @note One caveat.
 * @code
 * uint8_t who;
 * if (node_i2c_read_regs(0x68, 0x75, &who, 1)) { node_log("id 0x%02x", (unsigned)who); }
 * @endcode
 * @see node_i2c_begin, node_i2c_last_error
 */
```

The first paragraph is the one-sentence summary. Tags go in this order: text, `@param`, `@return`, `@note`, `@code`,
`@see`. Struct members and enum values take a trailing `/**< text */`. A header starts with `/** @file ... */`, and related
calls are grouped with `@defgroup id Title` ... `@{` ... `@}`. A plain `/* */` comment is never published.

`./node check` refuses a header with an undocumented call, struct, enum, `#define` or extern, a parameter without
`@param`, a non-void function without `@return`, an unknown `@see` name, and an `@code` example that does not compile
(`gcc -std=gnu11 -fsyntax-only -Wall -Werror`, so examples must be self-contained).

## CAN contract

`common/Inc/can_proto.h`, `can_channels.h`, `std_channels.h` and `common/Src/can_channels.c` are the CAN contract. They exist
in both this repo and the ECU repo. Change them in both, in the same way, and the copies must stay identical (the
test in `common/test` is the same in both too).

## Build options

`./node build <app>` configures and builds `build`. By hand:

```sh
cmake -S . -B build -DUSER_APP=telemetry_node      # Debug by default
cmake --build build -j
```

| Option | Default | |
|---|---|---|
| `-DUSER_APP=` | `telemetry_node` | App folder under `apps`, for example `examples/01_blink` |
| `-DNODE_ID=n` | `APP_NODE_ID` of the app | Node id 0..15; each node on the bus needs a unique id |

An app sets its settings in its `app.cmake`: `APP_NODE_ID` (0..15), `APP_LOOP_MS` (1..1000) and `APP_DRIVERS`, the
drivers from `drivers` to build into the app (default: none, for example `set(APP_DRIVERS gps bno086)`).
An unknown driver name stops the build and lists the drivers there are. The IMU rate is a parameter of
`bno086_begin()`; `telemetry_node` sets it in its `config.h`. The image must fit in 64 KB of flash and 32 KB of RAM (the other half of
flash holds the update). The toolchain is `arm-none-eabi-gcc` on PATH (or `-DARM_TOOLCHAIN_PATH=...`). `flash` uses a
Black Magic Probe over SWD through `tools/bmp_flash.py`; `-DBMP_PORT=/dev/ttyACMx` overrides auto-detect.

`./node flash` refuses a board that runs from the other flash bank (SWAP_BANK set, so its last update came over the
air). Flashing it over the probe would corrupt it. Ask the firmware lead to unswap it first.

## CAN protocol

Classic CAN 2.0, 500 kbit/s, 11-bit IDs, FDCAN1 on PA11 (RX) / PA12 (TX), AF9, TCAN332 transceiver, kernel clock HSE
25 MHz, 80 % sample point. Nodes send data to the ECU, and the ECU sends commands and firmware updates to a node. The
full contract is in `common/Inc/can_proto.h` and `can_channels.h`.

ID = `0x200 | type << 4 | node` (node 0..15, type 0); the heartbeat is `0x200 | node`. App channels use `0x400..0x5FF`
and `0x700..0x70F`, see below. All frames are DLC 8, little endian.

| Type | Name | Content |
|---|---|---|
| 0x0 | HB (every node, 1 s) | uptime ms, capability bits (`CAN_CAP_USER`, `CAN_CAP_CMD`), protocol version, sequence |
| 0x1..0xF | reserved | the old fixed GPS and IMU frames and app channels, retired and unused |

| IDs | Name | Content |
|---|---|---|
| `0x300..0x3FF` | Node COMMAND (ECU -> node) | `0x300 \| channel << 4 \| node`, command channel 0..15. 8 data bytes packed like a channel (fields one after the other, little endian, unused bytes 0). Not acknowledged, not repeated: the sender repeats a command that must hold, and the app stops when commands stop (`node_command_age_ms()`). The node's app gets it in `user_on_command()`; the heartbeat has `CAN_CAP_CMD` when the app defines it |
| `0x400..0x5FF` | App channel DATA | `0x400 \| channel << 4 \| node`, channel 0..31. The fields of the channel packed one after the other in the order they were registered, at most 8 bytes, unused bytes 0. At most one frame per channel per 10 ms |
| `0x700..0x70F` | App channel DESC | `0x700 \| node`. The description of a channel (name, fields with names, units, types, scales) in pieces of 5 bytes, repeated for ever, lowest priority on the bus |

An app registers a channel with `node_channel()` and sends values with `node_send()` (floats, physical units) or
`node_send_raw()` (exact integers, no scale; `node_get()` and `node_get_raw()` read them). The API has no `double`: the
CPU has single precision hardware only, and `./node check` fails when double math gets into an app's firmware. The vehicle ECU learns the
description from the DESC frames, so a new sensor needs no change there: it shows in the dashboard's Sensors view and is
recorded on the SD card. The node sends DESC frames only when no data is due (two quick rounds of one piece every 20 ms
after each registration, then one piece every 100 ms), so they never delay data. The heartbeat has `CAN_CAP_USER` set
once a channel is registered. See `GUIDE.md`, "Channels", and `common/Inc/can_channels.h` for the wire format.

The GPS and IMU are channels like any other, sent by `telemetry_node` with the names of `common/Inc/std_channels.h`
(`gps_pos`, `gps_vel`, `gps_fix`, `gps_time`, `imu_acc`, `imu_lin`, `imu_gyro`, `imu_quat`, `imu_peak`, `imu_stat`). GPS
channels go out per new position (`gps_fix` and `gps_time` at least once a second, `gps_pos` and `gps_vel` only after
the first fix). The IMU channels go out every 1000 / `TELEMETRY_IMU_RATE_HZ` ms while the IMU is running, `imu_peak`
every 100 ms, `imu_stat` once a second, also when the sensor is not found.

## Firmware update over the air

A node is updated from the PC through the vehicle ECU. The PC runs `tools/ota.py`, the ECU checks the signature and
relays the image over CAN (IDs `0x600..0x6FF`, 256 B blocks with CRC and retry), then sends COMMIT. The node swaps flash
banks, boots in trial and confirms itself after 10 s. If the new image does not confirm, the old one runs again. The
protocol is in `common/Inc/can_proto.h` ("Over-the-air firmware update") and `Core/Inc/ota.h`.

Only the firmware lead can sign: the private key `keys/ota_signing_key.pem` is not in git, and the ECU accepts only
images signed with it (do not make a new one with `keygen`). Ask the firmware lead for a copy and put it at
`keys/ota_signing_key.pem`, or set `OTA_SIGNING_KEY` to its path. Signing needs `pip install cryptography`
(or `sudo apt install python3-cryptography`).

To update a node, build and push in one step. The node id is the app's `APP_NODE_ID`, the ECU is at 192.168.1.51:

```sh
./node ota <app> [--node N] [--ip IP] [--key K] [--version V] [--no-build]
./node ota-info <app|node id> [--ip IP]       # what the node runs now
```

A node that was updated over the air cannot be flashed over the probe any more (`./node flash` refuses it): use
`./node ota` again. What `./node ota` runs, for reference: it builds, then signs and pushes `build/can_node.bin`:

```sh
python3 tools/ota.py sign build/can_node.bin --key keys/ota_signing_key.pem --target can_node [--version V]
python3 tools/ota.py push 192.168.1.51 build/can_node.ota --node 3
```

(`push` also signs when given the `.bin` with `--key K --target can_node`.)

The ECU side (UDP, trial and rollback, `info`, errors) is described in the ECU repo README. The node image has no
embedded version: pass `--version` or it uses `git describe`. Image size is 64..65536 B. The node needs the ECU repo's
vehicle ECU firmware on the other end; the ECU holds the public key that checks the signature.

## SWD diagnostics

Global status structs, read with gdb or Cortex-Debug through the Black Magic Probe (`./node log` reads `g_node_log`
for you):

| Symbol | Content |
|---|---|
| `g_can_node` | CAN init result, counters (heartbeat, channel data and description frames sent), bus-off, PSR/ECR |
| `g_gps` | GPS parser state and last fix (only in an app built with the `gps` driver) |
| `g_imu` | BNO086 state, packet and I2C error counters (only in an app built with the `bno086` driver) |
| `g_ota_stats` | CAN OTA counters: commands, blocks ok / duplicate, CRC failures, timeouts, updates |
| `g_node_log` | Log ring buffer written by `node_log()` in the app and the harness |

The Black Magic Probe needs `set mem inaccessible-by-default off` in gdb before it will read SRAM at `0x2000xxxx`.

## Hardware notes

- **Clock.** 250 MHz from a 25 MHz HSE crystal.
- **One tick.** SysTick runs at 1 kHz and drives both `HAL_IncTick()` and, once the kernel is up, `_tx_timer_interrupt()`
  (`stm32h5xx_it.c`). Keep `TX_TIMER_TICKS_PER_SECOND` at 1000. ThreadX provides `PendSV_Handler`; do not define it. ISRs
  may call ThreadX services with `TX_NO_WAIT`. SysTick has priority 4, PendSV/SVC 15.
- **Watchdog.** The IWDG (about 2 s) starts early in `main()` and is frozen while a debugger halts the core. The led, can
  and ota threads must report in, or the node resets.
- **Error_Handler()** fast-blinks the status LED in a busy loop (for example HSE failed to start).
- **CAN.** FDCAN1 RX PA11 / TX PA12 (AF9) to a TCAN332 (no standby pin). The node has no termination; the ECU provides it,
  so the ECU must be at one end of the bus. RX is interrupt driven (FDCAN1_IT0, priority 6) because the H5 FDCAN RX
  FIFO0 has only 3 elements.
- **UART.** `node_uart_*` uses USART1 (AF7): PB6 = TX (`PIN_CS0`), PB7 = RX (`PIN_CS1`), header J4 pins 7/8, interrupt
  driven with a 512 byte buffer. The `gps` driver wires the Adafruit Ultimate GPS (MTK3339) to it: PB6 to the GPS RX, PB7
  from the GPS TX, 9600 baud. The node's I2C2 SDA is PB13 (not PB12). J4 pins 4-6 are the SPI pins (`node_spi_*`, bit
  banged, up to 1 MHz).
- **Pins.** Header J4 pins 4..9 are PB3..PB8, called `PIN_SCK`, `PIN_MISO`, `PIN_MOSI`, `PIN_CS0`, `PIN_CS1`, `PIN_CS2`.
  Each is free until a GPIO use, a pulse counter, PWM, SPI or the UART claims it; a second claim fails with a log line. All six
  can count pulses (EXTI3..EXTI8, falling edge). Five can make PWM (`node_pwm_*`): PB4 and PB7 on TIM1, PB5 and PB6 on
  TIM3, PB8 on LPTIM2; pins of one timer share a frequency (1 Hz to 100 kHz, 30 Hz on PB8). The timer kernel clocks are
  250 MHz (APB dividers 1), LPTIM2's is set to PCLK1.
- **I2C.** `node_i2c_*` uses I2C2 on header J5: PB13 = SDA, PB10 = SCL (AF4), external 4.7 k pull-ups, 100 or 400 kHz.
  Clock stretching is allowed; a stuck bus is recovered (clock out, STOP, peripheral reset) at `node_i2c_begin()` and
  after a bus error.
- **IMU.** The `bno086` driver: BNO086 breakout in I2C mode (PS0/PS1 low) on header J5, address 0x4A (0x4B with the
  address jumper; both are tried). RST (active low) = header J4 pin 5 = `PIN_MISO` = PB4 (GPIO, not JTAG NJTRST), INT
  (active low) = J4 pin 6 = `PIN_MOSI` = PB5, polled once per ms. The driver hardware-resets the sensor at start-up and
  whenever it is lost (no report for 1 s or an I2C error streak), and reads packets only while INT is asserted (a 2 ms
  gap between the 4 byte header read and the full read is still required).
- **Background tasks.** Up to 2, priority 21 (below the app thread at 20), 2 KB stacks, 5 tick time slice. Their stacks
  are only in the image when an app starts a task.
- **LED D2 (PC12)**, owned by the led thread in `Core/Src/app_threadx.c`, polled every 50 ms:

| Pattern | Meaning |
|---|---|
| 5 Hz blink | CAN init failed |
| 3 short blinks, then a pause (2 s period) | Safe mode, or the app is stuck (`user_loop()` has not returned for 2 s) |
| App controls it | The app called `node_led`; the base pattern is off |
| Mostly on (900 ms on / 100 ms off) | Base pattern, "running" |

The base shows no GPS state. `telemetry_node` shows its GPS fix itself with `node_led()`: 500 ms on / 500 ms off without
a fix, 900 / 100 with one.
