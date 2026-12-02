# CAN-Node

Firmware for the CAN node (STM32H503, ThreadX) on the Baja vehicle, plus a harness for writing your own app on it, a
PC simulator and the `node` command line tool.

```
sensors -> CAN node(s) --CAN 500k--> vehicle ECU (see the ECU repo: Stevens-SAE-Baja/ECU) ~~ radio ~~ base station
```

The nodes only talk CAN. The vehicle ECU, the base station and the dashboard are in the ECU repo
(`git@github.com:Stevens-SAE-Baja/ECU.git`).

The harness has not been run on hardware yet. Expect to find bugs, and tell the firmware lead.

## Quick start

```sh
git clone git@github.com:Stevens-SAE-Baja/CAN-Node.git
cd CAN-Node
git submodule update --init                 # the 4 submodules: ThreadX, CMSIS core, cmsis-device-h5, HAL
sudo apt install gcc-arm-none-eabi cmake gcc python3
```

```sh
./node list                          # the apps there are
./node new <name>                    # start your own app from the template
./node sim <app> [--seconds N]       # run it on this PC with fake inputs (no board needed)
./node build <app>                   # build the firmware for the board
./node flash <app> [--no-power]      # build, then program the board through a Black Magic Probe
./node log [--once]                  # show what the app logged (node_log) through the probe
./node check                         # test everything: sim and board build of every app, no warnings allowed
```

The simulator needs only `gcc` and `python3`. Building needs `arm-none-eabi-gcc` and `cmake`. Flashing needs a Black
Magic Probe on the board's SWD header.

Read `can_node/GUIDE.md` to write an app. It covers the three functions an app has, recipes, sending on channels, pins,
the rules, LED codes and troubleshooting.

Suggested workflow: one git branch per app, and run `./node check` before you open a pull request.

## Layout

| Path | What |
|---|---|
| `node` | The command line tool (Python 3, standard library only) |
| `can_node/GUIDE.md` | How to write an app |
| `can_node/apps/` | Apps: `starter` (template), `telemetry_node` (default), `examples/01_blink` .. `06_imu_gps` |
| `can_node/harness/` | `Src/`, `Inc/`: the layer between apps and the board (`node_board.c`, `node_common.c`, `node_fault.c`); `sim/`: the PC simulator |
| `can_node/Core/Src/` | Board firmware: `main.c`, `app_threadx.c` (LED and thread setup), `can_if.c` (FDCAN1), `gps.c` (NMEA on USART1), `imu.c` (BNO086 on I2C2), `ota.c` + `ota_port.c` (CAN firmware update), `wdg.c` (watchdog) |
| `can_node/Core/Inc/board.h` | Pin map |
| `can_node/CMakeLists.txt`, `can_node/STM32H503xx_FLASH.ld` | Build and linker script |
| `common/Inc/can_proto.h` | The CAN contract (see below) |
| `cmake/` | `stm32h5_threadx.cmake` (ThreadX + HAL libraries, link, .hex/.bin, `flash`), `arm-none-eabi.cmake` |
| `tools/` | `bmp_flash.py` (probe flasher, used by `node` and the `flash` target), `ota.py` (signing and pushing node images) |
| `keys/` | `ota_signing_pub.pem`; the private signing key is git-ignored |
| `third_party/` | Submodules: ThreadX, CMSIS core, cmsis-device-h5, stm32h5xx HAL |

Hardware schematics are kept separately from this repo.

## CAN contract

`common/Inc/can_proto.h` is the CAN contract. It exists in both this repo and the ECU repo. Change it in both, in the
same way, and the two copies must stay identical.

## Build options

`./node build <app>` configures and builds `can_node/build`. By hand:

```sh
cmake -S can_node -B can_node/build -DUSER_APP=telemetry_node      # Debug by default
cmake --build can_node/build -j
```

| Option | Default | |
|---|---|---|
| `-DUSER_APP=` | `telemetry_node` | App folder under `can_node/apps`, for example `examples/01_blink` |
| `-DNODE_ID=n` | `APP_NODE_ID` of the app | Node id 0..15; each node on the bus needs a unique id |
| `-DNODE_GPS=ON\|OFF` | `APP_USE_GPS` of the app | Build the GPS driver (`gps.c`) |
| `-DNODE_IMU=ON\|OFF` | `APP_USE_IMU` of the app | Build the BNO086 IMU driver (`imu.c`) |
| `-DIMU_RATE_HZ=n` | `50` | IMU report rate, 1..100 Hz |

An app sets its defaults in its `app.cmake`. The image must fit in 64 KB of flash and 32 KB of RAM (the other half of
flash holds the update). The toolchain is `arm-none-eabi-gcc` on PATH (or `-DARM_TOOLCHAIN_PATH=...`). `flash` uses a
Black Magic Probe over SWD through `tools/bmp_flash.py`; `-DBMP_PORT=/dev/ttyACMx` overrides auto-detect.

`./node flash` refuses a board that runs from the other flash bank (SWAP_BANK set, so its last update came over the
air). Flashing it over the probe would corrupt it. Ask the firmware lead to unswap it first.

## CAN protocol

Classic CAN 2.0, 500 kbit/s, 11-bit IDs, FDCAN1 on PA11 (RX) / PA12 (TX), AF9, TCAN332 transceiver, kernel clock HSE
25 MHz, 80 % sample point. Node -> ECU only. The full contract is in `common/Inc/can_proto.h`.

ID = `0x200 | type << 4 | node` (node 0..15, type 0..15); node data is `0x200..0x2FF`. All frames are DLC 8, little
endian.

| Type | Name | Content |
|---|---|---|
| 0x0 | HB (every node, 1 s) | uptime ms, capability bits (`CAN_CAP_GPS`, `CAN_CAP_IMU`, `CAN_CAP_USER`), protocol version, sequence |
| 0x1 | GPS_POS | latitude, longitude (deg x 1e7, i32) |
| 0x2 | GPS_VEL | altitude (cm), ground speed (cm/s), course (deg x 100) |
| 0x3 | GPS_STAT | fix valid, GGA quality, satellites, HDOP x 100, fix age ms |
| 0x4 | GPS_TIME | UTC ms of day, day, month, year - 2000 |
| 0x5 | IMU_ACCEL | x, y, z int16 in 0.01 m/s^2 (with gravity), accuracy 0..3, sample sequence |
| 0x6 | IMU_LINACC | same layout, gravity removed |
| 0x7 | IMU_GYRO | x, y, z int16 in 0.1 deg/s, accuracy 0..3, sample sequence |
| 0x8 | IMU_QUAT | rotation vector i, j, k, real, int16 Q14 (16384 = 1.0) |
| 0x9 | IMU_STAT (1 s) | state (`CAN_IMU_STATE_*`: absent / init / running / error), rotation accuracy, heading accuracy deg x 100, resets, I2C errors, rate Hz |
| 0xA..0xF | App channels 0..5 | 8 bytes, layout chosen by the app; at most one frame per channel per 10 ms. Sent with `CAN_CAP_USER` set |

GPS frames go out as a POS / VEL / STAT / TIME group about once per second (POS and VEL only after the first fix;
STAT + TIME at least every 1000 ms). IMU ACCEL / LINACC / GYRO / QUAT go out every 1000 / `IMU_RATE_HZ` ms while the
IMU is running; IMU_STAT is always sent by an IMU build, even when the sensor is not found. The vehicle ECU currently
ignores the app channels (it counts them in `g_nodes.rx_bad`), so use another node, a USB-CAN adapter or the simulator
to see them.

## Firmware update over the air

A node is updated from the PC through the vehicle ECU. The PC runs `tools/ota.py`, the ECU checks the signature and
relays the image over CAN (IDs `0x600..0x6FF`, 256 B blocks with CRC and retry), then sends COMMIT. The node swaps flash
banks, boots in trial and confirms itself after 10 s. If the new image does not confirm, the old one runs again. The
protocol is in `common/Inc/can_proto.h` ("Over-the-air firmware update") and `can_node/Core/Inc/ota.h`.

Only the firmware lead can sign: the private key `keys/ota_signing_key.pem` is not in git, and the ECU accepts only
images signed with it (do not make a new one with `keygen`). Everybody else flashes with `./node flash`.

In this repo use `tools/ota.py` only to sign a node image and push it. The image is `can_node/build/can_node.bin`:

```sh
python3 tools/ota.py sign can_node/build/can_node.bin --key keys/ota_signing_key.pem --target can_node [--version V]
python3 tools/ota.py push 192.168.1.51 can_node/build/can_node.ota --node 3
```

The ECU side (UDP, trial and rollback, `info`, errors) is described in the ECU repo README. The node image has no
embedded version: pass `--version` or it uses `git describe`. Image size is 64..65536 B. The node needs the ECU repo's
vehicle ECU firmware on the other end; the ECU holds the public key that checks the signature.

## SWD diagnostics

Global status structs, read with gdb or Cortex-Debug through the Black Magic Probe (`./node log` reads `g_node_log`
for you):

| Symbol | Content |
|---|---|
| `g_can_node` | CAN init result, counters, bus-off, PSR/ECR |
| `g_gps` | GPS parser state and last fix |
| `g_imu` | BNO086 state, raw reports, I2C error counters |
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
- **GPS.** Adafruit Ultimate GPS (MTK3339) on USART1 (AF7): PB6 = TX (to GPS RX), PB7 = RX (from GPS TX), header J4
  pins 7/8. The node's I2C2 SDA is PB13 (not PB12). J4 pins 4-6 are SPI1-capable but pins 5/6 carry the IMU RST / INT wires.
- **IMU.** BNO086 breakout in I2C mode (PS0/PS1 low) on header J5, I2C2: PB13 = SDA, PB10 = SCL (AF4), external 4.7 k
  pull-ups, address 0x4A (0x4B with the address jumper; both are tried). RST (active low) = header J4 pin 5 = PB4 (GPIO,
  not JTAG NJTRST), INT (active low) = J4 pin 6 = PB5 (EXTI5, falling edge). The driver hardware-resets the sensor at
  start-up and whenever it is lost (no report for 1 s or an I2C error streak), and reads packets only while INT is
  asserted (a 2 ms gap between the 4 byte header read and the full read is still required).
- **LED D2 (PC12)**, owned by the led thread in `can_node/Core/Src/app_threadx.c`, polled every 50 ms:

| Pattern | Meaning |
|---|---|
| 5 Hz blink | CAN init failed |
| 3 short blinks, then a pause (2 s period) | Safe mode, or the app is stuck (`user_loop()` has not returned for 2 s) |
| App controls it | The app called `node_led`; the base pattern is off |
| 1 Hz, half on | Base pattern, GPS on, no fix yet |
| Mostly on (900 ms on / 100 ms off) | Base pattern, GPS has a valid fix, or GPS is off ("running") |
