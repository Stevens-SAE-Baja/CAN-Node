# Vehicle telemetry over HaLow (STM32H5 + ThreadX)

GPS position from the vehicle is carried over CAN to a vehicle ECU, over a Wi-Fi HaLow (802.11ah) link to a base
station ECU, and over Ethernet to a PC dashboard.

```
GPS -> CAN node(s) --CAN 500k--> vehicle ECU ~~ HaLow ~~ base station ECU --Ethernet--> PC dashboard
(USART1)  STM32H503   bus        STA .51                 AP .50                         tools/telemetry_dash.py
```

The base station polls the vehicle ECU's `telem` over the HaLow bridge and caches the reply; the PC only ever talks
to the base station (UDP 4210). The ECUs are transparent L2 bridges between Ethernet and HaLow, so the vehicle ECU
is also reachable from the PC.

## CAN node apps

Writing your own code for the CAN node? You do not need to touch the firmware: see `can_node/GUIDE.md`.
`./node list`, `./node new <name>`, `./node sim <app>`, `./node flash <app>` and `./node log` do the work.

## Projects

Each firmware project is a standalone CMake project sharing ThreadX / HAL / CMSIS (`cmake/`).

| Dir | Board (hardware in `../electrical/`) | MCU | Role | Default IP |
|---|---|---|---|---|
| `can_node/` | CAN I/O Node v1 (`can_node/`) | STM32H503RBT6 (128 KB / 32 KB) | Reads GPS on USART1, publishes node data over CAN | - |
| `vehicle_ecu/` | Electronic Control Unit v1 (`central_telemetry_computer/`) | STM32H563RIT6 (2 MB / 640 KB) | HaLow STA, CAN node table, UDP service | 192.168.1.51 |
| `base_station/` | Electronic Control Unit v1 (`central_telemetry_computer/`) | STM32H563RIT6 | HaLow AP, polls the vehicle, UDP service | 192.168.1.50 |
| `ecu_platform/` | (shared) | STM32H563 | Board support for both ECUs, not a project | - |

## Build and flash

```sh
git submodule update --init                 # first clone only
tools/fetch_mm_iot_sdk.sh                   # ECUs only: Morse Micro MM-IoT-SDK 2.14.3 into third_party/mm-iot-sdk
cmake -S vehicle_ecu -B vehicle_ecu/build   # or base_station, can_node; Debug by default
cmake --build vehicle_ecu/build -j
cmake --build vehicle_ecu/build --target flash
cmake --build vehicle_ecu/build --target flash_mmfw   # ECUs, once per board: MM6108 firmware into the flash store
```

- Needs `arm-none-eabi-gcc` on PATH (or `-DARM_TOOLCHAIN_PATH=...`) and Python 3. `flash` uses a Black Magic Probe over
  SWD through `tools/bmp_flash.py` (talks GDB remote directly; no ARM GDB needed). `-DBMP_PORT=/dev/ttyACMx` overrides
  auto-detect.
- `flash` powers the board from the probe (`monitor tpwr enable`) by default. Configure with `-DBMP_TPWR=OFF` when the
  board has its own supply.
- The SDK, MM6108 firmware and BCF are not in the repo (Morse Micro licenses). The BCF is linked into the ECU images;
  the MM6108 firmware is not, it lives in a permanent flash store (below).

**ECU flash map** (STM32H563, 2 x 1 MB banks, 8 KB sectors):

| Region | Address | Size | Contents |
|---|---|---|---|
| Bank 1 app slot | `0x08000000` | 816 KB | Application (linker `FLASH` length; oversized app = link error) |
| Bank 1 store | `0x080CC000` | 208 KB | MM6108 firmware half (32-byte header + payload) |
| Bank 2 app slot | `0x08100000` | 816 KB | Inactive slot: OTA target (see Firmware update over the air) |
| Bank 2 store | `0x081CC000` | 208 KB | MM6108 firmware half |

- `flash_mmfw` (`tools/mk_mmfw_store.py` splits `mm6108.mbin` into `mmfw_half0/1.bin`, `bmp_flash.py` writes both) is needed
  once per board and again whenever the SDK firmware changes. `flash` erases only the image length, never the store, and
  `bmp_flash.py` refuses an image that would overlap it.
- Halves are found by the index in their header, not by address, so the layout survives a bank swap. The loader checks
  both headers and a CRC-32 of the whole firmware before each radio boot.
- Store missing or corrupt: the radio does not start and `g_mm_log` shows `MM6108 firmware store missing/corrupt: flash it
  with the flash_mmfw target (...)`.

**can_node:** node id, GPS, IMU and loop period come from the app's `app.cmake` (`APP_NODE_ID`, `APP_USE_GPS`,
`APP_USE_IMU`, `APP_LOOP_MS`; each node on the bus needs a unique id). `-DUSER_APP=<app>` picks the app (default
`telemetry_node`, the vehicle's GPS and IMU node; other apps send no GPS or IMU frames). `-DNODE_ID=n`, `-DNODE_GPS=ON|OFF` and `-DNODE_IMU=ON|OFF` override app.cmake when given;
`-DIMU_RATE_HZ=n` sets the IMU report rate 1..100 Hz (default 50).

**vehicle_ecu / base_station** (options of `ecu_platform.cmake`; both ends must use the same SSID, passphrase and
security):

| Option | Default | |
|---|---|---|
| `-DECU_WIFI_SSID=` | `ecu-halow` | 1..32 characters |
| `-DECU_WIFI_PASSPHRASE=` | `ecu-halow-pass` | 8..100 characters (SAE) |
| `-DECU_WIFI_SECURITY=` | `SAE` | `SAE` (WPA3) or `OPEN` |
| `-DECU_IP_ADDR=` | .51 vehicle / .50 base | static IPv4 of this ECU |
| `-DECU_WIFI_STA_POWER_SAVE=` | `OFF` | STA 802.11 power save |
| `-DMM_SDIO_CLK_HZ=` | `25000000` | `25000000` or `50000000` |
| `-DMMOSAL_HEAP_SIZE=` | `262144` | morselib heap, 65536..400000 bytes |
| `-DECU_WPA_DEBUG=ON` | OFF | hostap debug text into `g_mm_log` |

`base_station` also takes `-DVEHICLE_IP=a.b.c.d` (default 192.168.1.51, the vehicle to poll) and `-DBASE_POLL_MS=`
(default 100, 100..5000). The AP starts the SSID on US channel 44; the country is fixed to US.

## Layout

| Path | What |
|---|---|
| `can_node/` | CAN node: `Core/Src/gps.c` (NMEA on USART1), `imu.c` (BNO086 on I2C2), `can_if.c` (FDCAN1 frame TX), `apps/telemetry_node` (builds and schedules the GPS and IMU frames), `app_threadx.c` (LED + thread setup) |
| `vehicle_ecu/` | `app.c` (hooks), `can_if.c` (FDCAN1 RX), `nodes.c` (node table), `service.c` (UDP service) |
| `base_station/` | `app.c` (hooks), `base_poll.c` (vehicle poller), `service.c` (UDP service) |
| `ecu_platform/` | Shared ECU support; `ecu_platform.cmake` provides `ecu_firmware(<target> ROLE STA\|AP ...)` |
| `ecu_platform/Core/Src/` | `main.c`, `app_threadx.c`, `eth_if.c` + `lan8742.c` (Ethernet), `netif.c` (ARP / ICMP / UDP), `bridge.c` (L2 bridge), `svc_common.c` (service helpers), `sd_spi.c` + `fx_sd_driver.c` (FileX over SPI, linked but unused by the apps) |
| `ecu_platform/Core/Src/mmport/` | Morselib port: ThreadX OS layer, SDMMC1 SDIO, RNG, firmware store reader (`mm_fw_store.c`), embedded BCF, `mm_log.c`, `wifi.c` |
| `ecu_platform/Core/Src/ota_relay.c`, `Core/Inc/ota_relay.h`, `vehicle_ecu/Core/Src/ota_relay_port.c` | ECU -> CAN node update relay (vehicle only) |
| `ecu_platform/Core/Src/ota.c`, `ota_hw.c`, `Core/Inc/ota.h` | OTA update: protocol + state machine (`ota.c`, port-independent), STM32 flash / option byte / IWDG shim and thread (`ota_hw.c`), protocol description (`ota.h`) |
| `ecu_platform/ota.cmake`, `ecu_version.cmake` | Embedded OTA public key and build version string |
| `ecu_platform/mmiot_sdk.cmake`, `mmiot_sources.cmake` | SDK library and source lists for the HaLow stack |
| `common/Inc/can_proto.h` | CAN contract shared by node and ECU |
| `cmake/` | `stm32h5_threadx.cmake` (ThreadX + HAL libraries, link, .hex/.bin, `flash`), `arm-none-eabi.cmake` |
| `tools/` | `telemetry_dash.py/.html` dashboard, `bmp_flash.py` flasher, `ota.py` OTA client, `ota_pubkey_c.py`, `mk_mmfw_store.py` firmware store image tool, `fetch_mm_iot_sdk.sh` |
| `third_party/` | Submodules: ThreadX, CMSIS core, cmsis-device-h5, stm32h5xx HAL, FileX; git-ignored `mm-iot-sdk` |

Per project: `Core/Inc/board.h` is the pin map, `main.c` does HAL init (HSE -> PLL1 250 MHz, VOS0, 5 WS) and starts the
kernel, `tx_application_define()` creates the threads.

## CAN protocol

Classic CAN 2.0, 500 kbit/s, 11-bit IDs, FDCAN1 on PA11 (RX) / PA12 (TX), AF9, TCAN332 transceiver, kernel clock HSE
25 MHz, 80 % sample point. Node -> ECU only; the vehicle ECU never transmits. The full contract is in
`common/Inc/can_proto.h`.

ID = `0x200 | type << 4 | node` (node 0..15, type 0..15); node data is `0x200..0x2FF` (ECU filter: ID 0x200, mask
0x700). All frames are DLC 8, little endian.

| Type | Name | Content |
|---|---|---|
| 0x0 | HB (every node, 1 s) | uptime ms, capability bits (`CAN_CAP_GPS`, `CAN_CAP_IMU`), protocol version, sequence |
| 0x1 | GPS_POS | latitude, longitude (deg x 1e7, i32) |
| 0x2 | GPS_VEL | altitude (cm), ground speed (cm/s), course (deg x 100) |
| 0x3 | GPS_STAT | fix valid, GGA quality, satellites, HDOP x 100, fix age ms |
| 0x4 | GPS_TIME | UTC ms of day, day, month, year - 2000 |
| 0x5 | IMU_ACCEL | x, y, z int16 in 0.01 m/s^2 (with gravity), accuracy 0..3, sample sequence |
| 0x6 | IMU_LINACC | same layout, gravity removed |
| 0x7 | IMU_GYRO | x, y, z int16 in 0.1 deg/s, accuracy 0..3, sample sequence |
| 0x8 | IMU_QUAT | rotation vector i, j, k, real, int16 Q14 (16384 = 1.0) |
| 0x9 | IMU_STAT (1 s) | state (`CAN_IMU_STATE_*`: absent / init / running / error), rotation accuracy, heading accuracy deg x 100, resets, I2C errors, rate Hz |

GPS frames go out as a POS / VEL / STAT / TIME group about once per second (POS and VEL only after the first fix;
STAT + TIME at least every 1000 ms). The vehicle ECU keeps one entry per node (16); a node is online if any frame
arrived within 2.5 s. IMU ACCEL / LINACC / GYRO / QUAT go out every 1000 / `IMU_RATE_HZ` ms while the IMU is running;
IMU_STAT is always sent by an IMU build, even when the sensor is not found. The CAN node sends these frames from its
app `apps/telemetry_node` (the base firmware only sends the heartbeat), and the heartbeat sets `CAN_CAP_GPS` /
`CAN_CAP_IMU` once the app has sent a frame of that group.

## UDP service

UDP port 4210 on each ECU's IP; send an ASCII command, get one JSON object back (integers only).

**Vehicle ECU** (192.168.1.51)

| Command | Reply |
|---|---|
| `status` | Radio / link status (role, ip, uptime_ms, link_up, rssi, bssid, chan, rc, bridge, heap_free, fatal). `bridge` holds uint32 wrapping counters: `wlan_rx`, `wlan_tx` (frames bridged from Ethernet only), `wlan_tx_ok` (every frame accepted by the radio, including locally originated ones), `wlan_tx_fail`, `eth_rx`, and byte totals `wlan_rx_bytes` / `wlan_tx_bytes` plus `can` {init, bus_off, tec, rec, rx} and `nodes_online`, `imu_nodes` (online nodes with the IMU running) |
| `telem [first_id]` | Node table snapshot, at most 1200 bytes: role, link, rssi, `can`, and `nodes` (id, online, age_ms, uptime_ms, caps, ver, `gps` or null, `imu` or null) |
| `node <id>` | Full table entry of one node (adds hb_seq, hb_count, frames, gps_groups) |

`telem` pages when the nodes do not fit in 1200 bytes: offline nodes drop their `gps` and `imu` (null) first, then the list stops
and the reply ends with `"next":<id>`; ask again with `telem <id>`. `next` is absent when the list is complete. A full node (GPS + IMU, all fields at their
extremes) is at most 580 bytes, so at least one always fits in a page.

`imu` is null until the node sent an IMU frame, else `{"age_ms","state","acc":[x,y,z]` (0.01 m/s^2)`,"lin":[x,y,z]`
(0.01 m/s^2)`,"gyr":[x,y,z]` (0.1 deg/s)`,"q":[i,j,k,w]` (Q14)`,"rpy":[roll,pitch,heading]` (0.01 deg)`,"acc_q","gyr_q",
"rv_q","hdg_acc"` (deg x 100)`,"lin_pk"` (peak |linear accel| over the last 1 s, cm/s^2)`,"resets","i2c_err","hz"}`.
`rpy` is aerospace ZYX from the quaternion; roll / pitch are in the sensor frame, heading is the compass heading of the
sensor +X axis, `(90 deg - yaw_enu) mod 360` (the BNO08x rotation vector is ENU, magnetic north), 0..35999. The
conversion is `imu_rpy()` in `vehicle_ecu/Core/Src/service.c`; no mounting offset is applied yet.

```sh
echo status    | nc -u -w1 192.168.1.51 4210
echo telem     | nc -u -w1 192.168.1.51 4210
echo "telem 4" | nc -u -w1 192.168.1.51 4210
echo "node 0"  | nc -u -w1 192.168.1.51 4210
```

**Base station** (192.168.1.50)

| Command | Reply |
|---|---|
| `status` | Same radio / link fields (`rssi` is null on the AP, `ap_stas` = authorized stations) plus `poll` {polls, replies, lost, rtt_last, age_ms} |
| `vehicle` | The cached vehicle `telem` reply: `{"ok":1,"have":..,"age_ms":..,"rtt_ms":..,"polls":..,"replies":..,"lost":..,"consec_lost":..,"vehicle":<telem>}` (`have` 0 and `"vehicle":null` until the first reply) |

```sh
echo status  | nc -u -w1 192.168.1.50 4210
echo vehicle | nc -u -w1 192.168.1.50 4210
```

The poller (UDP source port 4212; 4211 is the OTA port) sends `telem` every `BASE_POLL_MS` with one request outstanding; a reply counts if it
arrives within the period (max 1000 ms), otherwise it is lost. It does not follow `next`, so only the first page is
cached. Unknown commands return `{"ok":0,"err":"bad command"}`.

## Dashboard

```sh
python3 tools/telemetry_dash.py --sim      # simulated base station + vehicle, no hardware
python3 tools/telemetry_dash.py            # PC on 192.168.1.0/24, base station at 192.168.1.50
```

Then open <http://localhost:8081>. Options: `--base IP`, `--udp-port`, `--http-port`, `--bind`, `--hz` (vehicle poll
rate, default 10), `--log-hz` (CSV rate, default 2), `--timeout-ms`, `--log PATH`, `--no-log`. Live widgets are driven by a
server-sent-event stream (`/api/stream`) that emits only when the base ECU has new data (every `BASE_POLL_MS`). It sends only `vehicle` and `status` to the base station (read-only),
keeps an hour of history and a GPS trail, and logs a CSV (`telemetry_<timestamp>.csv` in the current directory,
git-ignored). Stdlib Python 3 only. The map uses Leaflet / OpenStreetMap; without internet it falls back to an offline
track plot. Two radio throughput charts (packets/s received, sent, failed; and bytes/s received, sent) are derived from the base ECU's `status` bridge counters (sent uses `wlan_tx_ok`, falling back to `wlan_tx` on older firmware; byte rates need `wlan_*_bytes`) and logged as CSV columns `wlan_rx_pps`, `wlan_tx_pps`, `wlan_tx_fail_pps`, `wlan_rx_Bps`, `wlan_tx_Bps`. The Motion view shows the IMU data of the vehicle's IMU node (`imu` object of `telem`).

## Firmware update over the air

Both ECUs take a new application over UDP port 4211 (the CAN nodes are updated through the vehicle ECU, see below), the base station over Ethernet and the vehicle
ECU through the HaLow link. The image goes into the inactive bank's app slot (`0x08100000`), is verified, and the
SWAP_BANK option bit is toggled followed by a reset. The old image stays in the other bank; the MM6108 firmware stores
are never touched. Protocol: header of `ecu_platform/Core/Inc/ota.h`.

```sh
python3 tools/ota.py keygen                          # once: keys/ota_signing_key.pem (git-ignored, keep it safe) + keys/ota_signing_pub.pem
cmake -S vehicle_ecu -B vehicle_ecu/build            # embeds keys/ota_signing_pub.pem (-DECU_OTA_PUBKEY=path to override)
cmake --build vehicle_ecu/build -j
python3 tools/ota.py info 192.168.1.51
python3 tools/ota.py push 192.168.1.51 vehicle_ecu/build/vehicle_ecu.bin --key keys/ota_signing_key.pem
python3 tools/ota.py sign vehicle_ecu/build/vehicle_ecu.bin --key keys/ota_signing_key.pem   # -> vehicle_ecu.ota, push that later
```

- `push` = BEGIN (the board checks the signature, erases the slot) -> sliding window of 1 KB writes (`--window`, default
  6; per-request timeout/retry, resumes after a lost link) -> VERIFY (SHA-256 of the flash, vector table, signature) ->
  COMMIT -> waits for the board to restart, checks `info` shows the new version -> CONFIRM. `--no-commit` stops after
  VERIFY, `--no-confirm` leaves the board in trial. `confirm <ip>`, `abort <ip>` do what they say.
- The manifest (signed with ECDSA P-256) holds target type (vehicle / base / CAN node), size, SHA-256 and a version
  string. The image carries its own version (`git describe --always --dirty` + build time, `ota_fwinfo`); `sign` copies
  target and version from it. A board only accepts its own target type and images signed for the key it was built with.
  Without the key file the firmware still builds (CMake warning) but refuses every update ("no key").
- Trial / rollback: after COMMIT the new image boots in TRIAL (TAMP backup register). It must be CONFIRMed over the
  network within 180 s or it resets; after 3 unconfirmed boots the bank swap is undone and the old image runs again. No
  update can be started while in TRIAL. An unresponsive firmware is reset by the IWDG (16 s, frozen while a debugger
  halts the core) and counts as a trial.
- `info` shows target, version, boot state and trial count / time left, swap bit, OTA state, bank-select mode and
  whether a public key is present.
- Chicken and egg: each board needs one probe flash of an OTA-capable image (`flash`) plus `flash_mmfw` for both bank
  stores. After an OTA the SWAP_BANK bit stays set; `flash` writes by logical address (the running bank), not verified with the probe's flash driver yet (TODO-HW). Reflashing during a trial is detected (version
  guard) and not rolled back.
- Erase bank select (`FLASH_NSCR.BKSEL` is physical, ignores SWAP_BANK): confirmed on silicon 2026-11-20 (H503 bench
  test: SWAP_BANK=1, BKSEL=0 erased the bank at logical 0x0801xxxx). The ECU still verifies it at run time on sector 101
  before any other erase; `info` reports `bksel mode` (physical).
- Not authenticated: INFO / STATUS / CONFIRM / ABORT (a LAN peer can abort a running update or confirm a trial); code
  is authenticated by the signature only. No anti-rollback counter: an older signed image can be pushed.

### CAN node update (through the vehicle ECU)

The PC pushes to the vehicle ECU (UDP 4211, request target = 1 + node id); the ECU checks the signature and the
SHA-256 / CRC-32 of the bytes it relays, streams them to the node over CAN (`common/Inc/can_proto.h`, 256 B blocks with
CRC and retry) and only then sends COMMIT. The node swaps banks, boots in trial and confirms itself after 10 s.

```sh
python3 tools/ota.py sign can_node/build/can_node.bin --key keys/ota_signing_key.pem --target can_node [--version V]  # -> can_node.ota
python3 tools/ota.py push 192.168.1.51 can_node/build/can_node.ota --node 3     # or the .bin plus --key / --target can_node
python3 tools/ota.py info 192.168.1.51 --node 3                                 # running CRC, boot state, session, bus age
python3 tools/ota.py abort 192.168.1.51 --node 3
```

- The node image has no embedded version: `--version` or `git describe`. Manifest format 2 carries the image CRC-32 in
  `flags` (signed); ECU manifests stay format 1. Image size 64..65536 B.
- `push` refuses a node that is off the bus or in TRIAL (wait 10 s after its boot), sends at most 3 writes in flight
  (the ECU takes only contiguous data and answers `RESEND` after a lost datagram), and after COMMIT polls `info` until
  the running CRC equals the new image and the boot state is CONFIRMED. One relay or ECU session at a time.
- The ECU keeps the node's 10 s session alive during slow phases (QUERY every 3 s). Errors (node offline / trial /
  timeout / session lost / commit rejected) are reported by `push` from the relay status. Protocol: `ota_relay.h`.
- The base station answers node targets with `NOT_SUPPORTED`. The base poller now uses UDP source port 4212.

## SWD diagnostics

Global status structs, each with a magic first word (read with gdb or Cortex-Debug through the Black Magic Probe):

| Symbol | Where | Content |
|---|---|---|
| `g_gps` | can_node | GPS parser state and last fix |
| `g_imu` | can_node | BNO086 state, raw reports, I2C error counters |
| `g_can_node` | can_node | CAN init result, counters, bus-off, PSR/ECR |
| `g_nodes` | vehicle_ecu | Node table (16 entries) and rx counters |
| `g_can_status` | vehicle_ecu | CAN init result, counters, bus-off, PSR/ECR |
| `g_base_poll` | base_station | Poller statistics |
| `g_wifi_status` | both ECUs | Radio step / fail step, mmwlan status, versions, MAC, AP station table or STA state / RSSI / rate stats, heap, fatal info |
| `g_ota_status` | both ECUs | OTA state, error, boot state / trial count, bank-select mode, write counters |
| `g_bridge_status` | both ECUs | Bridge frame counters and forwarding table |
| `g_eth_status` | both ECUs | Ethernet init / PHY result, link, speed, frame and error counters, MAC |
| `g_mm_log` | both ECUs | Text log ring buffer (32 KB; morselib log at INFO, newlib `printf`) |

The Black Magic Probe needs `set mem inaccessible-by-default off` in gdb before it will read SRAM at `0x2000xxxx`.

## Hardware notes

- **Clock.** All boards run 250 MHz from a 25 MHz HSE crystal.
- **One tick.** SysTick runs at 1 kHz and drives both `HAL_IncTick()` and, once the kernel is up, `_tx_timer_interrupt()`
  (`stm32h5xx_it.c`). Keep `TX_TIMER_TICKS_PER_SECOND` at 1000; no TIM is used for the HAL tick. ThreadX provides
  `PendSV_Handler`; don't define it. ISRs may call ThreadX services with `TX_NO_WAIT`. Interrupt priorities have 4
  bits: SysTick 4, PendSV/SVC 15.
- **Error_Handler()** fast-blinks the status LED in a busy loop (for example HSE failed to start).
- **Ethernet (ECU).** LAN8742A over RMII, PHY address 0, MCU pins all AF11. The PHY has its own 25 MHz crystal and
  generates the 50 MHz REF_CLK (PA1), so its nRST (PC6, held low by R6) is released by the `eth` thread before
  `HAL_ETH_Init()`. MAC is locally administered, derived from the 96-bit UID.
- **Radio (ECU).** Quectel FGH100M (Morse Micro MM6108) over SDIO on SDMMC1, all AF12: CK PC12, CMD PD2, D0 **PB13**,
  D1 PC9, D2 PC10, D3 PC11. RESET_N PA9 (held low >= 20 ms), BUSY PA8, WAKEUP_IN PA10. SDMMC1 kernel clock is PLL1Q =
  100 MHz.
- **CAN.** FDCAN1 RX PA11 / TX PA12 (AF9) to a TCAN332 (no standby pin) on both boards. Termination is only on the ECU
  (split 2 x 60.4 R); the node has none, so the ECU must be at one end of the bus. RX is interrupt driven
  (FDCAN1_IT0, prio 5) because the H5 FDCAN RX FIFO0 has only 3 elements.
- **GPS (node).** Adafruit Ultimate GPS (MTK3339) on USART1 (AF7): PB6 = TX (to GPS RX), PB7 = RX (from GPS TX),
  header J4 pins 7/8. The node's I2C2 SDA is PB13 (not PB12). J4 pins 4-6 are SPI1-capable but pins 5/6 carry the IMU RST / INT wires.
- **IMU (node).** BNO086 breakout in I2C mode (PS0/PS1 low) on header J5, I2C2: PB13 = SDA, PB10 = SCL (AF4), external
  4.7 k pull-ups, address 0x4A (0x4B with the address jumper; both are tried). RST (active low) = header J4 pin 5 = PB4
  (GPIO, not JTAG NJTRST), INT (active low) = J4 pin 6 = PB5 (EXTI5, falling edge). The driver hardware-resets the sensor at
  start-up and whenever it is lost (no report for 1 s / I2C error streak), and reads packets only while INT is asserted
  (a 2 ms gap between the 4 byte header read and the full read is still required).
- **LEDs.**
  - CAN node, D2 (PC12): 1 Hz blink = no GPS fix, mostly on (900 / 100 ms) = valid fix, 5 Hz = CAN init failed.
  - ECU, D1 (PC7): mostly on (900 / 100 ms) = HaLow linked, 1 Hz = not linked, 5 Hz = radio boot failure / fatal error
    (also `Error_Handler()`).
  - ECU, D2 (PC8): on = Ethernet link up.
