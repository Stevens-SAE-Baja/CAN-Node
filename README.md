# STM32H5 + ThreadX firmware

Two boards, each a standalone CMake project, sharing ThreadX / HAL / CMSIS and the build rules.

| Project | Board (hardware in `../electrical/`) | MCU | Status LED |
|---|---|---|---|
| `can_node/` | CAN I/O Node v1 (`can_node/`) | STM32H503RBT6, 128 KB / 32 KB | D2 PC12 |
| `ecu/` | Electronic Control Unit v1 (`central_telemetry_computer/`) | STM32H563RIT6, 2 MB / 640 KB | D1 PC7; D2 PC8 = Ethernet link |

Both run at 250 MHz from a 25 MHz HSE crystal and currently blink the status LED at 1 Hz from a ThreadX thread.

## Build and flash

```sh
git submodule update --init                 # first clone only
cmake -S ecu -B ecu/build                   # or can_node; Debug by default
cmake --build ecu/build -j
cmake --build ecu/build --target flash      # Black Magic Probe over SWD (Tag-Connect TC2030)
```

- Needs `arm-none-eabi-gcc` on PATH (or `-DARM_TOOLCHAIN_PATH=...`) and Python 3. No ARM GDB needed:
  `tools/bmp_flash.py` speaks the GDB remote protocol to the probe directly (erase, write, verify, reset).
- `flash` runs `monitor tpwr enable` first, so the probe powers the board at 3.3 V. Configure with
  `-DBMP_TPWR=OFF` when the board is on its own 12 V supply. `-DBMP_PORT=/dev/ttyACMx` overrides auto-detect.

## Layout

| Path | What |
|---|---|
| `cmake/stm32h5_threadx.cmake` | Shared rules: ThreadX + HAL libraries, link, .hex/.bin, `flash` target |
| `cmake/arm-none-eabi.cmake` | Toolchain file |
| `tools/bmp_flash.py` | Black Magic Probe flasher (stdlib only) |
| `<board>/Core/Inc/board.h` | Pin map |
| `<board>/Core/Src/main.c` | HAL init, clock (HSE -> PLL1 250 MHz, VOS0, 5 WS), GPIO, `tx_kernel_enter()` |
| `<board>/Core/Src/app_threadx.c` | `tx_application_define()`: threads (**your code goes here**) |
| `<board>/Core/Inc/tx_user.h`, `stm32h5xx_hal_conf.h` | ThreadX config, enabled HAL modules |
| `<board>/Core/Startup/tx_initialize_low_level.S` | ThreadX low-level init (vector table, stack, priorities) |
| `third_party/` | Submodules: ThreadX, CMSIS core 5.9, cmsis-device-h5 v1.7.0, stm32h5xx HAL v1.7.0, FileX v6.4.5 (ECU only) |

## Notes

- **One tick.** SysTick runs at 1 kHz and drives both `HAL_IncTick()` and, once the kernel is up,
  `_tx_timer_interrupt()` (`stm32h5xx_it.c`). Keep `TX_TIMER_TICKS_PER_SECOND` at 1000; no TIM is used for the HAL tick.
- ThreadX provides `PendSV_Handler`; don't define it. ISRs may call ThreadX services with `TX_NO_WAIT`.
- Priorities: 4 bits. SysTick 4, PendSV/SVC 15 (lowest).
- `Error_Handler()` fast-blinks the status LED with a busy loop (e.g. HSE failed to start).
- ECU Ethernet: LAN8742A over RMII, PHY address 0, MCU pins all AF11. The PHY has its own 25 MHz crystal and
  *generates* the 50 MHz REF_CLK, so its nRST (PC6, held low by R6) is released by the `eth` thread before `HAL_ETH_Init()`.
  D2 is the link LED (on = link up). MAC is locally administered, derived from the 96-bit UID.
- ECU ping self-test (`net_selftest.c`, an ARP + ICMP echo responder, not a stack): the board answers at
  `192.168.1.50` by default; change with `cmake -S ecu -B ecu/build -DECU_IP_ADDR=a.b.c.d`. Put the PC on the same subnet and `ping` it.
- ECU Ethernet status can be read over SWD: `g_eth_status` (first word is magic `0xE7400001`; init/PHY result, link, speed,
  frame and error counters, MAC).
- ECU SD card (J1) on SPI1, all AF5: SCK PB3, MISO PB4, MOSI PB5, CS PB6 (GPIO, idle high); no card-detect pin. `sd_spi.c` is an SPI-mode
  block reader and writer (390 kHz to identify, then 12.5 MHz); FileX (`third_party/filex`, `FILEX` flag of `stm32h5_threadx_firmware`) mounts it through
  `fx_sd_driver.c`. The `sd` thread (`sd_test.c`) runs once: mount, list the root directory, close. It also
  (re)writes `/hi_gabe.txt` ("from ecu") and reads it back; nothing else on the card is touched. Results over SWD: `g_sd_status` (magic `0x5DCA0001`) and the
  text listing `g_sd_listing`. This FileX source tree has **no exFAT** (FAT12/16/32 only; an exFAT card sets `fs_type` 0xEF and `boot_error` 4);
  GPT cards are reported (`boot_error` 2), not handled.
- ECU: MPU region 0 makes 0x08FFF000-0x08FFFFFF non-cacheable for UID/calibration reads (cacheable reads BusFault).
- ECU radio (Quectel FGH100M, Morse Micro MM6108) over SDIO on SDMMC1, all AF12: CK PC12, CMD PD2, D0 **PB13** (PC8 is the D2 link LED),
  D1 PC9, D2 PC10, D3 PC11. RESET_N is PA9 and must be held low >= 20 ms (R16 1k into 2.2 uF) for a deterministic reset; BUSY is PA8,
  WAKEUP_IN PA10 (inputs). SDMMC1 kernel clock is PLL1Q = 100 MHz (PLLQ = 5; SPI1/2/3, RNG etc. on PLL1Q share it).
  `radio.c` is only a bring-up probe (reset, enumerate, CCCR/CIS, MM6108 chip ID in 1-bit and 4-bit mode, then a clock speed step at 10 / 25 / 50 MHz with the CCCR 0x13 high-speed switch,
  1000 iterations of chip ID + 64-byte CMD53 CIS read per point, fastest clean point kept); results in `g_radio_status`
  (magic `0x7AD10001`) over SWD. Bulk access uses SDIO function 2 (64 KB windows, 512-byte blocks, hardware flow control). `mm_selftest.c` then runs
  pre-firmware tests (OTP, MTIME, Morse bus test at 0x80100000, throughput) with results in `g_mm_selftest` (magic `0x3E5E0001`); `g_radio_cfg` (hwfc, max_point, run_selftest, rerun, run_count, fw_boot, fw_hs_test, gpio_speed, negedge, ck_speed, load_point, run_point) lets a debugger re-run the probe and self-test with different settings without reflashing (write `rerun = 1`). Defaults: SDMMC1 pins at `VERY_HIGH` (50 MHz data writes need it: at `HIGH` the first one hangs the card), rising clock edge (`negedge` 0; falling is worse), hwfc on, probe/self-test at 25 MHz. `mm_fwboot.c` then loads the MM6108 firmware + FGH100M-H BCF at 25 MHz (`load_point` 1), boots it, switches to 50 MHz (`run_point` 2) and runs a light link check (falls back to 25 MHz on any failure); the heavy 50 MHz write test is opt-in (`fw_hs_test`). Results in `g_mm_fwboot` (magic `0xF0B00001`). The binaries are not in the repo (Morse Micro binary license): run `tools/fetch_morse_firmware.sh` (clones pinned commit into git-ignored `third_party/morse-firmware`); `ecu/CMakeLists.txt` embeds `MORSE_FW_DIR`/`MORSE_FW`/`MORSE_BCF` when present, else the boot step reports "not embedded". Real Wi-Fi still needs the Morse Micro IoT SDK.
- CAN node: I2C2 SDA is PB13 (not PB12); PB3/PB4 reset as JTAG pins, set AF5 for SPI1.
