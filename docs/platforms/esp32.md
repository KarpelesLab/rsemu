# `esp32` and `esp32s3` — Espressif's parts, for the Blockstream Jade and Jade Plus

Consumed by [`machines/esp32.machine`](../../machines/esp32.machine),
[`machines/esp32s3.machine`](../../machines/esp32s3.machine),
[`src/dev/esp32`](../../src/dev/esp32), [`tests/esp32_board.rs`](../../tests/esp32_board.rs)
and [`tests/esp32s3_board.rs`](../../tests/esp32s3_board.rs). The cores are
[`cpu.xtensa`](../../src/cpu/xtensa) in its `esp32` (LX6) and `esp32s3` (LX7)
configurations.

## Why the boards exist

The [Blockstream Jade](https://github.com/Blockstream/Jade) (MIT) is a Bitcoin
signing device: an ESP32-D0WDQ6-V3 with 4 MiB of flash and PSRAM, a 1.14″
135×240 ST7789, a camera for QR codes, buttons and a wheel (Jade v1.1). The
Jade Plus is the same firmware on an ESP32-S3-PICO-1-N8R8 — 8 MiB of flash and
8 MiB of octal PSRAM in the package — with a 1.9″ 320×170 ST7789 and its camera
on LCD_CAM. Their published firmware is an ESP-IDF app image with no
second-stage bootloader (issues #144 and #145). The boards' pins and sizes come
from Jade's own `configs/sdkconfig_dev_jade_v1_1.defaults`,
`configs/sdkconfig_dev_jade_v2.defaults` and `main/Kconfig.projbuild`.

## The cores

Both parts have two cores, PRO (`PRID` 0xCDCD) and APP (0xABAB). The APP core
is **held in reset** out of power-on and released by the PRO core: on the
ESP32 through DPORT's `APPCPU_CTRL_A..C` (reset, clock gate, run-stall), on
the S3 through `SYSTEM_CORE_1_CONTROL_0`. Both drive the core's `reset` input
and its `hold` input, which parks it — nothing executes and `CCOUNT` stands
still — while it is in reset, gated or stalled. RTC_CNTL's software stall and
CPU resets, and the timer groups' watchdog CPU resets, reach the same inputs.
The two cores are **coupled** to the scheduler (`interleave = 1000`): a core
asleep in `WAITI` reports itself parked until its next enabled `CCOMPARE`
match and takes its turn last, an input one core raises for the other (a
cross-core interrupt, the release from reset) reaches it at the instruction
that raised it, and two cores both awake run at most 1000 cycles apart.

Both parts take data from the instruction bus (`0x4000_0000`–`0x5000_0000`)
only as aligned words ("non-word-aligned access will cause a CPU exception",
ESP32 TRM v5.9 §3.3.1, S3 TRM v1.8 §4.3.1); the core raises
`LoadStoreErrorCause` for a byte or misaligned access there
(`Config::word_only`).

## The memory map

| | ESP32 | ESP32-S3 |
| --- | --- | --- |
| internal ROM (stand-in) | `0x4000_0000` 384 KiB; data ROM `0x3ff9_0000` 64 KiB | `0x4000_0000` 384 KiB; ROM 1 again at `0x3ff0_0000` |
| boot trampoline (rsemu's) | `0x4006_0000` 256 B | `0x4006_0000` 256 B |
| instruction RAM | SRAM 0, `0x4007_0000` 192 KiB | SRAM 0 `0x4037_0000` 32 KiB, SRAM 1 `0x4037_8000` 416 KiB |
| data RAM | SRAM 2 `0x3ffa_e000` 200 KiB, SRAM 1 `0x3ffe_0000` 128 KiB | SRAM 1 `0x3fc8_8000` 416 KiB (the same memory), SRAM 2 `0x3fcf_0000` 64 KiB |
| RTC FAST / SLOW | `0x3ff8_0000` and `0x400c_0000` / `0x5000_0000` | `0x600f_e000` / `0x5000_0000` |
| flash through the cache | DROM `0x3f40_0000` 4 MiB, IROM `0x400c_2000`–`0x40c0_0000` | DBUS `0x3c00_0000`, IBUS `0x4200_0000`, 32 MiB each |
| PSRAM through the cache | `0x3f80_0000` 4 MiB | through the same MMU, bit 15 of an entry |
| peripherals | `0x3ff0_0000`–`0x3ff7_ffff` | `0x6000_0000`–`0x600c_ffff` |

The machine files carry every block's map line with its TRM table. The
ESP32's SRAM 1 word-reversed instruction-bus view at `0x400a_0000` is not
mapped.

## How it boots

rsemu ships no part of Espressif's mask ROM, and nothing is derived from it.
[`esp32.boot`](../../src/dev/esp32/boot.rs) does what the ROM and the
second-stage bootloader leave behind for an app, from the image format and
the TRMs: at bind and at every reset it reads the ESP-IDF app image
(`esp_app_format.h`) at flash offset `app-offset` (0x10000 by default),
**maps** each flash-resident segment's 64 KiB pages through the cache MMU (on
both cores' tables on the ESP32), **copies** every other segment into RAM,
checks the checksum and the chip id, and starts the PRO core at a trampoline
of rsemu's own that sets the stack and `PS` a ROM leaves and jumps to the
entry.

The APP core's trampoline jumps to the address ESP-IDF gives
`ets_set_appcpu_boot_addr`. That is the **one ROM function modelled**, in the
stand-in ROM at the address Espressif's published ROM linker script gives it
(`0x4000689c` on the ESP32, `0x40000720` on the S3), by its documented ABI: a
windowed call with the entry in `a2`, kept in `DPORT_APPCPU_CTRL_D` (ESP32) or
`SYSTEM_CORE_1_CONTROL_1` (S3). The rest of the stand-in ROM is the ISA
manual's window-exception handlers (§4.7.1.6), `j .` at every other vector,
and zeros (`ILL`) — so a call into any other ROM function stops at an illegal
instruction at that function's address.

`--media rom=...` (and `rom-data=` for the ESP32's data ROM) loads a ROM
image instead: the user's own dump, raw. It is never committed and nothing in
this repository fetches it (the issue's `esp-rom-elfs` source has no licence
this project has confirmed). With one, the APP core is left at the ROM's own
reset vector. ROM functions that rely on the ROM's own boot having
initialised its data may not work, since the direct boot skips it.

## What is modelled

| Block | ESP32 | ESP32-S3 | Notes |
| --- | --- | --- | --- |
| interrupt matrix | in DPORT | `esp32s3.intmatrix` | 69 / 99 sources; ORed; the cores' internal numbers disconnected |
| DPORT / SYSTEM | `esp32.dport` | `esp32s3.system` | APP core control, cross-core interrupts, cache flush done, the rest stored |
| RTC_CNTL | `esp32.rtc-cntl` | same | reset reasons, software resets and stalls, RTC watchdog and timer, retention, sleep answered with a wake-up |
| eFuse | `esp32.efuse` | same | minted from `seed`: MAC, package, revision 3; flash-encryption and secure-boot keys as data |
| cache MMU | `esp32.cache` | `esp32s3.cache` | per-CPU tables on the ESP32, one shared on the S3; normal PSRAM mode |
| flash, PSRAM | `flash.spinor` cs 0, `psram.qspi` cs 1 | same | the S3's octal PSRAM answers as a QSPI part on the bus |
| SPI | `esp32.spi` SPI0–3 | memory SPI0/1, GP-SPI2/3 | user transactions, flash commands, the ESP32's SPI DMA, the S3's GDMA |
| UART0–2 | `esp32.uart` | same | 128-byte FIFOs on character ports |
| timer groups | `esp32.timg` | same | two timers, MWDT, slow-clock calibration |
| system timer | — | `esp32s3.systimer` | two units, three comparators |
| GPIO | `esp32.gpio` | same | pins as wires, simple-output routing, pin interrupts |
| I2C | `esp32.i2c` | same | master command list |
| LEDC | `esp32.ledc` | same | registers, a per-channel level for a backlight |
| camera | `esp32.i2s` (camera mode) | `esp32s3.lcd-cam` + `esp32s3.gdma` | frames from `camera.sensor` into RAM by DMA |
| SHA, AES, RSA | `esp32.sha/aes/rsa` | same | CPU-driven modes |
| USB Serial/JTAG | — | `esp32s3.usb-serial-jtag` | the serial endpoint on a character port |
| SYSCON, RNG | `esp32.syscon`, `esp32.rng` | same | the ECO bit; a seeded stream |

Everything completes in the register write that starts it except the timers,
watchdogs, the RTC timer and the cameras, which run on the scheduler's integer
ticks.

## What runs

`tests/esp32_board.rs` and `tests/esp32s3_board.rs` boot a bare-metal app
image built with the Xtensa core's own assembler (`tests/esp32/program.rs`)
and check that it prints a banner on UART0 out of a flash-mapped string, reads
the eFuse MAC, calls flash-mapped code, drives GPIO 2, takes three timer
alarms (TIMG0 on the ESP32, the system timer on the S3) through the interrupt
matrix to CPU interrupt 9 while sleeping in `WAITI`, paints the whole ST7789
glass by DMA (the ESP32's SPI DMA, the S3's GDMA), and starts the APP core through the stand-in
`ets_set_appcpu_boot_addr` and DPORT/SYSTEM; the S3 also maps a PSRAM page and
reads it back. The panel's picture hashes to `0x834e46faeaf94cf5` (ESP32) and
`0xf50d0c50827b77de` (S3), and each board snapshots mid-run and resumes to the
same state hash.

## What is left

- **Jade's own firmware** needs its ROM calls: ESP-IDF links many ROM
  functions (`esp_rom_printf`, the cache and SPI flash helpers, `ets_delay_us`,
  the CRC and MD5 routines). With no ROM image they stop at `ILL`; with the
  user's own ROM image they run, as far as they do not depend on the ROM's
  boot-time state.
- Transparent flash decryption and external memory encryption; secure boot
  verification. The eFuses carry the keys as data only.
- The octal PSRAM's own command set, EXTMEM's cache control registers (storage), HMAC and the
  Digital Signature peripheral, the S3's DMA-mode SHA and AES.
- USB OTG on the S3 (a dwc2-class core): a placeholder. Jade Plus's TinyUSB
  CDC console needs it; the USB Serial/JTAG console works.
- BLE and Wi-Fi: register placeholders; no radio and no host-facing BLE
  controller model.
- IO_MUX, RTC IO, SENS, the permission controller, the PID controller:
  storage only. GPIO matrix routing of peripheral signals to pins.
- The ESP32's GPIO interrupt has one source for both cores here (on silicon
  each core sees its own `GPIO_INTERRUPT_PRO/APP`), and the ESP32's
  edge-type timer sources are not driven.
- Light and deep sleep, the ULP coprocessors, touch, SDIO, Ethernet, RMT,
  MCPWM, PCNT, TWAI.
- From the core: a gdb register map (Espressif's per-chip layout is not
  published outside GPL sources), the S3's PIE vector instructions, and the
  Debug Option's triggers. `param engine` does not apply: there is no Xtensa
  lift.
