# `esp32` and `esp32s3` — Espressif's parts, for the Blockstream Jade and Jade Plus

Consumed by [`machines/esp32.machine`](../../machines/esp32.machine),
[`machines/esp32s3.machine`](../../machines/esp32s3.machine),
[`src/dev/esp32`](../../src/dev/esp32), [`tests/esp32_board.rs`](../../tests/esp32_board.rs)
and [`tests/esp32s3_board.rs`](../../tests/esp32s3_board.rs). The cores are
[`cpu.xtensa`](../../src/cpu/xtensa) in its `esp32` (LX6) and `esp32s3` (LX7)
configurations.

## Why the boards exist

The [Blockstream Jade](https://github.com/Blockstream/Jade) is a Bitcoin
signing device: an ESP32-D0WDQ6-V3 with 4 MiB of flash and PSRAM, a 1.14″
135×240 ST7789, a camera for QR codes, buttons and a wheel (Jade v1.1). The
Jade Plus is the same firmware on an ESP32-S3-PICO-1-N8R8 — 8 MiB of flash and
8 MiB of octal PSRAM in the package — with a 1.9″ 320×170 ST7789 and its camera
on LCD_CAM. Their published firmware is an ESP-IDF app image with no
second-stage bootloader (issues #144 and #145). Jade's repository is
GPL-3.0 as a collection ("individual source components can be used under
their specific licenses"); this project runs its published binaries as a
black box and reads none of its source. The boards' parts and pins come
from their published hardware design — the schematics and bills of
materials under `hardware/` in Jade's repository, facts about the boards —
and from what the firmware does when it runs.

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

The S3's LX7 carries the **Processor Instruction Extensions** (PIE) as
coprocessor 3 (`src/cpu/xtensa/pie`; S3 TRM v1.8 chapter 1): the register
file — `q0`–`q7`, `QACC_H`/`QACC_L`, `ACCX`, `SAR_BYTE`, `FFT_BIT_WIDTH`,
`UA_STATE`, with their `RUR`/`WUR` user registers 0–18 — and all 220
instructions: the loads, stores and moves the toolchain's `memset`/`memcpy`
and ESP-IDF's coprocessor-3 context switch run, and the vector arithmetic
(the `VADDS`/`VSUBS`/`VMUL`/`VMULAS` families, the FFT and complex-multiply
instructions, compares, min/max, ReLU, zips), every encoding checked against
the GNU assembler run as a tool; the manual's misprints are listed in the
module's documentation. The four GPIO instructions keep their output port
as a register: no board routes it to pins. Jade Plus's QR scanning (its
camera feed and decoder) runs without the arithmetic.

Both parts take data from the instruction bus (`0x4000_0000`–`0x5000_0000`)
only as aligned words ("non-word-aligned access will cause a CPU exception",
ESP32 TRM v5.9 §3.3.1, S3 TRM v1.8 §4.3.1); the core raises
`LoadStoreErrorCause` for a byte or misaligned access there
(`Config::word_only`).

## The memory map

| | ESP32 | ESP32-S3 |
| --- | --- | --- |
| internal ROM (stand-in) | `0x4000_0000` 448 KiB less the trampoline; data ROM `0x3ff9_0000` 64 KiB | `0x4000_0000` 384 KiB; ROM 1 again at `0x3ff0_0000` |
| boot trampoline (rsemu's) | `0x4006_ff00` 256 B | `0x4006_0000` 256 B |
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
[`esp32.boot`](../../src/dev/esp32/boot.rs) does what the ROM does at reset,
from the image format and the TRMs, and a **behavioural model of the ROM**
([`src/dev/esp32/rom`](../../src/dev/esp32/rom)) answers the calls ESP-IDF's
code makes into it.

Whenever the PRO core starts — power-on, a machine reset, and a reset of the
PRO core alone, which is how `esp_restart()` restarts — the boot looks at the
flash (`boot-mode`, default `auto`):

* **the second-stage bootloader** at the ROM's offset (0x1000 on the ESP32,
  0x0 on the S3), if there is a well-formed image there: every segment is
  copied to its load address, as the ROM loads one, and ESP-IDF's
  bootloader does the rest — partition table, OTA data, the app's segments,
  the cache MMU;
* otherwise **the app directly**, from `app-offset` (0x10000): its
  flash-resident segments' 64 KiB pages are **mapped** through the cache MMU
  (on both cores' tables on the ESP32) and every other segment is
  **copied**, which is what the two stages leave behind for an app — the
  path Jade's published images, which carry no bootloader, take on their own.

The PRO core starts at a trampoline of rsemu's own that sets the stack and
`PS` a ROM leaves and *calls* the entry with `CALLX4`, so the entry's window
has a caller for the overflow handlers to spill. The APP core's trampoline
calls the address ESP-IDF gives `ets_set_appcpu_boot_addr`, kept in
`DPORT_APPCPU_CTRL_D` (ESP32) or `SYSTEM_CORE_1_CONTROL_1` (S3).

## The ROM model

The stand-in ROM is zeros — `ILL` at every address — apart from the ISA
manual's window handlers at `VECBASE`, `j .` at the other vectors, a page of
rsemu's own helper code past every published symbol, and the tables ESP-IDF
reads in place (the ESP32's newlib `_ctype_`, the S3's `ets_rom_layout_p`).
The model is installed on both cores as their native handler
(`cpu::xtensa::native`, `ExportId::NATIVE_CODE`): an `ILL` at a ROM
function's address runs the function natively, reading the arguments of the
windowed call that got there and returning to its caller. The addresses come
from Espressif's ROM linker scripts (`components/esp_rom/<chip>/ld/*.ld`,
ESP-IDF, Apache-2.0) as symbol tables generated by
`scripts/gen-esp32-romsyms.py`; what each function does comes from ESP-IDF's
ROM headers and API documentation, the TRMs, the C standard, the GCC
internals manual, newlib's documented behaviour, and RFCs 1321, 1950 and 1951
and FIPS 180-4.

Modelled, about 300 entry points across the two ROMs:

| Group | Functions |
| --- | --- |
| console | `ets_printf` (C's `printf` without floating point), `ets_install_putc1/2`, `ets_install_uart_printf`, `ets_write_char_uart`, `uart_tx_one_char`, `uart_rx_one_char`, `uart_tx_switch`, `uart_div_modify`, flush and wait-idle |
| timing, CPU | `ets_delay_us` (a `CCOUNT` spin in the guest), `ets_get/update_cpu_frequency`, the crystal and APB rates, `rtc_get_reset_reason`, `software_reset(_cpu)`, `intr_matrix_set`, `ets_isr_mask/unmask`, `ets_intr_lock/unlock`, `_xtos_set_intlevel`, `xthal_*` |
| GPIO, eFuse, analog | `gpio_matrix_in/out`, `gpio_output_set`, `gpio_input_get`, the pad helpers, `ets_efuse_get_spiconfig`/`_wp_pad`, `rom_i2c_writeReg/readReg(_Mask)` (a register file), the S3's `wdt_hal_*` |
| caches, MMU | the ESP32's `Cache_Read_Enable/Disable`, `Cache_Flush`, `mmu_init`, `cache_flash_mmu_set`, `cache_sram_mmu_set`; the S3's `Cache_*` family, `Cache_Ibus/Dbus_MMU_Set`, `Cache_Set_IDROM_MMU_Size`, and XIP from PSRAM (`Cache_Count_Flash_Pages`, `Cache_Flash_To_SPIRAM_Copy`) |
| flash, PSRAM | `esp_rom_spiflash_*` (read off the array; program and erase as SPI NOR frames), `SPI_write_enable`, the S3's `esp_rom_opiflash_*` with the octal PSRAM's mode registers |
| hashes | `crc32/16/8_le/be`, `esp_crc8`, MD5, `ets_sha_*` (SHA-1/2) |
| C library | the memory, string, character-class and conversion functions, `qsort`, `div`, `rand`, `itoa`, `strtol` |
| libgcc | 64-bit integer arithmetic and bit counts, and the `double` and `float` soft-float routines on `crate::float`'s integer IEEE 754 |
| newlib stdio (ESP32) | `__sfp`, `__sinit`, `__swrite/sread/sseek/sclose`, `__sflush_r`, `_fflush_r`, `fflush`, `_fclose_r`, `__swbuf_r`, `strdup`, `getenv`, the non-reentrant `open/read/write/close`, the locks — calling ESP-IDF's syscall table |
| inflate | `tinfl_decompress` (DEFLATE and zlib, streaming) |

A function that calls back into guest code (a guest `putc`, a `qsort`
comparator, a lock or `_write_r` in ESP-IDF's syscall table) runs as a small
state machine in the helper code, which calls out with `CALLX8`; its state
is in the model's snapshot chunk. A call to a ROM address the model does not
cover prints a line on the console UART naming the address and the symbol
there (or the nearest below it) — `rsemu: the ROM function `X` (0x...) is
not modelled` — records it (`Boot::rom_diagnostics`), and takes the illegal
instruction exception, so the guest's own panic handler shows the call site.

### A ROM image instead

`--media rom=` (and `rom-data=` for the ESP32's data ROM) loads the user's
own ROM dump, raw, from `0x4000_0000` — up to 448 KiB on the ESP32, whose
last page the trampoline overlays, and 384 KiB on the S3 — and leaves the
model out: Espressif's own ROM code runs. It is never committed and nothing
in this repository fetches it (the issue's `esp-rom-elfs` source has no
licence this project has confirmed). The boot is the same, so the ROM's own
reset path does not run: ROM functions that depend on data its boot
initialises may not work, and the APP core is left at the ROM's reset
vector. This path is untested here, for want of a dump this project may use.

## What is modelled

| Block | ESP32 | ESP32-S3 | Notes |
| --- | --- | --- | --- |
| interrupt matrix | in DPORT | `esp32s3.intmatrix` | 69 / 99 sources; ORed; the cores' internal numbers disconnected; a source one core sees alone (the ESP32's `GPIO_INTERRUPT_PRO`/`APP`) |
| DPORT / SYSTEM | `esp32.dport` | `esp32s3.system` | APP core control, cross-core interrupts, cache flush done, the rest stored |
| RTC_CNTL | `esp32.rtc-cntl` | same | reset reasons, software resets and stalls, RTC watchdog and timer, retention, sleep answered with a wake-up |
| eFuse | `esp32.efuse` | same | minted from `seed`: MAC, package, revision 3; flash-encryption and secure-boot keys as data |
| cache MMU | `esp32.cache` | `esp32s3.cache` | per-CPU tables on the ESP32, one shared on the S3; normal PSRAM mode |
| flash, PSRAM | `flash.spinor` cs 0, `psram.qspi` cs 1 | same | the S3's octal PSRAM answers as a QSPI part on the bus |
| SPI | `esp32.spi` SPI0–3 | memory SPI0/1, GP-SPI2/3 | user transactions, flash commands, the ESP32's SPI DMA, the S3's GDMA |
| UART0–2 | `esp32.uart` | same | 128-byte FIFOs on character ports |
| timer groups | `esp32.timg` | same | two timers (the ESP32's LAC timer too, which `esp_timer` counts with), MWDT, slow-clock calibration |
| system timer | — | `esp32s3.systimer` | two units, three comparators |
| GPIO | `esp32.gpio` | same | pins as wires, simple-output routing, pin interrupts |
| I2C | `esp32.i2c` | same | master command list |
| LEDC | `esp32.ledc` | same | registers, a per-channel level for a backlight |
| camera | `esp32.i2s` (camera mode) | `esp32s3.lcd-cam` + `esp32s3.gdma` | frames from `camera.sensor` into RAM by DMA |
| SHA, AES, RSA | `esp32.sha/aes/rsa` | same | CPU-driven modes |
| USB Serial/JTAG | — | `esp32s3.usb-serial-jtag` | the serial endpoint on a character port |
| USB OTG | — | `usb.dwc2` (`variant = "esp32s3"`) | the part's ID and configuration registers; slave mode, and buffer DMA in device mode (`DIEPDMAn`/`DOEPDMAn`, which ESP-IDF's TinyUSB uses), its device half on the bus `usb` |
| EXTMEM | — | `esp32s3.extmem` | caches enabled out of reset as the ROM leaves them; every operation done at once |
| board I2C | `xpowers.axp192` (USB on `ACIN`) | `sgmicro.sgm7220`; `i2c.regfile` at 0x66 | the Jade Plus's power MCU is a stand-in (below) |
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
glass by DMA (the ESP32's SPI DMA, the S3's GDMA), and starts the APP CPU
through `ets_set_appcpu_boot_addr` and DPORT/SYSTEM; the S3 also maps a PSRAM
page and reads it back. The panel's picture hashes to `0x5c4935769c7a3435`
(ESP32) and `0xf50d0c50827b77de` (S3), and each board snapshots mid-run and
resumes to the same state hash.

`tests/esp_idf.rs` boots **real ESP-IDF images**: ESP-IDF v5.4.1's
`hello_world`, built for each part with its second-stage bootloader by
`scripts/build-esp-idf-images.sh` (Docker and Espressif's `espressif/idf`
image; nothing it builds is committed), runs from the ROM through the
bootloader, the partition table and the app's startup to `Hello world!` and
its restart countdown on both boards, and restarts through the ROM's boot
again.

Given **Jade's published firmware** (`RSEMU_JADE_FIRMWARE`, the decompressed
app images of the dev builds; run as a black box, never committed) on the
same flash, both boards reach **Jade's UI** — the main screen of a Jade with
no wallet, "Set Up Jade" — within fifteen seconds of virtual time, with no
ROM call unanswered and no restart:

* the **Jade v1.1** build on the `esp32` board: through its PSRAM, its
  AXP192 (on USB power: the board's `VUSB_VIN` is the PMIC's `ACIN`, and on
  battery an idle Jade goes to sleep), the one second of entropy it hashes
  by `esp_timer`'s clock (the LAC timer), and its OV2640 camera, whose
  `VSYNC` reaches the APP CPU's GPIO interrupt on GPIO 22;
* the **Jade Plus** build on the `esp32s3` board: through octal PSRAM and
  execute-in-place from it, PIE in `memcpy`/`memset`, NVS on the flash, its
  I2C parts at 0x47 and 0x66, TinyUSB on the USB OTG core, and its ST7789 on
  GP-SPI3.

**Jade is operated from the host keyboard.** Each board's buttons are a
`keypad.matrix` (a switch per button, its row tied to ground, each column a
pulled-up GPIO), pressed by name through the keypad's host object — the
record/replay seam's channel, so a recording replays the presses:

| Host key | Jade v1.1 (`esp32`) | Jade Plus (`esp32s3`) |
| --- | --- | --- |
| Left / Right | the wheel, a step back / forward (GPIO 37 / 39) | the side buttons, back / forward (GPIO 38 / 39) |
| Return | the wheel's push (GPIO 38) | the front button: select (GPIO 40) |
| F1 or `1` | the front button: select (GPIO 33) | — |

The pins are the ones the firmware configures its buttons on (the
schematics name the switches; their text layer is ambiguous about the
pins). The v1.1's first touch only wakes its UI. `tests/esp_idf.rs` steps
each board from its main screen through the menu and into "Set Up Jade".

Each needs its partition table where Jade keeps it: 0x9000 on the Jade
v1.1, 0x8000 on the Jade Plus; `build-esp-idf-images.sh` lays the images
out that way. The pins come from the boards' published schematics; nothing
of Jade's source is read.

## What is left

- No USB host enumerates the S3's OTG port yet (Jade's companion app talks
  over it), and BLE is not here: Jade is operated from its buttons only.
- The Jade Plus's power-management MCU (an STM32G030 at I2C address 0x66,
  running Blockstream's firmware) is a register-file stand-in: its protocol
  is documented nowhere this project may read, so battery and charge
  readings are zeros.
- ROM functions outside what ESP-IDF's bootloader, `hello_world` and Jade's
  startup call: each reports itself by name when reached. The newlib stdio
  model drops a read stream's unread input on a flush rather than seeking
  back, and sets an unbuffered stream up on its one-byte `_nbuf` rather than
  allocating a buffer.
- Transparent flash decryption and external memory encryption; secure boot
  verification. The eFuses carry the keys as data only; the ROM's
  `write_encrypted` family writes plaintext. Jade's production images are
  signed for secure boot.
- The octal PSRAM's own command set beyond its mode registers, HMAC and the
  Digital Signature peripheral, the S3's DMA-mode SHA and AES; the USB OTG
  core's DMA in host mode and its scatter/gather mode. Device-mode buffer
  DMA is modelled, but the board does not yet give `usbotg` the `space =`
  its bus master needs, so a host enumerating it would see AHB errors.
- BLE and Wi-Fi: register placeholders; no radio and no host-facing BLE
  controller model.
- IO_MUX, RTC IO, SENS, the permission controller, the PID controller,
  ASSIST_DEBUG, the SAR ADC, the USB PHY wrapper: storage only. GPIO matrix
  routing of peripheral signals to pins.
- The ESP32's edge-type timer interrupt sources are not driven.
- Light and deep sleep, the ULP coprocessors, touch, SDIO, Ethernet, RMT,
  MCPWM, PCNT, TWAI.
- From the core: a gdb register map (Espressif's per-chip layout is not
  published outside GPL sources) and the Debug Option's triggers. `param
  engine` does not apply: there is no Xtensa lift.
