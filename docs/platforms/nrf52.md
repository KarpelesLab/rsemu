# nRF52832 and nRF52840

Two boards, `nrf52832` and `nrf52840`: Nordic's Cortex-M4F Bluetooth parts,
as on the nRF52 DK (PCA10040) and the nRF52840 DK (PCA10056). They exist for
wallets whose Bluetooth co-processor is an nRF52 talking to the main MCU over
a UART or SPI (issue #72). The RADIO is not modelled yet, so they run
everything an nRF52 application does except talk over the air.

```
rsemu run nrf52832 --media firmware=app.bin
rsemu run nrf52840 --media firmware=app.bin
```

The `firmware` slot is the flash image from address zero: the vector table
first, as an application without a SoftDevice, or Nordic's MBR, is linked.
UARTE0 is the console.

## Sources

* Nordic **nRF52832 Product Specification** v1.4 and **nRF52840 Product
  Specification** v1.7: the memory map, the instantiation table, the
  peripheral interface (tasks, events, shortcuts, interrupts), EasyDMA, the PPI
  and every block modelled.
* Nordic's MDK as shipped in **nrfx v4.7.1** (`bsp/stable/mdk/nrf52`):
  `nrf52.svd`, `nrf52840.svd`, `nrf52.h`, `nrf52840.h`, `nrf52_bitfields.h`
  and the vector headers. **BSD-3-Clause**, © 2010–2026 Nordic Semiconductor
  ASA; the repository's `LICENSE` and each file's own header were checked
  before any of it was opened. Register offsets, field layouts, reset values,
  interrupt numbers and the FICR's enumerations and factory calibration words
  came from there. No code from it is reproduced.
* FIPS-197 for the AES the ECB block runs (through `purecrypto`).

No emulator source of any licence was consulted (`ROADMAP.md` §1).

## How the model is put together

`src/dev/nrf52/periph.rs` is the shape every Nordic block shares, written
once: `TASKS_*` below `0x100`, `EVENTS_*` from `0x100`, `SHORTS` at `0x200`,
`INTEN`/`INTENSET`/`INTENCLR` at `0x300`–`0x308`, one level-sensitive
interrupt per instance, the instance ID that is at once the base address
(`0x40000000 + ID * 0x1000`) and the interrupt number. Each class supplies
only its own tasks, events and registers.

**The PPI** (`nrf.ppi`) publishes an event fabric (`ExportId::NRF_EVENTS`).
Every block that names it (`ppi = ppi`) reports each event it generates by
absolute address; the fabric writes 1 to the `TEP` and `FORK.TEP` of every
enabled channel whose `EEP` matches, as a bus master on the board's `mem`
space. A task started through the PPI is therefore the very store firmware
would make. Events raised while a cascade is being written are queued, not
nested. The twelve pre-programmed channels (20–31) are wired as the PS
tabulates them.

**EasyDMA** reaches the Data RAM only (`0x20000000`–`0x3fffffff`). A pointer
elsewhere — the classic mistake of transmitting a string literal out of flash
— moves no bytes, which is one of the outcomes the PS allows ("may result in a
HardFault or RAM corruption") and the only deterministic one.

**Time.** HFCLK is a 64 MHz oscillator and the core's clock; TIMER, the serial
blocks and RNG count PCLK16M, a quarter of it; RTCs and the watchdog count the
32.768 kHz LFCLK, a separate oscillator. Every timed block is lazily advanced
with its next compare, character or timeout as its next event; nothing polls.

## What each block does

| Class | Blocks | Notes |
| --- | --- | --- |
| `nrf.power` | CLOCK + POWER (ID 0) | Oscillators "start" inside their task with the event set; `RESETREAS` latches `DOG` and `SREQ` from its `dog`/`sreq` inputs, which also reset the machine; `GPREGRET`/`GPREGRET2` survive a warm reset. |
| `nrf.nvmc` | NVMC, flash, UICR | Write-enable, program (bits only clear), page erase, erase-all, erase-UICR; flash and UICR are RAM-backed for reads with a write-side handler; a debugger's store is the loader's door. Instant. |
| `nrf.ficr` | FICR | Part code, variant, package, sizes, `DEVICEID`/`ER`/`IR`/`DEVICEADDR` drawn from the board `seed`. |
| `nrf.gpio` | P0, P1, GPIOTE | A wire per pin out (`p0_N`) and in (`in0_N`); GPIOTE task channels own their pins, event channels see edges; SENSE, `LATCH`, `DETECTMODE`, `EVENTS_PORT`. |
| `nrf.timer` | TIMER0–4 | Timer and counter modes, prescaler phase kept, 8–32-bit, 4 or 6 CC, both shortcut families. |
| `nrf.rtc` | RTC0–2 | 24-bit, prescaler, `TICK`/`OVRFLW`/`COMPARE`, `EVTEN` routing to the PPI. |
| `nrf.wdt` | WDT | `CRV`, `RREN`, the reload magic, `TIMEOUT` and the chip reset two LFCLK cycles later. |
| `nrf.rng` | RNG | One byte per 30 µs (120 µs with `DERCEN`) from a seeded stream; reproducible from `seed`; a reset rewinds. Publishes an entropy meter: the first bus read of each new `VALUE` byte counts one byte delivered; a re-read or a debug read counts nothing. |
| `nrf.ecb` | ECB | AES-128 of key and cleartext in RAM, by EasyDMA, inside the task. |
| `nrf.temp` | TEMP | A fixed die temperature (`celsius`, default 25). |
| `nrf.egu` | EGU0–5 / SWI0–5 | Sixteen trigger tasks and their events. |
| `nrf.serial` | UARTE/UART, SPIM, SPIS, TWIM | One class per shared ID, `ENABLE` picks the peripheral. UART(E) timed per character on a character port; SPIM and TWIM run a transaction inside its task on an SPI or I²C bus; SPIS is a slave with the semaphore. |
| `nrf.absent` | everything else | Reads zero, ignores writes. |

## Not here

* **The RADIO.** Item 3 of #72 — packet-level BLE advertising and connections
  to an emulated host — is not done. `0x40001000` is an `nrf.absent`, so a
  stack that waits for `EVENTS_READY` waits forever; the pre-programmed PPI
  channels that name it write into nothing.
* **CCM and AAR** (ID 15). The PS's CCM data structure (key, packet counter,
  direction and IV, and their byte order) could not be checked against the
  Product Specification while this was written, and a guessed layout that
  encrypts plausibly but differently from the part is worse than an absent
  block. ECB, which the SoftDevice and the BLE stacks also use, is modelled.
* SAADC, COMP/LPCOMP, QDEC, PWM, PDM, I2S, NFCT, MWU; on the 52840 USBD, QSPI
  and CryptoCell. All `nrf.absent`.
* The legacy SPI and TWI masters and TWIS; with one enabled, a serial instance
  does nothing.
* Timing on the wire for SPIM and TWIM, flash program and erase times,
  oscillator start-up times. System OFF stops nothing.
* The RTC's "CC within two ticks of COUNTER may be missed" caveat: compares
  here are exact.

## Tests

* `tests/nrf52_board.rs`, on both boards: a TIMER compare toggles P0.17
  through the PPI and a GPIOTE task while the core sits in `WFI`; UARTE0
  receives four bytes into RAM by EasyDMA and echoes them; the FICR and P1 are
  where each part has them.
* Every class has a snapshot round-trip test and the unit tests beside it,
  including the RNG's reproducibility from its seed and FIPS-197's AES vector
  through ECB.
