# nRF52832 and nRF52840

Two boards, `nrf52832` and `nrf52840`: Nordic's Cortex-M4F Bluetooth parts,
as on the nRF52 DK (PCA10040) and the nRF52840 DK (PCA10056). They exist for
wallets whose Bluetooth co-processor is an nRF52 talking to the main MCU over
a UART or SPI (issue #72). The RADIO is modelled at packet level: what the
board transmits reaches the embedder, and what the embedder puts on the air —
through the record/replay seam — the board receives, timed at the bit rate.
Nothing RF is modelled, and the bridge to a real host's Bluetooth stack is the
embedder's.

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
* For the RADIO, CCM and AAR: the **nRF52840 Product Specification** v1.1
  (§6.20 RADIO, §6.4 CCM, §6.2 AAR) and the MDK's `nrf52.svd` and
  `nrf52840.svd` as shipped in **nrfx 2.0.0** (BSD-3-Clause, the same terms).
  The **Bluetooth Core Specification** v5.4 for the CCM nonce and block
  formats (Vol 6 Part E §2), the encryption sample data the CCM is tested
  against (Vol 6 Part C §1), and the `ah` function the AAR computes (Vol 3
  Part H §2.2.2).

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
| `nrf.radio` | RADIO (ID 1) | Packet level: the PS's state machine and `STATE`, the shortcuts, `MODE` sampled at `TXEN`/`RXEN`, ramp-up 140 µs (40 µs fast), `tTXDIS` 6/4 µs, 1 or 2 Mbit/s bit timing, `PCNF0`/`PCNF1` packing with `MAXLEN` truncation and `PDUSTAT`, logical addresses, the CRC of `CRCCNF`/`CRCPOLY`/`CRCINIT`, TIFS enforced through `END_DISABLE` + `DISABLED_TXEN`/`RXEN`, device address match, RSSI. Packets go to and come from an air door (`air = "radio"`). |
| `nrf.ccm` | CCM + AAR (ID 15) | `ENABLE` picks: the CCM reads the PS's data structure (key, 39-bit counter, direction, IV) at `KSGEN` and encrypts or decrypts a packet at `CRYPT` as Bluetooth LE's AES-CCM, with `MICSTATUS`; the AAR resolves the address at `ADDRPTR + 3` against `NIRK` IRKs. Both inside the task. |
| `nrf.absent` | everything else | Reads zero, ignores writes. |

## Not here

* **RF.** No noise, collisions, sensitivity, modulation or whitening of the
  bits (both ends of a packet-level link are taken to whiten alike; what the
  transmitter was set to is reported). The long-range and IEEE 802.15.4
  modes are timed as 1 Mbit/s and their events (`PHYEND`, `CCA*`, `ED*`,
  `FRAMESTART`, `RATEBOOST`, `MHRMATCH`) are never generated; the bit counter
  (`BCMATCH`) is not modelled.
* **Byte orders the PS does not state.** The CCM's `KEY` and the AAR's IRKs
  are fed to AES most significant byte first, as the ECB's key is — the order
  under which the Core Specification's sample data comes out. The PS's tables
  do not say; the counter and IV orders, which they do, are as tabulated.
* **CCM timing.** `KSGEN` and `CRYPT` finish inside the task, not in the PS's
  `tkgen`; the radio reads and writes a packet whole at `ADDRESS`, which keeps
  the PS's on-the-fly orderings (`READY` → `KSGEN`, `ADDRESS` → `CRYPT`).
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
* `tests/nrf52_radio.rs`, on both boards: an image sends an ADV_IND on
  channel 37 from a TIMER compare through the PPI, and the air door sees the
  exact PDU with its first and last bits at the ticks the PS's timing gives,
  checked against the TIMER's captures of `READY` and `END` and an absolute
  instant; a connection-style exchange transmits, turns around through the
  shortcuts and hears the peer's packet — posted through the record/replay
  seam — starting exactly TIFS after its own last bit, with `CRCSTATUS` set;
  the exchange recorded and replayed reaches the same state hash.
* Every class has a snapshot round-trip test and the unit tests beside it,
  including the RNG's reproducibility from its seed, FIPS-197's AES vector
  through ECB, and the Bluetooth Core Specification's encryption sample data
  through the CCM, both ways.

## The air

`nrf.radio` opens a host object of kind `nrf-radio` under the name its `air`
property gives (`"radio"` on both boards). The embedder opens the same name
(`rsemu::dev::nrf52::air::open`) and:

* collects each transmitted packet — carrier, access address, PDU bytes, CRC,
  first and last bit in 16 MHz ticks — with `Air::poll`/`Air::drain`, and
  each reception with `Air::heard`;
* puts packets on the air by posting `Injection::encode` payloads to
  `air::channel(name)` on the machine's `Recorder`. They are delivered at a
  round boundary and wait on the air until the radio listens on their
  frequency, rate and address; a receiver already listening hears one at
  once.

A peer that must answer within the 150 µs turnaround runs the machine at a
scheduler quantum shorter than that, since it can only post between rounds.
`src/dev/nrf52/air.rs` has the payload format and the argument.
