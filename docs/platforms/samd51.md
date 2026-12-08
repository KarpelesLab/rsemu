# ATSAMD51J20A

One board, `samd51j20a`: Microchip's ATSAMD51J20A, a Cortex-M4F with
FPv4-SP-D16 at up to 120 MHz, 1 MiB of flash in two banks, 256 KiB of SRAM
and 8 KiB of backup RAM, in the 64-pin package. It is the part the BitBox02
and BitBox02 Nova are built on (issue #140), and the board is the chip: the
BitBox's own peripherals — the secure chip on an I²C SERCOM, the OLED on an
SPI SERCOM, the microSD slot — are things a machine file adds around it.

```
rsemu run samd51j20a --media firmware=app.bin
```

The `firmware` slot is the flash image from address zero: the vector table
first, as a SAM D51 application or boot loader is linked. SERCOM0, as a
USART, is the console; the USB device is on the USB bus `usb`. SDHC0 drives
the card socket `sdhc0`, which `--drive sd=card.img` fills; the QSPI drives
the SPI bus `qspi`, on which nothing sits until an embedder attaches a serial
flash (a `flash.spinor` at chip select 0).

## Sources

* Microchip **SAM D5x/E5x Family Data Sheet**, DS60001507N: the memory map
  (§9.2), the NVM user row, calibration area and serial number (§9.4–9.6),
  the interrupt lines (Table 10-1), the core's configuration (§10.1.3), and
  the chapter of every block modelled, which each module's documentation
  cites.
* Microchip's **SAMD51 device family pack**, `Microchip.SAMD51_DFP` 3.10.283:
  `samd51a/include/samd51j20a.h`, `component/*.h`, `instance/*.h` and
  `pio/samd51j20a.h`. **Apache-2.0**, © 2026 Microchip Technology Inc.; the
  pack's `LICENSE.txt` and each header's own notice were checked before it
  was opened. Base addresses, register offsets and field positions, reset
  values, interrupt numbers, generic clock channel and DMA trigger numbers,
  `CHIP_DSU_DID` and the EIC pin functions came from there. No code from it
  is reproduced.
* FIPS-197 and NIST SP 800-38A and 800-38D for the AES modes (the cipher
  through `purecrypto`, GHASH written out in `aes.rs`, all tested against
  their vectors); FIPS 180-4 for the SHA compression the ICM
  runs (written out in `icm.rs`, tested against the DS's own example).
* The SD Association's **SD Host Controller Simplified Specification**
  3.00, which DS §40.6.1 defers to for SDHC0: the response layout, SDMA's
  boundaries and the ADMA2 descriptor format (§1.13).

No emulator source of any licence was consulted, and no vendor driver
(ASF4, Harmony) or BitBox02 firmware source was read (`ROADMAP.md` §1).

## How the model is put together

`src/dev/samd51/periph.rs` is the shape the SAM D5x blocks share, written
once. Their registers are packed 8-, 16- and 32-bit fields — a SERCOM's
`INTENCLR`, `INTENSET` and `INTFLAG` sit in one word — so a store is
decoded **by byte lane** and never merged into a read-back of the whole
word: a byte written to `INTENSET` must not write the word's `INTENCLR` lane
with what it reads. Each block says which interrupt lines it has and which
are high; a SERCOM has four, the DMAC five, the EIC sixteen, as the NVIC
table gives them. Blocks that run on a clock are advanced lazily, an enabled
interrupt's flag being the event.

Every `SYNCBUSY` reads zero: writes land at once, so a firmware's wait for
synchronisation ends at its first read.

## The clocks

`samd51.clocks` is OSCCTRL, OSC32KCTRL, GCLK and MCLK as one device with
four windows, because the rates depend on all four. It computes every
generator, peripheral channel and `CLK_CPU` as an exact rational — XOSC0/1
at the board's crystal rates, the DFLL48M at 48 MHz open loop or
`MUL × channel 0` closed loop, each DPLL at `f_ref × (LDR + 1 + LDRFRAC/32)`
from XOSC32K, an XOSC divided by `2 × (DIV + 1)`, or channel 1/2 — and
re-rates the clock objects the machine file names: `cpuclk`, and the
`gclk_*` channel clocks the timers, SERCOMs and USB count on. A generator or
channel that stops leaves its domain where it was, as `st.rcc` does.
Oscillators are ready, and PLLs locked, the moment they are enabled.

The RTC keeps a 32.768 kHz can of its own; `OSC32KCTRL.RTCCTRL` choosing a
1.024 kHz source reaches it on the `rtc1k` wire. The watchdog counts the
1.024 kHz `CLK_WDT_OSC`, a 32nd of the 32.768 kHz oscillator it is given.

## Events and waveforms

An event is a wire that pulses. Each generator the model has — the RTC's
periods, compares and overflow, the EIC's lines, each TC's and TCC's
overflow, retrigger, counter and match events, the DMAC's channels 0–3, the PAC's access error, each ADC's result-ready
and window events — is an output of its block,
wired in the machine file to the `samd51.evsys` input named for its
`CHANNELn.EVGEN` number (in decimal: `gen4` is `RTC_PER0`, `gen73` is
`TC0_OVF`); each EVSYS user output, `user0`…`user66`
for `USERm`, is wired to the block that acts on it: `PORT_EV0-3`, the DMAC's channels 0–7, each ADC's start and flush, each TCC's
`EV0`/`EV1` and match-channel inputs, each TC's `EVU`. A channel passes its
generator straight through on the asynchronous path, or detects the edges
`EDGSEL` asks for and pulses its users, setting `EVD`. Users act at once,
so `OVR` never rises. `src/dev/samd51/evsys.rs` has the account.

The TCs' and TCCs' waveform outputs `WO[x]` are wired to the PORT's
peripheral-function inputs — `fne_pa4` is function E on PA04, `TC0/WO[0]` —
for every pin the I/O multiplexing table gives them, so a pin carries the
waveform while its `PMUXn` selects that function. A TCC's waveform passes
through its output matrix, dead-time insertion, swap, pattern generator,
inversion and non-recoverable state as §49.6.3.8 orders them.

Event outputs and waveform edges are events of the lazy scheduler, at their
exact tick, but only while the output is wired and switched on: a TC that
nothing listens to is advanced as lazily as before.

## What is modelled

| Block | Class | Notes |
| --- | --- | --- |
| OSCCTRL, OSC32KCTRL, GCLK, MCLK | `samd51.clocks` | above; clock failure detection never fires, bus masks are storage |
| SUPC | `samd51.supc` | ideal supply: always ready, never browns out |
| PM | `samd51.pm` | `SLEEPCFG`/`SLEEPRDY`; every sleep mode idles in `WFI` |
| RSTC | `samd51.rstc` | `RCAUSE`; `SYSRESETREQ`, the watchdog and `RESETN` reset the machine |
| WDT | `samd51.wdt` | normal and window modes, early warning, `CLEAR` key; the user row's start-up values are not loaded |
| NVMCTRL | `samd51.nvmctrl` | flash, auxiliary space (CB, user row, signature pages, serial number from the seed), page buffer through `PBLDATA`, `WP`/`WQW`/`EB`/`EP`, automatic write modes, region locks, `BOOTPROT`, the security bit, bank swap; the SmartEEPROM (below); commands complete at once |
| DSU | `samd51.dsu` | `DID` (`0x60060304`), CRC32 over the bus, debug channels, CoreSight ROM table; chip erase and MBIST are not modelled |
| PAC | `samd51.pac` | protection per peripheral, enforced (below); access-error flags and interrupt; `INTFLAGAHB` never sets, the `ERR` event is not routed |
| CMCC, RAMECC | `samd51.cmcc`, `samd51.ramecc` | registers; no cache to keep, no RAM error ever |
| PORT | `samd51.port` | groups A and B, a wire per pin, pulls, `WRCONFIG`, the EIC lines a pin on function A feeds, peripheral-function inputs (the TC and TCC waveforms, the CCL's outputs) and outputs (`mux*`: the CCL, PDEC, PCC and I2S input pins, each live only on its own function), event actions |
| EIC | `samd51.eic` | sixteen lines and the NMI, edge or level, immediate (no filter or debounce latency); event outputs |
| EVSYS | `samd51.evsys` | 32 channels routing generators to users: asynchronous, or edge-detected with `EVD`; software events |
| SERCOM0–5 | `samd51.sercom` | USART on a character port or a `link` to another device (timed by `BAUD`), SPI master, I²C master (smart mode), DMA requests |
| TC0–TC5 | `samd51.tc` | 8/16/32-bit counters, prescaler, compares, overflow, one-shot, buffers, the four waveforms on `WO[0..1]`, capture from events or from the pins (`COPENx`), event inputs and outputs, overflow (with retriggers) and match DMA requests |
| TCC0–TCC4 | `samd51.tcc` | 24 or 16 bits; single- and dual-slope waveforms (`CCx[MSB]` ramp selection), `RAMP2`/`RAMP2A`/`RAMP2C`, dithering, polarity, output matrix, dead time, swap, pattern, `DRVCTRL`, circular buffers, capture, event inputs and outputs, recoverable faults (filters, keep, restart, halts, qualification and blanking judged continuously, capture actions) and non-recoverable ones with their filters, overflow and match DMA requests with `DMAOS` and the circular buffers' moved timing |
| RTC | `samd51.rtc` | 32/16-bit counters with compares, clock/calendar with alarms, periodic flags, backup registers, event outputs |
| DMAC | `samd51.dmac` | 32 channels, linked descriptors in SRAM, software and peripheral triggers, block/burst/transaction actions; an action completes at once, a software trigger inside its write and a peripheral request one CPU clock after it rises; event inputs on channels 0–7 and outputs on 0–3; a request a peripheral pulses is latched until an action takes it; the CRC engine: CRC-16 and CRC-32 from `CRCDATAIN` or a channel, memory CRC generation and monitoring |
| USB | `samd51.usb` | device mode at full speed on a USB bus: endpoint descriptors in SRAM, SETUP/IN/OUT, multi-packet, stalls, reset, SOF; a transaction is taken only if its token, a packet time before its end, found the bank armed (on `clock`, the 48 MHz reference) |
| ADC0, ADC1 | `samd51.adc` | conversions of millivolt levels (`ain-mv`, the supplies, the bandgap and sensors as properties), 8/10/12 bits, single-ended and differential, averaging and oversampling, offset/gain correction, the window monitor, free-running, DMA requests and DMA sequencing, start/flush event inputs; on ADC0, the PTC (below); no host–client pairing |
| DAC | `samd51.dac` | two 12-bit DACs or one differential, on `GCLK_DAC`: the 24-cycle conversion and 12-cycle pipeline, `DATA` writes or start events moving `DATABUF`, underrun, dithering (16 sub-codes), the third-order SINC interpolator (integrated or standalone into `RESULT`), EMPTY/RESRDY DMA requests and events; outputs in millivolts, DAC0 handed to the ADCs' and the AC's internal input; no start-up time or refresh |
| AC | `samd51.ac` | two comparators of millivolt levels (`AIN0..3`, the VDDANA scalers, the bandgap, DAC0), sampled on `GCLK_AC`: continuous and single-shot, 3/5-sample majority filters, hysteresis, swap, window mode, `INTSEL`/`WINTSEL` interrupts, level event outputs and start events, the `CMPn` pins |
| FREQM | `samd51.freqm` | generic clock channel 5 counted against channel 6 for `REFNUM` periods, from the exact rates `samd51.clocks` computes; `OVF` past 24 bits |
| AES | `samd51.aes` | AES-128/192/256 in ECB, CBC, OFB, CFB (8 to 128-bit segments), CTR (16-bit counter), CCM (CTR or CBC-MAC with `LOD`) and GCM (hash key, GHASH, `GFMUL`, `EOM` and `CIPLEN`), `XORKEY`, the two DMA requests |
| TRNG | `samd51.trng` | a word every 84 APB cycles from the board's seed; entropy meter |
| ICM | `samd51.icm` | SHA-1/224/256 over descriptor regions, one pass, digest written or compared; a pass ending on `EOM` leaves it idle for the next |
| PUKCC | `samd51.pukcc` | the PUKCL's services behind a stub ROM of ours (below) |
| QSPI | `samd51.qspi` | SPI mode with real word timing (`CSMODE`, `WDRBT`, `LOOPEN`, delays); serial memory mode with the 16 MiB window: instruction frames, `READ`/`READMEMORY`/`WRITE`/`WRITEMEMORY`, continuous read, `SMEMREG`; DMA requests. Option and dummy phases round up to whole bytes; scrambling uses a keystream of the model's own (the DS gives no algorithm) |
| PDEC | `samd51.pdec` | QDEC (X4, X2 and the secure configurations: angular and revolution counters, the index, quadrature and index errors, direction confirmed on its second step, velocity), HALL (code check, `MC0` on `CC0[2:0]`, the window counter and `WINERR`, direction) and COUNTER (prescaled clock or event counting, retrigger, period, compares) modes on pins or events; buffers with `LUPD`/`ALOCK`; event outputs. No input filter, no auto-correction, no HALL delay counter |
| CCL | `samd51.ccl` | four LUTs over pins, events (strobes), the TCs' and TCCs' waveforms, `LINK` and `FEEDBACK`; the edge detector; the D and JK flip-flops clocked by `GCLK_CCL`, D and RS latches; outputs to pins and events. The filter adds no delay; the AC inputs follow the comparators, the SERCOM inputs are pins nothing drives |
| I2S | `samd51.i2s` | a slot at a time: the transmit serializer on clock unit 0, the receive serializer on either, slot timing from `SLOTSIZE` and `MCKDIV`, slot disables, mono, compact stereo, `BITREV`, `TXSAME`, underrun and overrun, loopback, the four DMA requests by slot parity; the far end a host link (`samd51::i2s::I2sLink`) whose receive queue crosses the record/replay seam and is part of the snapshot. Pins not driven; client mode timed as host mode; both units count `GCLK_I2S_0` |
| PCC | `samd51.pcc` | capture from its pins (`clk`, `DATA[9:0]`, `DEN1`/`DEN2` through the PORT) or a host link (`samd51::pcc::PccLink`, on the record/replay seam, its queue in the snapshot) clocked at the board's `pclk`; `ALWYS`, `HALFS`/`FRSTS`, `ISIZE` with `SCALE`, `DSIZE` packing, `CID`, overrun, `WPMR`; the DMA request |
| SDHC0 | `samd51.sdhc` | SD Host Controller 3.00 registers driving a `sd.card`: PIO, SDMA with boundaries, 32-bit ADMA2, Auto CMD12/CMD23, stop at block gap, card detect; commands and transfers take no time |

Every class has a save/load round trip in its unit tests, and every MMIO
read a debugger makes is free of side effects.

## The SmartEEPROM

`nvmctrl.seeprom` is mapped at `0x44000000`: the virtual EEPROM that the
user row's `SBLK` and `PSZ` configure (Table 25-6's sizes, 512 bytes to
64 KiB), with its register area at `+0x10000`. Its data lives in the two
sectors at the end of the flash, so it persists with the flash image, but
**in a layout of this model's own**: the data sheet describes the
algorithm and not the bytes, so the active sector holds the virtual data
flat. What firmware can observe of the algorithm is kept — a page that
needs a bit set again takes a new SEEP, a full sector reallocates (or
raises `SEESFULL` under `APRDIS`, then `SEESOVF`), buffered mode holds a
page until `SEEFLUSH` or a store to another page, `LSEE`/`USEE` and
`LSEER`/`USEER` lock, and `SEEWRC` follows every store. The `nvmctrl`
module documentation has the details and the deviations (a load from the
raw sectors through the flash is not refused; a debugger's read flushes
nothing).

## PAC enforcement

Every modelled block names the PAC and its peripheral identifier in the
machine file (`pac = pac, perid = 41` for SERCOM2). While the PAC
write-protects it, a CPU or DMA store is discarded, sets the block's bit in
`INTFLAGn` and returns a bus error, which the core takes as a fault
(DS §27.5.2.3) — except a store to a register the block's chapter exempts
(an `INTFLAG`, a SERCOM's `DATA` and `STATUS`, a TC's counter and compare
registers, …). A debugger's store is never refused. The check is in each
block's register decode, so no filter sits in front of RAM or flash. Out of
reset the PAC protects the DSU, as `STATUSB`'s reset value says.

## The PTC

ADC0 serves the peripheral touch controller, which drives the BitBox02's
sliders. Microchip documents the PTC only inside its QTouch library (DS
§50.6), so `samd51.adc` carries a **black-box model of what that library
does to ADC0**, taken from BitBox's released firmware v9.29.0 (Apache-2.0)
run unmodified on the `bitbox02` board with ADC0's accesses traced. Neither
the QTouch library nor Microchip's touch sources were read or disassembled.

Each measurement of a sensor node writes the Y lines to measure to ADC0
offset `0x28` (a bit a line; the BitBox02 scans Y20, Y21 and Y26–Y31), the X
lines to `0x24` (zero: self-capacitance), a compensation setting to `0x1c`,
then `INPUTCTRL` with `MUXPOS` = 0x1F ("PTC output"), 10-bit `CTRLB`, 512
samples in `AVGCTRL`, and starts one conversion; `RESULT` is the node's
signal. The model samples a level for `MUXPOS` = PTC from what the
conversion latched: the lines' sensor capacitance plus (self) or minus
(mutual) a finger, against the compensation capacitor, mid-scale when they
balance. The numbers are the model's, chosen so the library's own tuning
behaves as on a part: with a constant zero it walks the compensation down
nibble by nibble, with this response it keeps its first setting and scans,
and a 2 pF finger for a third of a second is a tap the firmware acts on.
`src/dev/samd51/adc.rs` ("The PTC") has the detail.

A finger is a host input: `adc0`'s `ptc` property names a touch port
(`dev::samd51::adc::ptc`), femtofarads per Y line, which crosses into the
machine through the record/replay seam and is in the snapshot.

## The BitBox02

`machines/bitbox02.machine` is this board with what a BitBox02's firmware
will not start without, and runs a released firmware to its main loop:

* an **ATECC608A** on SERCOM5's I²C bus, provisioned as the BitBox02 factory
  leaves it — the configuration zone the firmware checks it against (its
  `_configuration`, `src/atecc/atecc.c`, Apache-2.0, © Shift Crypto AG),
  both zones locked, slots 0–2 locked, `Counter[0]` where its factory setup
  puts it. Slots 0–2 hold this unit's I/O protection, authorisation and
  encryption keys, fixed and public (0x00..0x5f), the same ones the image's
  flash holds, so the firmware's key derivations agree with the chip's;
* PA23 wired to the part's SDA pin, because the firmware wakes the chip by
  driving SDA low as a GPIO and handing the pin back to SERCOM5;
* the sliders on ADC0's PTC, touched through the `ptc` port;
* the **SH1107** OLED on SERCOM3's SPI — `solomon.ssd1306` with
  `variant = "sh1107"`: chip select on PA19 (wired to SERCOM3's `ss`), D/C on
  PB17, reset on PB16 (BitBox02 firmware `src/platform/bitbox02_pins.h`). The
  SH1107 puts RAM columns on its commons and pages on its segments; the glass
  is described by `com-base = 96` and `seg-flip`, which is what the
  firmware's two orientations (`A1h`/`C0h`/offset 96, and `A0h`/`C8h`/offset
  32) assume. `--screenshot` and `--window` show the picture. The Nova's
  SSD1312 is `variant = "ssd1312"` with `com-flip = true` and no
  `com-base`, on the same pins: its firmware is upright with `A0h`/`C8h`,
  which needs glass whose top row is the last common (issue #208). A board
  that `extends "bitbox02"` writes `replace object oled …` for it, `drop
  object atecc` for a unit without the ATECC, and `replace object sercom0 …`
  with `link` in place of `port` to put SERCOM0 on a co-processor (issue
  #211).

The image is the application at 0x10000 (a released `*.signed.bin` minus its
588-byte header) with its first 0x400 bytes also at zero, so the core boots
straight into it; the boot loader, which checks signatures against keys a
factory writes into its flash, is not run. It also carries the flash a
factory leaves behind — the shared chunk with the MCU's key halves at
0xe000, chunk 0 marked factory-installed with the other halves at 0xe8000,
and chunk 1's salt root and noise static key at 0xea000 (BitBox's own
`src/flags.h` and `src/memory/`, Apache-2.0) — so the firmware finds the
unit installed and keeps those keys rather than drawing new ones that no
secure chip would hold. `scripts/bitbox02-image.py` builds it from a
released `*.signed.bin`.

Bringing the firmware this far found two defects of the SAM D5x model and
two gaps in the ATECC's, fixed with it: the RTC stopped with `PRESCALER` off, where §21.8.1 has it
count at /1 (the touch timer's tick); a SERCOM I²C byte clocked in by
smart mode set `SB` inside the read that asked for it, so ASF4's "read
`DATA`, then clear `SB`" lost every byte after the first; and the ATECC
model knew a wake only as an I²C address and could not come up with slots
locked.

Setting a device password or restoring a seed goes further into the chip:
the firmware's password stretch (`securechip_stretch_password`) runs the
608's `KDF` — HKDF from the roll-key slot, which counts `Counter[0]`, and
twice from the KDF slot, each answer encrypted under the I/O protection key
in slot 0 — between `CheckMac` authorisations, a `DeriveKey` roll and an
encrypted write of a fresh KDF key. `atmel.atecc` models `KDF` from the
public ATECC608A-TFLXTLS data sheet (DS40002138A §5.3.4), and its tests run
that sequence against this machine file's provisioning
(`the_bitbox02_password_stretch_runs_against_its_own_provisioning`).

## PUKCC

The public-key coprocessor is used only through the PUKCL, a library in its
ROM (DS §43), and the coprocessor's own register block is undocumented. So
`samd51.pukcc` models the **library**: firmware calls a service through the
jump table at `0x0200_0000` with a parameter block, and the class computes
the service — integer and GF(2ⁿ) arithmetic, modular reduction,
exponentiation with and without the CRT, probable-prime testing and
generation, the random-number services, point arithmetic and ECDSA over
GF(p) and GF(2ⁿ) curves — on the operands in the 4 KiB Crypto RAM at `0x0201_1000`, writing the results,
flags and status the data sheet defines. The ROM is a stub of ours: each
jump-table slot stores its offset and the block's address to two registers
of the model, and returns. **No Microchip ROM content is in the tree.**

The interface the data sheet leaves out — the jump-table offsets, the Crypto
RAM's address and 16-bit pointers, `PUKCCSR`, the service codes and the
parameter blocks' layouts — is taken, as facts only and by the owner's
decision, from Microchip's PUKCL headers. BitBox's boot loader v1.0.1
(Apache-2.0) is the end-to-end check: run unmodified, it double-hashes
through the ICM and verifies a released firmware's root and firmware P-256
signatures through `ZpEcDsaVerifyFast`, refuses the random-hash sanity
checks, and starts the application (`tests/bitbox02_boot.rs`, gated on the
two binaries). The GF(2ⁿ) services are checked against RFC 6979's K-163
and B-163 signatures, CRT against an RSA decryption, and the deterministic
`Rng` against FIPS 186-2's own example of its `G` function.

`src/dev/samd51/pukcc.rs` lists every service and the choices the sources
leave to the model: a computed point comes back with `Z = 1`, a valid
projective representation of it; the fast reduction's constant `Cns` is the
model's own, since no service reads it and the data sheet does not define
it; the "hardware" random numbers of `Rng` and the Miller–Rabin bases of
`PrimeGen` come from a stream seeded by the board's `seed` (not from the
TRNG block, whose `DATA` holds one word at a time), so a run replays; the
carry operand of a GF(2ⁿ) multiplication is its parity, and nothing carries
out; and the X9.31 generator's `u2X9_31Rounds`, which neither the data
sheet nor the headers explain, is taken as the number of outputs to run,
the last being returned.

## What is not here

* Of the PUKCC, the time a service takes: every one completes within the
  call.
* SDHC0 has no e.MMC boot operation, SDIO card interrupt or suspend/resume
  command handling; the QSPI's DDR reads take the same (zero) time as SDR.
* Of the event system's generators and users, those of blocks that are
  placeholders (the CM4 trace) are not wired;
  neither are the TRNG's `READY` or the RTC's tamper input. The TCC's
  host/client mode and the latency of an event crossing clock domains are
  not modelled. The TCC has no capture from pins: §49.6.3.7 mentions one,
  but no TCC register selects a pin as a capture source (the TC's
  `COPENx` has no TCC counterpart), so a pin reaches a TCC capture through
  the EIC and EVSYS. A circular buffer's overflow request is not held back
  for want of a DMA transfer in the previous ramp B, a condition the DMAC's
  acknowledge would have to carry back.
* `CTRLB.DETACH` and `DADD` are the only USB signalling beyond
  transactions: no suspend, resume, remote wakeup or LPM.

## Tests

`tests/samd51_board.rs` runs bare-metal programs assembled from the source
written out beside their bytes:

* the clocks switched to XOSC32K and DPLL0 at 119.996 MHz for the core and
  a generator dividing the DFLL to 1 MHz for TC0, whose overflow interrupt
  toggles PA15 every millisecond while the core sleeps;
* SERCOM0 echoing as a USART at 115200 baud;
* NVMCTRL loading, writing, reading back and erasing a page;
* the TRNG's words the same for the same seed and different for another;
* a DMAC block from flash to SRAM on a software trigger;
* the USB device attaching, taking the host's reset and answering
  GET_DESCRIPTOR(device);
* a snapshot taken mid-blink restoring to the same state hash and running
  on alike.

`tests/samd51_nvm.rs` does the same for the SmartEEPROM — configured in
the user row, reloaded by `SWRST`, written and read back by word, halfword
and byte, found in the flash sector, kept by a reset and by a snapshot —
and for the PAC: SERCOM2 protected, a store to its `BAUD` refused with a
HardFault and the PAC's flag, a store to its `INTFLAG` let through.

`tests/samd51_adc.rs` does the same for the ADCs: ADC0 on its enabled
generic clock converting the scaled I/O supply and the bandgap against
VDDANA, one conversion per RESRDY interrupt while the core sleeps; and ADC0
free-running into a DMAC channel through its RESRDY request.

`tests/samd51_analog.rs` does the same for the analog blocks: DAC0
converting a value that ADC0 converts back through its internal input; the
AC comparing a level the host sets on AIN0 with DAC0, its output on PA12,
following DAC0 as it moves; the FREQM counting the 48 MHz DFLL against the
32.768 kHz ultra-low-power oscillator; and a snapshot carrying the levels.

`tests/samd51_storage.rs` does the same for the storage controllers: the
QSPI reading a W25Q's JEDEC ID through its window, programming a word,
polling the status register and reading the window as memory with a
fast-read frame; SDHC0 bringing a card up and reading a block by ADMA2;
and an empty socket reading no card.

`tests/samd51_events.rs` runs one more: the RTC's 32 Hz period event
counted by TC0 through an asynchronous channel; TC1's millisecond overflow,
edge-detected on a resynchronised channel, toggling PA16 by the PORT's
event action; TCC2's 25% single-slope PWM read back on PA14; and a snapshot
restoring the routing.

`tests/samd51_timers.rs` has TC0's overflow request move one word a
21.3 ms period through the DMAC, TCC0's, under `CTRLA.DMAOS`, let a
single request through for one `CMD = DMAOS`, and TC2 capture from PA12 as
its pull switches up.

`tests/samd51_misc.rs` covers the rest: the CCL inverting PA04 onto PA07
through function N; the PDEC decoding a quadrature pattern the program
drives onto PA24/PA25's pulls, twelve steps forward and two back with the
change of direction; the PCC packing bytes from its host link into words a
DMAC channel takes on its request; and the I2S sending two slots to its
link and receiving two from it.

Each runs under the interpreter, and under `engine = "jit"` and
`"jit-host"` with `RSEMU_V7M_ENGINE` set (`--features
cpu-arm-v7m-lift,jit,jit-x86`).
