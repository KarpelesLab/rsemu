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
| SERCOM0–5 | `samd51.sercom` | USART on a character port (timed by `BAUD`), SPI master, I²C master (smart mode), DMA requests |
| TC0–TC5 | `samd51.tc` | 8/16/32-bit counters, prescaler, compares, overflow, one-shot, buffers, the four waveforms on `WO[0..1]`, capture, event inputs and outputs, overflow and match DMA requests |
| TCC0–TCC4 | `samd51.tcc` | 24 or 16 bits; single- and dual-slope waveforms (`CCx[MSB]` ramp selection), `RAMP2`/`RAMP2A`/`RAMP2C`, dithering, polarity, output matrix, dead time, swap, pattern, `DRVCTRL`, circular buffers, capture, event inputs and outputs, recoverable faults (keep, restart, halts, qualification, blanking, capture actions) and non-recoverable ones, overflow and match DMA requests with `DMAOS` |
| RTC | `samd51.rtc` | 32/16-bit counters with compares, clock/calendar with alarms, periodic flags, backup registers, event outputs |
| DMAC | `samd51.dmac` | 32 channels, linked descriptors in SRAM, software and peripheral triggers, block/burst/transaction actions; an action completes at once, a software trigger inside its write and a peripheral request one CPU clock after it rises; event inputs on channels 0–7 and outputs on 0–3; a request a peripheral pulses is latched until an action takes it; the CRC engine: CRC-16 and CRC-32 from `CRCDATAIN` or a channel, memory CRC generation and monitoring |
| USB | `samd51.usb` | device mode at full speed on a USB bus: endpoint descriptors in SRAM, SETUP/IN/OUT, multi-packet, stalls, reset, SOF |
| ADC0, ADC1 | `samd51.adc` | conversions of millivolt levels (`ain-mv`, the supplies, the bandgap and sensors as properties), 8/10/12 bits, single-ended and differential, averaging and oversampling, offset/gain correction, the window monitor, free-running, DMA requests and DMA sequencing, start/flush event inputs; no host–client pairing |
| DAC | `samd51.dac` | two 12-bit DACs or one differential, on `GCLK_DAC`: the 24-cycle conversion and 12-cycle pipeline, `DATA` writes or start events moving `DATABUF`, underrun, dithering (16 sub-codes), the third-order SINC interpolator (integrated or standalone into `RESULT`), EMPTY/RESRDY DMA requests and events; outputs in millivolts, DAC0 handed to the ADCs' and the AC's internal input; no start-up time or refresh |
| AC | `samd51.ac` | two comparators of millivolt levels (`AIN0..3`, the VDDANA scalers, the bandgap, DAC0), sampled on `GCLK_AC`: continuous and single-shot, 3/5-sample majority filters, hysteresis, swap, window mode, `INTSEL`/`WINTSEL` interrupts, level event outputs and start events, the `CMPn` pins |
| FREQM | `samd51.freqm` | generic clock channel 5 counted against channel 6 for `REFNUM` periods, from the exact rates `samd51.clocks` computes; `OVF` past 24 bits |
| AES | `samd51.aes` | AES-128/192/256 in ECB, CBC, OFB, CFB (8 to 128-bit segments), CTR (16-bit counter), CCM (CTR or CBC-MAC with `LOD`) and GCM (hash key, GHASH, `GFMUL`, `EOM` and `CIPLEN`), `XORKEY`, the two DMA requests |
| TRNG | `samd51.trng` | a word every 84 APB cycles from the board's seed; entropy meter |
| ICM | `samd51.icm` | SHA-1/224/256 over descriptor regions, one pass, digest written or compared |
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

## What is not here

* **The PTC** touch controller, which drives the BitBox's sliders: Microchip
  documents it only inside its QTouch library (DS §50.6), so a model has to
  be a black-box account of what the image's linked library does to ADC0.
  What running BitBox's released images black-box shows (firmware v9.29.0
  and boot loader v1.0.1, Apache-2.0, run unmodified; neither the QTouch
  library nor Microchip's touch sources were read or disassembled): QTouch
  initialisation resets ADC0 through `CTRLA.SWRST`, polls `SYNCBUSY`, and
  writes `0xfc300000` to offset `0x20` — inside the span §45.7 calls
  reserved, which is where the PTC's registers are. Nothing further reaches
  ADC0 until an acquisition, and the images never start one here: the boot
  loader only initialises QTouch, and the firmware issues acquisitions from
  its main loop, which it reaches only after configuring the SmartEEPROM
  (a user-row write and a reset) and setting up a provisioned secure chip
  over I²C. So the register protocol of a measurement — which offsets
  select a line and its compensation, and what result the library accepts
  as "no touch" — cannot yet be observed, and inventing it would be a model
  of nothing. `samd51.adc` keeps ADC0's reserved span as storage, so what
  the library writes reads back, and the PTC input reads 0 V. The next step
  is the same trace taken once a firmware runs to its main loop.
* **PUKCC**, the public-key coprocessor used through its ROM library: its
  ROM, RAM and register block are not mapped.
* SDHC0 has no e.MMC boot operation, SDIO card interrupt or suspend/resume
  command handling; the QSPI's DDR reads take the same (zero) time as SDR.
* Of the event system's generators and users, those of blocks that are
  placeholders (the CM4 trace) are not wired;
  neither are the TRNG's `READY` or the RTC's tamper input. The TCC's
  host/client mode and fault input filters (`FILTERVAL`), the circular
  buffers' moved DMA request timing, capture from pins, and the latency of an
  event crossing clock domains are not modelled.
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
21.3 ms period through the DMAC, and TCC0's, under `CTRLA.DMAOS`, let a
single request through for one `CMD = DMAOS`.

`tests/samd51_misc.rs` covers the rest: the CCL inverting PA04 onto PA07
through function N; the PDEC decoding a quadrature pattern the program
drives onto PA24/PA25's pulls, twelve steps forward and two back with the
change of direction; the PCC packing bytes from its host link into words a
DMAC channel takes on its request; and the I2S sending two slots to its
link and receiving two from it.

Each runs under the interpreter, and under `engine = "jit"` and
`"jit-host"` with `RSEMU_V7M_ENGINE` set (`--features
cpu-arm-v7m-lift,jit,jit-x86`).
