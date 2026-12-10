# Low-speed buses

Consumed by: `bus/i2c`, `bus/spi`, `bus/swi`, and the sensor/EEPROM device
models. Mostly relevant to embedded and SoC machines rather than the PC or the
consoles.

| Bus | Source | Notes |
| --- | --- | --- |
| I²C / SMBus | NXP **UM10204** *I2C-bus specification and user manual* — search nxp.com for "UM10204" | The definitive document. SMBus adds timeouts and a command layer on top; SBS Forum publishes the SMBus specification |
| SPI | No formal standard — Motorola's original application note plus each peripheral's datasheet | In practice the *device* datasheet is the specification: mode (CPOL/CPHA), word size, framing |
| SPI NOR flash | Winbond **W25Q** datasheets; see [`storage.md`](storage.md) | The one SPI peripheral almost every board has, and the one whose *semantics* matter more than its framing |
| QSPI pseudo-static RAM | AP Memory **APS6404L-3SQR** datasheet; ISSI IS66WVS2M8, Espressif ESP-PSRAM64H and Lyontek LY68L6400 share the command set | The instruction table, tCEM (8 µs of chip-select-low), the 1 KiB burst wrap and `C0h`'s toggle, and the `9Fh` identification bytes. ST **RM0432**/**RM0456**'s OCTOSPI chapter for `DCR3`'s `CSBOUND` and `MAXTRAN`, the two controller fields that exist to satisfy tCEM |
| IFX I2C (Infineon secure elements) | Infineon **IFX I2C Protocol Specification** rev 2.03 and the **OPTIGA™ Trust M Solution Reference Manual** v3.70, both published in Infineon's `optiga-trust-m-overview` repository | A register file at `0x80`–`0x89` with a framed, numbered, CRC'd and acknowledged link, chaining and an AES-CCM presentation layer above it. The MIT host library `Infineon/optiga-trust-m` (v5.8.3, every file `SPDX-License-Identifier: MIT`) settles what the documents leave open; `src/dev/infineon/optiga/` says where |
| Dynamic NFC tag | ST **DS10925** *ST25DV04K / ST25DV16K / ST25DV64K* (DS13396 for the `-I2C`/`C` revisions), and **DS13519** *ST25DV04KC / ST25DV16KC / ST25DV64KC* for `series = "kc"`; ISO/IEC 15693-3 and the NFC Forum Type 5 Tag specification for the RF framing; ST AN4910 for fast transfer mode | A dual-interface EEPROM: one array, an I²C host on two device addresses and an RF reader on a 13.56 MHz field, with a 256-byte mailbox between them. The datasheet's table numbers are the citations `src/dev/st25dv.rs` carries |
| NFC reader | ST **DS12484** *ST25R3916* (Rev 8) | Only the host side: the I²C mode bytes, the register map, the direct commands the bring-up uses. `src/dev/st25r3916.rs` cites the tables it agrees with and lists where it knowingly differs |
| PMIC with a 16-bit register address | Nordic **nPM1300 Product Specification** v1.3 (4490_483), from docs.nordicsemi.com | `nordic.npm1300`: a two-byte register address (instance base, then offset) where most parts here have one. The register chapters give every reset value; the ADC's conversion equations are images in the published text, so `src/dev/npm1300.rs` says which constants it cross-checked against Nordic's Apache-2.0 Zephyr drivers |
| 1-Wire | Analog Devices / Maxim device datasheets and application notes | Timing-defined protocol; the datasheet is authoritative |
| MDIO | IEEE 802.3 Clause 22 / 45 | For PHY management behind Ethernet MACs |

## Implementation notes

- These buses are **timing protocols on wires**, so they model naturally onto
  the wire abstraction (`ROADMAP.md` §4.3) plus clock domains — a good exercise
  for both. Most emulators cheat and model them transactionally; that is fine
  and much faster, but make it an explicit choice rather than an accident, since
  some guest firmware bit-bangs these lines directly and will notice.
- Device models (EEPROMs, RTCs, sensors, temperature monitors) are individually
  tiny and each has a free datasheet.

## SPI, as built (`bus-spi`)

`src/bus/spi` does **both**, and the choice is a machine-description property
rather than a default: `link = "transactional"` hands a whole word to the slave
in one call, `link = "wired"` drives SCK, MOSI and CS as real wires, one edge
per half bit period, paced by the scheduler.

A transfer **costs the same virtual time either way** — `bits × 2 × (CLKDIV+1)`
ticks of the controller's clock domain, charged through the lazy-device seam
(§4.2) — so firmware that polls a busy flag sees the same timing under both.
What differs is only whether the individual edges exist for something else to
watch.

**A peripheral is written once.** A device implements the word-level `SpiSlave`;
`Shifter` turns SCK edges into `transfer` calls and `SlavePins` wraps it in
`WireSink`s, so the same model answers a controller that hands it a word, a
controller that clocks it in bit by bit, and a GPIO pin a guest is toggling
itself. `both_link_models_produce_identical_traffic` asserts that over all four
CPOL/CPHA modes and both bit orders; `tests/spi_panel.rs` asserts it again at
machine level, with a whole firmware image.

### What the seam could not express, as of the serial-flash work

Three things, each recorded where a future change would want them:

- **A word format is fixed when `SlavePins` is built.** The only way to change
  it afterwards is `SlavePins::reset`, which also abandons the chip select.
- **A slave declares one mode, and some parts accept two.** A W25Q works in
  mode 0 and mode 3 — they differ only in where SCK rests between frames — so
  `flash.spinor` takes a `mode` property rather than the seam expressing "either".
- **The *wired* fabric has one data line.** A transactional word now carries
  its width — `Lines` on `SpiSlave::transfer_wide`, per *phase*, because an
  APS6404L's `EBh` is a one-line opcode with a four-line address, dummy and
  data — and `stm32.octospi` passes `CCR`'s `IMODE`/`ADMODE`/`ABMODE`/`DMODE`
  straight through, which is also what makes its `DCYC` convert to the right
  number of bytes on a quad command. What has not changed is the pin map:
  there is one `mosi` wire and one `miso` wire, so `SlavePins` announces
  `Lines::SINGLE` and `link = "wired"` cannot express a quad phase. A part
  whose command set stops being decodable in the wrong width — `psram.qspi`
  after `35h` — therefore needs a transactional master, and says so.

### How a slave gets time

It does not have a clock domain, and `SpiSlave::select` carries no timestamp.
Both were considered for `psram.qspi`, whose datasheet specifies **tCEM** — the
maximum time the chip select may stay low before the array goes unrefreshed —
and both were refused for the reason `flash.spinor` already gives about its own
busy window: `SCK` is the *master's* clock, the part's internal oscillator is
not a crystal any board wires, and a slave is reached from inside its
controller's own `advance_to`, where arming a scheduler event is not available.

What is left is the only clock actually on the link, and it turns out to be
enough: **the master's, counted**. A word arrives with the width it was clocked
at, a byte on `n` wires is exactly `8 / n` clocks, and so a slave can add up the
length of a chip-select assertion in integer arithmetic without reading a clock
of any kind. `psram.qspi` takes its budget as `tcem-cycles` rather than
nanoseconds because a slave has no rate to convert with — 8 µs is 672 clocks at
84 MHz and 480 at 60, and the *board* is what knows which. `stm32.octospi`
computes the same number on its side of the same bus, which is what lets
`CR.TCEN`/`LPTR` raise `SR.TOF` and `DCR3`'s `CSBOUND`/`MAXTRAN` split a burst
before the part complains.

`SpiSlave::turnaround` covers the parts that answer in the *second half of the
same word* rather than the next one — the ST7272A's read frame is `R A6..A0`
from the master and `D7..D0` from the panel — so a device that does that needs
no bit handling of its own.

A machine file names which style it uses and why; `machines/spi-panel.machine`
is the worked example.

## I²C, as built (`bus-i2c`)

The same two link styles as SPI, and the same rule: `link = "transactional"`
hands a bus event to `I2cBus` in one call, `link = "wired"` drives SCL and SDA
as real open-drain nets, one edge per half bit period, paced by the scheduler.
A machine file names which, and `st.i2c`/`st.i2c-v2` make the property
**required** so nothing inherits a default.

**A bus event costs the same virtual time either way**, and `bus::i2c` is where
that is fixed rather than in any controller: `START_HALF_PERIODS` (4),
`BYTE_HALF_PERIODS` (18 — nine bit slots, eight data plus the acknowledge) and
`STOP_HALF_PERIODS` (2). The controller decides only what a half period
*lasts* — v1 from `CCR`/`DUTY`/`F-S`, v2 from `TIMINGR`'s `SCLL`/`SCLH`. Anything
that changes those counts changes the guest-visible timeline of every board, so
`a_wired_transfer_costs_the_half_periods_the_fabric_charges_for_it` and each
block's `both_link_models_…` test assert them to the tick.

### One pin pair carries both roles

`MasterWires` and `SlaveWires` each model one role on a pin pair of its own. A
board has neither — an I²C peripheral drives the lines when it is the
controller and watches the *same two nets* when it is not — so `ControllerWires`
is the part a controller actually instantiates: one pin pair, both state
machines, their drive requests wired-AND together the way the pad does it.
That is what makes four things expressible, and the last three are the reason
the wired link exists at all:

- a controller **addressed by another controller**, acknowledging per byte;
- **clock stretching as a level on SCL**, so the other controller stalls on the
  net rather than by asking `I2cBus::stretching` a question;
- **multi-master arbitration** — two controllers starting together, the wired
  AND letting the lower address through, the loser reading a low where it drove
  a high and turning its driver off;
- and the loser then **answering the address that beat it**, because its target
  half has been following the same byte since the START. ST's "the peripheral
  automatically switches back to slave mode" needs no switching.

A controller's target face is the **same `I2cSlave` object** a transactional
`I2cBus` routes to. There is one implementation of a peripheral's slave mode
and no way for the two links to disagree about it, which is the only reason
building this was worth doing rather than special-casing the wired path.

A device whose face can stretch must call `ControllerWires::refresh_stretch`
from `advance_to` **and after every register access**: the engine puts the stall
on by itself at the end of a nine-bit slot, but nothing on the wire says when
software got round to serving it.

Two things the second controller made necessary, both recorded here because
they look like details and are not:

- **A controller waits for a free bus** (§3.1.8). The gap between two of
  somebody else's bits is not a START opportunity — SDA and SCL are both high in
  the middle of every `1` bit, and pulling SDA down there forges a START inside
  their byte. `MasterCore` stalls instead, and tells a *repeated* START apart
  from a fresh one by whether its own half is still holding SCL down. It has to
  be the half's own request rather than the pin: the target half pulls the same
  SDA low to acknowledge somebody else's byte.
- **An open-drain fan-in starts released.** `FanIn::new` starts every slot low,
  which is the neutral level for the wired-*OR* it was written for. On these
  nets low is *asserted*, so a fresh fan-in reads the net low until every driver
  has announced — and the realize sweep announces them one at a time. A `BUSY`
  latched from that is a transaction that never happened, and a controller that
  then refuses to start never sends anything at all. `OpenDrain::learn_sources`
  sets every slot high when it builds the fan.

### A bridge between the two links

One bus is sometimes both. A host that **bit-bangs** I²C on two GPIO pins is
a wired master — the pins are nets and the edges are all there is — while the
chip it talks to answers **transactionally**: `st.sysboot` (the STM32C011's
system bootloader) has no pins, only a face on a named `I2cBus`, and the C011's
own `st.i2c-v2` answers its slave address there too. `i2c.bridge`
(`dev-i2c-bridge`) is the seam: a `SlaveWires` on the board's two nets whose
face forwards every call onto the bus as its master — START and address to
`I2cBus::start`, bytes to `write`, a read split into `read_byte` (the falling
edge that starts the byte) and `read_ack` (the ninth clock), STOP to `stop`.
A slave behind it sees exactly the calls a transactional master would make.

Three things it had to settle:

- **Its bit lock sits under the fabric** (`BRIDGE_RANK`, `0x4480`). A device's
  `SlaveWires` holds `WIRES_RANK` across the call into its face, and a bridge's
  face takes the fabric's own lock inside that call; see "Lock order".
- **A stretch is polled.** On the transactional side stretching is a question,
  `I2cBus::stretching`; on the wire it is SCL held low. The engine pulls SCL
  down at the end of a byte while the bus says so, and the bridge — lazily
  advanced on the clock the board gives it — looks again every `poll` ticks and
  lets go when the answer changes. Between stretches it has no events.
- **A stretch is answered in the round it began** (#215). The chip behind the
  bridge is another processor on another crystal, and what ends its stretch
  is its firmware, on its own turn. The bridge asks for its crystal's
  runnables to go last in every deterministic round (`LazyHandle::trail`), and
  ends the host's turn at the instruction where the bus starts stretching
  (`LazyHandle::yield_executing`), so the target executes up to that instant
  and serves the byte before the host polls SCL again. Before that, a stretch
  lasted until the target's next turn — up to the 1 ms default quantum — and a
  driver with a few hundred microseconds of patience lost the transaction.
  The bridge also ends the host's turn at every START condition
  (`I2cSlave::start_condition`, #233): a stretch catches the target up only to
  an event its peripheral has already latched, so a read addressed after a
  STOP in the same host turn reached a target that had not yet served the
  write's `STOPF`, and firmware that executes its command there answered the
  read with its not-ready padding. Yielding at the START lets the target run
  through the host's pause, as it does on silicon, before the address is
  clocked in: one round per transaction. A board can still ask for a finer interleaving everywhere with a `quantum =
  20us` statement in its machine file.
- **Time passes between a byte and its acknowledge.** A transactional read takes
  both at one instant; a bit-banged one takes nine clocks. `st.sysboot` used to
  decide again at the acknowledge whether the byte it had put out was the
  answer or a BUSY, so an erase that finished inside those nine clocks had its
  ACK consumed by the acknowledge of a BUSY and the host's next poll read the
  pull-up. It now remembers what it presented (state version 2).

`OpenDrain` presents a released pin as `Drive::HiZ` on a net that resolves
itself (`{ pull = "up" }`) rather than as a strong high, so a bridge sharing a
net with a GPIO pad does not count a fight every time the pad pulls low.
`machines/tests/stm32l4s5-gpu.machine` is the board that needed it.

### A wake pulse, on a bus that has no such thing

The ATECC508A/608 (`atmel.atecc`) is woken by holding **SDA low for at least
60 µs** — a condition I²C does not have a name for, because on this bus a long
low is not a message. Firmware produces it the only way a controller can: by
addressing `0x00` at a low bit rate and ignoring the NACK that comes back. So
that is what the model watches for. An address phase to `0x00` *is* the wake
token, in both link styles, and the part answers it with a NACK as the datasheet
says it does.

Writing it here rather than only in the device: this is a case where the
faithful thing and the literal thing differ. A model that insisted on measuring
the low time would work only under `link = "wired"`, and only for a controller
whose clock is slow enough — which is to say it would model the *analogue*
property and lose the behaviour. The part is also the first device here that
NACKs its own address for two different reasons (a command is executing, §9.4;
or it is asleep, §6.2), which is worth knowing when a driver's poll loop never
terminates.

`machines/stm32f407.machine` now carries that part alongside its AT24C02, which
makes it the first board with **two devices on one I²C bus** — the configuration
in which an address actually does something.

### A protocol stack behind one register

The OPTIGA Trust M (`infineon.optiga`) is the first part here for which I²C is
only the physical layer. Every command goes into one register, `DATA` at
`0x80`, as a *frame* — `FCTR ‖ LEN ‖ packet ‖ FCS`, numbered modulo four,
acknowledged, NAKed on a bad checksum and retransmitted — and the host learns
that an answer is waiting by polling `I2C_STATE` at `0x82`, not by the part
holding the bus. So the bus model needs nothing new: a write transaction is
"register address, then bytes, then STOP", a read is "select, STOP, read", and
everything above that is the device's own state machine. The part therefore
never NACKs its address while it works, and this model answers a command the
moment its last frame lands — the polling loop sees a fast part, not a
different one.

### A two-byte register address, and a part that goes away

The nPM1300 (`nordic.npm1300`) is the first target here whose register
pointer is **sixteen bits**: a write is the instance base, the offset, then
data; a read is those two bytes, a repeated start and the data (PS §7.6,
Figures 51–52). Nothing in the bus changes for it — the address bytes are
just the first two data bytes of a write transfer, and the part counts them
itself. It is also the first target that **stops answering its own address
by design**: in Ship and Hibernate mode, and through a software power cycle,
its `VDDIO` is gone, so the model NACKs until it wakes. A driver that polls
the part across `TASKSWRESET` sees exactly that.

Its ADC is the reason it is lazily advanced: a task write starts a 250 µs
conversion whose result and event appear only when it ends. The part brings
itself to the present (`LazyHandle::sync`) when it is addressed, so the
conversion is timed from the instant of the write, not from wherever the
part was last caught up.

## SWI, as built (`bus-swi`)

| Bus | Source | Notes |
| --- | --- | --- |
| SWI (CryptoAuthentication single wire) | Microchip **DS40002249B** (ATECC608B-TFLXTLS) chapter 8, and **DS40002025A** (ATSHA204A) chapter 5 | Both openly published, neither marked confidential. CryptoAuthLib is **not** permissively licensed — Microchip restricts it to Microchip products — and was not opened |

`src/bus/swi` is the same part on one wire instead of two, and it is the first
fabric here whose unit is **a UART frame**. The data sheet is unusually explicit
about why: the bit timings "are designed to permit a standard UART running at
230.4 kBaud to transmit and receive the tokens efficiently. Each byte
transmitted or received by the UART corresponds to a single bit received or
transmitted by the device" (§8.1), with "seven data bits, no parity and one Stop
bit" (§9.3.2 note 1). So one frame is one *bit*: `0x7F` a one, `0x7D` a zero,
eight of them least-significant first making a flag (`0x77` command, `0x88`
transmit, `0xBB` idle, `0xCC` sleep) or a byte of a group.

**The wake is arithmetic, and that is the interesting part.** §7.1.1 makes it
"a data byte of `0x00` [transmitted] at a clock rate sufficiently slow so that
SDA is low for a minimum period of tWLO", so the link reports each frame's
longest low time in integer nanoseconds and the *device* compares it against its
own 60 µs. At 230.4 kBaud a `0x00` is low for 34.7 µs and does **not** wake
anything; a driver halves its baud rate for that one frame and gets 69.4 µs.
Nothing in `bus/swi` knows what tWLO is, which is right: it is a property of the
part, and the wire only carries pulse widths. Compare the I²C wake above, where
the faithful thing and the literal thing genuinely differ — here they do not,
because the host really does produce the pulse by choosing a baud rate.

There is deliberately **no wired/bit-level twin** the way I²C and SPI have one.
The data sheet defines this line's timings as UART frames rather than as edges,
so a frame *is* the smallest honest unit; firmware that bit-bangs the pulse
widths through a GPIO would need an edge-level engine, and nothing in the tree
does yet. The echo a real host sees — TX and RX are tied together through a
resistor (§8.5) — is wiring rather than protocol and is not modelled either.

**The peripheral is still written once.** `atmel.atecc` implements `SwiSlave`
beside its `I2cSlave`, both on one `Shared`, and a group assembled from tokens
goes into the same `start_command` the I²C word address `0x03` path uses.
`the_swi_transport_carries_the_same_packets_as_i2c` is the claim that matters:
one command through one device over both transports, then a six-command script
whose state moves — `Random`, `GenKey`, `Nonce`, `MAC` — run on two identically
seeded parts, one per transport, with the transcripts compared.

Two deadlines rather than one, both on the lazy-device seam: tWATCHDOG as ever,
and §8.3.1's tTIMEOUT-SWI, which puts the part to **sleep** when a group or a
token stops part way through. That is the protocol's whole resynchronisation
story — there is no acknowledge on this wire to fail with, so a busy part is
simply silent (§8.2) and a lost host waits the timeout out and starts again.

What is missing is a **host**: no UART model in the tree can drive this link
from a machine file, because `host::chardev` is a byte stream and a USART's TX
is not a wire (`src/dev/stm32/usart.rs` says so in its own module docs). The
device end is complete and the rendezvous table is there; wiring a UART's frame
level to `SwiLink` is the next step, and it is a change to a UART rather than to
this fabric.

## What a snapshot has to carry, and what it must not re-announce

A frame is not atomic with respect to a save. `Machine::save` can land between
two SCK edges, so **both endpoints have bit-level state** — the partly assembled
word in a `SlavePins` shifter, or in the controller's own — and both must be in
the chunk. `stm32.spi` and `flash.spinor` each write the seven fields
`Shifter::snapshot` returns; a part that saves only its byte-level decoder comes
back one byte out of step with the wire.

The chip select is the other half, and it is the one that is easy to get
backwards. It is a **level a master drives**, so it is not a chunk of its own:
each master saves whether it holds the line and puts it back on load. What the
bus must not do is treat that as an edge — a slave's `select` is where it
*begins a frame*, and a fresh bus has nothing selected, so a restoring master
calling `SpiBus::select` hands the part a falling edge that never happened and
throws away the mid-frame state the snapshot has just restored into it.
`SpiBus::restore_select` is the silent form, for `Device::load` and nowhere
else, and a master that holds no chip select claims nothing — the other master
on the bus may hold it. In `link = "wired"` the same rule falls out for free:
the level arrives through the wire graph, and `SlavePins::drive` already ignores
a level that did not move.

The `spi-flash` board is the worked example of getting it wrong. It was the
only entry in the catalog's resume ledger: `stm32.spi` re-drove `NSS` on load,
`flash.spinor` heard a fresh chip select, and a flash caught part way through an
OCTOSPI indirect write restarted its command decoder — visible in the very next
byte of its chunk, and in a guest that then diverged.

## Lock order

A fabric here cannot use `LockRank::BUS`, despite the name. A CPU core holds its
execution state across a guest access — the RISC-V hart's session mutex *is*
`LockRank::BUS` — so `BUS` is already held by the time an MMIO write reaches a
device. `bus::spi` takes two ranks of its own between `BUS` and `DEVICE`
(`FABRIC_RANK`, `SHIFTER_RANK`), which is what `LockRank::new` is for. Any other
low-speed fabric will need the same, and the debug ladder catches it on the
first test rather than at the first deadlock. `bus::swi` is the third in that
band (`0x4600`, after SPI's `0x4400` and I²C's `0x4500`; an I²C bridge's bit
engine sits just under the latter at `0x4480`, because its face calls the
fabric from inside its lock), and it needs only one:
a single wire has no bit engine under it, because the frame the host sends *is*
the bit.
