//! The STM32 **OCTOSPI** memory interface, and its memory-mapped window.
//!
//! # What this peripheral is for
//!
//! An SPI controller moves bytes. OCTOSPI moves *a memory map*: in
//! **memory-mapped mode** the external flash appears as a window in the
//! address space, and a load or an instruction fetch inside that window is
//! turned by hardware into a complete flash frame — instruction, address,
//! alternate bytes, dummy cycles, data — built from the registers the driver
//! programmed once. That is what makes execute-in-place possible, and it is
//! the reason the peripheral exists rather than being a wider SPI block.
//!
//! Here, that is not a shortcut: a fetch from the window really does clock a
//! frame down [`crate::bus::spi`] to whatever slave is on the chip select, so
//! a guest executing out of this window is executing the bytes it programmed
//! into a real [`flash.spinor`](crate::dev::flash::spinor) through a page
//! program, not a copy the model kept on the side.
//!
//! # Which manual
//!
//! Written from ST's application note **AN5050** *"Getting started with
//! Octo-SPI … interfaces on STM32 MCUs"* (rev 14, and rev 1 / DocID030787 for
//! the STM32L4+ original), together with the register layouts ST publishes in
//! its **CMSIS device headers and HAL under BSD-3-Clause** — `stm32h7b3xx.h`,
//! `stm32u575xx.h`, `stm32h7xx_hal_ospi.h`, which are permissively licensed and
//! so may be read (`ROADMAP.md` §1). The reference manuals are **RM0432**
//! (L4+), **RM0455** and **RM0468** (H7A3/H7B3 and H723), **RM0438** (L5) and
//! **RM0456** (U5), chapter *"Octo-SPI interface (OCTOSPI)"`.
//!
//! **RM0433's STM32H7 has a QUADSPI, not an OCTOSPI.** Reaching for RM0433
//! because it says "H7" is the first mistake this peripheral invites, and it
//! gets you a different register file.
//!
//! # The four functional modes (`CR.FMODE`)
//!
//! | `FMODE` | Mode | How a transaction starts |
//! | --- | --- | --- |
//! | `00` | indirect write | with a data phase, the first `DR` write; without one, as indirect read |
//! | `01` | indirect read | writing `AR`, or `IR` when there is no address phase |
//! | `10` | automatic status polling | writing `AR`, or `CCR` or `IR` when there is no address phase; the answer is matched against `PSMAR`/`PSMKR` |
//! | `11` | **memory-mapped** | a bus access inside the window |
//!
//! RM0432 Rev 9 §19.4.8, *Triggering the start of a transfer in
//! Regular-command protocol*, and §19.4.14 put it as one principle: a
//! transfer starts when the software gives the last piece of information
//! the command needs. A write that supplies data starts on the first `DR`
//! write, never on `AR` or `IR`: ST's HAL programs every command with
//! `FMODE = 00` and writes `IR` and `AR` before it knows whether the
//! command is a read, so a write frame opened there would be a phantom that
//! blocks the read the HAL then starts with `FMODE = 01` and a second `AR`
//! write (issue #154). For status polling with no address phase §19.4.14
//! names the `CCR` write; ST's `HAL_OSPI_AutoPolling` re-writes `IR`
//! instead, which §19.4.8's indirect-read rule covers, so both start it.
//!
//! # Where the command comes from
//!
//! Three parallel sets of the same four registers, and which one is used is
//! the whole of the peripheral's cleverness:
//!
//! * `CCR`/`TCR`/`IR`/`ABR` — every indirect transaction, and a **read** from
//!   the memory-mapped window.
//! * `WCCR`/`WTCR`/`WIR`/`WABR` — a **write** to the memory-mapped window.
//! * `WPCCR`/`WPTCR`/`WPIR`/`WPABR` — a wrapped burst read. Stored and read
//!   back here; this model issues no wrapped bursts, because `DCR2.WRAPSIZE`
//!   describes a memory feature the parts on this fabric do not have.
//!
//! In memory-mapped mode the address comes from the **bus transaction**, never
//! from `AR`: AN5050 §3.3.3 is explicit that `DR` "has no meaning and returns
//! 0" and `DLR` "has no meaning" while `FMODE = 11`, and this model answers the
//! same way.
//!
//! # How many wires, and what a `DCYC` means here
//!
//! `CCR`'s `IMODE`/`ADMODE`/`ABMODE`/`DMODE` say both *whether* a phase
//! happens and *how many lines carry it*, and both halves are used: each phase
//! is clocked down [`crate::bus::spi`] as [`Lines`], which the part on the far
//! end reads out of
//! [`SpiSlave::transfer_wide`](crate::bus::spi::SpiSlave::transfer_wide). A
//! [`psram.qspi`](crate::dev::psram) in QPI mode cannot decode a one-line
//! opcode at all, so a model that discarded the width would have it answering
//! commands the silicon never understood.
//!
//! That is also what makes `TCR.DCYC` right. A dummy phase is counted in
//! *clocks* by every datasheet and by this register; how many bytes those
//! clocks carry depends on the width of the data phase they precede. `0Bh`
//! fast read is `DCYC = 8` on one line — one byte, as before — and `EBh` is
//! `DCYC = 6` on four, which is 24 bits and therefore three. A configuration
//! copied off a real board now lines up byte for byte with the part's
//! expectations.
//!
//! The fabric's remaining limit is the *wired* link: there is one `mosi` wire
//! in the pin map, so `link = "wired"` carries no width. This peripheral takes
//! `link = "transactional"` and nothing else, so the limit never reaches it.
//!
//! # Time, and the chip-select-low period
//!
//! **Deliberately zero**, and this one is forced rather than chosen. A
//! memory-mapped access happens *inside a guest load*: the CPU is mid-access,
//! and there is no way for a device to yield to the scheduler and resume the
//! load later. So the frame is clocked to completion within the access, and
//! the peripheral takes no clock domain.
//!
//! It still *counts*, and that is a different thing from taking time. Every
//! phase's length in serial-clock cycles is exact integer arithmetic — a byte
//! on `n` lines is `8/n` cycles — so the peripheral knows how long it held the
//! chip select without ever reading a clock. Three register fields that were
//! dead storage are live on the back of that count, and all three exist
//! because of pseudo-static RAM:
//!
//! * **`DCR3.CSBOUND`** — release `NCS` at every `2^CSBOUND`-byte boundary. A
//!   QSPI PSRAM's linear burst wraps inside a 1 KiB page, so `CSBOUND = 10` is
//!   how a driver reads across one.
//! * **`DCR3.MAXTRAN`** — release `NCS` after `MAXTRAN + 1` bytes. This is the
//!   field ST put there for **tCEM**: an APS6404L refreshes only while the
//!   chip select is high, and a burst that never lets go loses data.
//! * **`CR.TCEN` + `LPTR`** — the timeout. `LPTR` bounds the chip-select-low
//!   period in serial-clock cycles; a transaction that exceeds it sets `SR.TOF`
//!   and raises the interrupt when `TOIE` is set.
//!
//! `LPTR` is the one place this model reads the hardware's field differently
//! from the hardware, and it is worth being exact about. On silicon the
//! counter runs on the *idle* time after the last memory-mapped access and
//! releases `NCS` when it expires (AN5050 §9.2.2). This model releases the
//! chip select at the end of every transaction, so it has no idle period with
//! `NCS` low to count — the state the counter exists to produce is the state
//! it is permanently in. The quantity that is left, and the one a PSRAM driver
//! actually programs `LPTR` against, is how long a single assertion lasted, so
//! that is what the counter measures here. With `TCEN` clear it measures
//! nothing, which is the default.
//!
//! `DCR4.REFRESH` stays stored-and-inert, for the reason the rest of this
//! section gives: it is denominated in *kernel-clock* cycles, and reaching
//! those from serial-clock cycles means `DCR2.PRESCALER` and a clock domain
//! this peripheral deliberately does not have. `CR.DMAEN` (bit 2) is inert for
//! the plainer reason that nothing in this tree is a DMA peer this peripheral
//! could hand a burst to.
//!
//! # The clock gate
//!
//! Two *inputs* arrive from the reset and clock controller: `enable`, this
//! instance's `RCC_AHB3ENR.OCTOSPIxEN` bit, and `reset`, the matching
//! `RCC_AHB3RSTR.OCTOSPIxRST`. (AHB3 is where ST puts the memory interfaces on
//! every family that has this block — RM0432 for the L4+; the bit *number*
//! differs between them, so a board's machine file names it and this module
//! does not.) A board draws the two wires or it does not; an undrawn `enable`
//! leaves the peripheral clocked, so every machine file written before the
//! gate keeps working. [`gate`] has the rules and what a gated
//! block does.
//!
//! Gating reaches **both** regions. The register block answers zero and drops
//! writes, and the memory-mapped window stops decoding altogether — the same
//! `Unassigned` a window nobody has armed gives, because a peripheral with no
//! clock cannot clock a frame out of the flash to answer with. That is the
//! half a register model alone would get wrong, and it is the half firmware
//! notices: this is the region a CPU executes out of.
//!
//! # `MemAttrs::debug` and the window
//!
//! A debug read of the memory-mapped window is **refused**, and that is the
//! honest answer rather than a limitation worked around. Reaching the flash
//! means asserting a chip select and clocking a frame — moving another
//! device's command state machine, and interrupting whatever frame the guest
//! had in flight on the same bus. There is no side-effect-free route through a
//! bus. A debugger that wants the contents reads the flash device's own
//! snapshot chunk, which is where `ROADMAP.md` §4.5 puts the architectural
//! state anyway.

use alloc::boxed::Box;
use alloc::string::{String, ToString};
use alloc::sync::Arc;
use core::fmt;

use crate::bus::spi::{ChipSelect, Lines, Link, MAX_CHIP_SELECTS, SpiBus, buses};
use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicBool, LockRank, Mutex, Ordering};
use crate::core::value::{Endian, Width};
use crate::core::wire::{Level, WireId, WireSource};
use crate::dev::stm32::gate::{self, ClockGate, Gated};
use crate::machine::realize::Instance;
use crate::machine::validate::{ClassSchema, PropSchema};

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "stm32.octospi";

/// The snapshot chunk version. Bump with the encoding, never on its own.
const STATE_VERSION: u32 = 2;

/// How much address space the register block occupies.
pub const REGISTER_BYTES: u64 = 0x400;

/// The architectural memory-mapped aperture: 256 MiB per instance.
///
/// AN5050 §3.3.3 — OCTOSPI1 answers `0x9000_0000`-`0x9fff_ffff` and OCTOSPI2
/// `0x7000_0000`-`0x7fff_ffff`. The *base* belongs to the board and is a `map`
/// statement; only the size is the peripheral's.
pub const WINDOW_BYTES: u64 = 256 * 1024 * 1024;

// -- CR (offset 0x000) ------------------------------------------------------

/// Peripheral enable.
const CR_EN: u32 = 1 << 0;
/// Abort the transaction in flight. Self-clearing.
const CR_ABORT: u32 = 1 << 1;
/// Timeout counter enable, bit 3. See the module docs for what this model
/// counts with it: the chip-select-low period of a transaction, since it has
/// no idle period with `NCS` low to count instead.
const CR_TCEN: u32 = 1 << 3;
/// FIFO threshold, bits 12:8.
const CR_FTHRES_SHIFT: u32 = 8;
/// And its mask, once shifted down.
const CR_FTHRES_MASK: u32 = 0x1f;
/// Transfer error interrupt enable.
const CR_TEIE: u32 = 1 << 16;
/// Transfer complete interrupt enable.
const CR_TCIE: u32 = 1 << 17;
/// FIFO threshold interrupt enable.
const CR_FTIE: u32 = 1 << 18;
/// Status match interrupt enable.
const CR_SMIE: u32 = 1 << 19;
/// Timeout interrupt enable.
const CR_TOIE: u32 = 1 << 20;
/// Automatic poll mode stop: polling ends on the first match.
const CR_APMS: u32 = 1 << 22;
/// Polling match mode: clear is "every masked bit matches", set is "any".
const CR_PMM: u32 = 1 << 23;
/// Functional mode, bits 29:28.
const CR_FMODE_SHIFT: u32 = 28;
/// And its mask, once shifted down.
const CR_FMODE_MASK: u32 = 0x3;

/// `FMODE` = indirect write.
const FMODE_WRITE: u32 = 0;
/// `FMODE` = indirect read.
const FMODE_READ: u32 = 1;
/// `FMODE` = automatic status polling.
const FMODE_POLL: u32 = 2;
/// `FMODE` = memory-mapped.
const FMODE_MAPPED: u32 = 3;

// -- DCR1 (0x008) -----------------------------------------------------------

/// Device size, bits 20:16. The part holds `2^(DEVSIZE + 1)` bytes.
const DCR1_DEVSIZE_SHIFT: u32 = 16;
/// And its mask, once shifted down.
const DCR1_DEVSIZE_MASK: u32 = 0x1f;

// -- DCR3 (0x010) -----------------------------------------------------------

/// Chip-select boundary, bits 20:16: release `NCS` whenever a transaction
/// crosses a `2^CSBOUND`-byte boundary. Zero disables it.
const DCR3_CSBOUND_SHIFT: u32 = 16;
/// And its mask, once shifted down.
const DCR3_CSBOUND_MASK: u32 = 0x1f;
/// Maximum transfer, bits 7:0: release `NCS` after `MAXTRAN + 1` bytes. Zero
/// disables it. This is ST's field for a pseudo-static RAM's tCEM.
const DCR3_MAXTRAN_MASK: u32 = 0xff;

// -- SR (0x020) and FCR (0x024) --------------------------------------------

/// Transfer error: an access outside the device, or a refused transaction.
const SR_TEF: u32 = 1 << 0;
/// Transfer complete.
const SR_TCF: u32 = 1 << 1;
/// FIFO threshold reached. Hardware-cleared; there is no `FCR` bit for it.
const SR_FTF: u32 = 1 << 2;
/// Status match, in automatic polling mode.
const SR_SMF: u32 = 1 << 3;
/// Timeout. Never set here; see the module docs.
const SR_TOF: u32 = 1 << 4;
/// Busy: a transaction is in flight and the chip select is asserted.
const SR_BUSY: u32 = 1 << 5;
/// FIFO level, bits 13:8.
const SR_FLEVEL_SHIFT: u32 = 8;
/// And its mask, once shifted down.
const SR_FLEVEL_MASK: u32 = 0x3f;

/// The `FCR` bits, which are the write-one-to-clear halves of `SR`.
const FCR_MASK: u32 = SR_TEF | SR_TCF | SR_SMF | SR_TOF;

/// How many bytes the FIFO holds, for `FLEVEL`.
///
/// The model produces a byte on demand rather than buffering ahead, so
/// `FLEVEL` reports how much of the transaction is still to come, capped here.
/// A driver uses it to decide how many `DR` reads are safe, and that answer is
/// the same either way.
const FIFO_BYTES: u64 = 32;

// -- the registers that can start a transfer -------------------------------

/// `AR`, the address register.
const REG_AR: u64 = 0x048;
/// `DR`, the data register.
const REG_DR: u64 = 0x050;
/// `CCR`, the communication configuration register.
const REG_CCR: u64 = 0x100;
/// `IR`, the instruction register.
const REG_IR: u64 = 0x110;

// -- CCR (0x100) ------------------------------------------------------------

/// Instruction mode, bits 2:0. Zero skips the phase.
const CCR_IMODE_SHIFT: u32 = 0;
/// Instruction size, bits 5:4: `n + 1` bytes.
const CCR_ISIZE_SHIFT: u32 = 4;
/// Address mode, bits 10:8.
const CCR_ADMODE_SHIFT: u32 = 8;
/// Address size, bits 13:12.
const CCR_ADSIZE_SHIFT: u32 = 12;
/// Alternate-byte mode, bits 18:16.
const CCR_ABMODE_SHIFT: u32 = 16;
/// Alternate-byte size, bits 21:20.
const CCR_ABSIZE_SHIFT: u32 = 20;
/// Data mode, bits 26:24.
const CCR_DMODE_SHIFT: u32 = 24;
/// A three-bit `*MODE` field.
const MODE_MASK: u32 = 0x7;
/// A two-bit `*SIZE` field.
const SIZE_MASK: u32 = 0x3;

// -- TCR (0x108) ------------------------------------------------------------

/// Dummy cycles, bits 4:0.
const TCR_DCYC_MASK: u32 = 0x1f;

/// What an idle SPI line reads as, and what this peripheral drives during a
/// dummy or a read.
const IDLE_BYTE: u8 = 0xff;

fn config(message: String) -> Error {
    Error::Config {
        at: CLASS_NAME.to_string(),
        message,
    }
}

// ---------------------------------------------------------------------------
// the command a set of registers describes
// ---------------------------------------------------------------------------

/// The line count a `CCR` mode field names.
///
/// `000` is "this phase does not happen"; `001` to `100` are one, two, four
/// and eight lines. The reserved encodings above `100` are read as one line
/// rather than refused — a nonsense mode field is the guest's bug to see in
/// the frame it gets, not a reason to fault a register write.
fn mode_lines(mode: u32) -> Option<Lines> {
    match mode {
        0 => None,
        2 => Some(Lines::DUAL),
        3 => Some(Lines::QUAD),
        4 => Some(Lines::OCTAL),
        _ => Some(Lines::SINGLE),
    }
}

/// One phase of a frame: how many bytes, and on how many wires.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Phase {
    /// The value to clock out, most significant byte first.
    value: u32,
    /// How many bytes of it.
    bytes: u8,
    /// How many wires carry them.
    lines: Lines,
}

/// One of the three parallel register sets, decoded.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Command {
    /// The instruction phase, or none.
    instruction: Option<Phase>,
    /// The address phase — its width, and how many bytes — or none. The value
    /// is supplied per transaction rather than by the registers.
    address: Option<(u8, Lines)>,
    /// The alternate-byte phase, or none.
    alternate: Option<Phase>,
    /// The dummy phase, in **bits on the wire**: `DCYC` clocks at the width of
    /// the data phase that follows them.
    dummy_bits: u64,
    /// The data phase's width, or none when the command has no data phase.
    data: Option<Lines>,
}

impl Command {
    /// Decode `ccr` and `tcr` with the instruction and alternate bytes from
    /// `ir` and `abr`.
    fn decode(ccr: u32, tcr: u32, ir: u32, abr: u32) -> Command {
        let field = |shift: u32, mask: u32| (ccr >> shift) & mask;
        let imode = mode_lines(field(CCR_IMODE_SHIFT, MODE_MASK));
        let admode = mode_lines(field(CCR_ADMODE_SHIFT, MODE_MASK));
        let abmode = mode_lines(field(CCR_ABMODE_SHIFT, MODE_MASK));
        let dmode = mode_lines(field(CCR_DMODE_SHIFT, MODE_MASK));
        // Every `*SIZE` field is `n + 1` bytes: 8, 16, 24 or 32 bits.
        let isize = (field(CCR_ISIZE_SHIFT, SIZE_MASK) + 1) as u8;
        let asize = (field(CCR_ADSIZE_SHIFT, SIZE_MASK) + 1) as u8;
        let absize = (field(CCR_ABSIZE_SHIFT, SIZE_MASK) + 1) as u8;
        // `DCYC` is a count of *clocks*, and how many bits a clock carries is
        // the width of the phase it belongs to — the data phase's, since the
        // dummy cycles sit immediately before it. `0Bh` is 8 clocks on one
        // line, one byte; `EBh` is 6 clocks on four, three bytes.
        let dummy_lines = dmode.unwrap_or(Lines::SINGLE);
        Command {
            instruction: imode.map(|lines| Phase {
                value: ir,
                bytes: isize,
                lines,
            }),
            address: admode.map(|lines| (asize, lines)),
            alternate: abmode.map(|lines| Phase {
                value: abr,
                bytes: absize,
                lines,
            }),
            dummy_bits: dummy_lines.bits(u64::from(tcr & TCR_DCYC_MASK)),
            data: dmode,
        }
    }

    /// Whether a data phase happens at all.
    const fn has_data(&self) -> bool {
        self.data.is_some()
    }

    /// The width the data phase runs at, single-line when there is none.
    const fn data_lines(&self) -> Lines {
        match self.data {
            Some(lines) => lines,
            None => Lines::SINGLE,
        }
    }
}

// ---------------------------------------------------------------------------
// state
// ---------------------------------------------------------------------------

/// Everything the guest can see or change.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
struct State {
    cr: u32,
    dcr1: u32,
    dcr2: u32,
    dcr3: u32,
    dcr4: u32,
    sr: u32,
    dlr: u32,
    ar: u32,
    psmkr: u32,
    psmar: u32,
    pir: u32,
    ccr: u32,
    tcr: u32,
    ir: u32,
    abr: u32,
    lptr: u32,
    wpccr: u32,
    wptcr: u32,
    wpir: u32,
    wpabr: u32,
    wccr: u32,
    wtcr: u32,
    wir: u32,
    wabr: u32,
    hlcr: u32,
    /// Whether an indirect transaction is open, with the chip select asserted.
    ///
    /// This is the state a snapshot must carry that nothing else would think
    /// to: a machine saved between a driver's `AR` write and its last `DR`
    /// read has a frame open on the flash, and restoring it as idle would
    /// leave the part selected forever.
    open: bool,
    /// Whether the open transaction is writing rather than reading.
    writing: bool,
    /// How many data bytes of it are still to move.
    remaining: u64,
    /// How many serial-clock cycles the open transaction has held the chip
    /// select for so far.
    ///
    /// Counted rather than timed: this peripheral has no clock domain (the
    /// module docs say why), but a byte on `n` lines is exactly `8 / n`
    /// clocks, so the length of an assertion is integer arithmetic over the
    /// frame it issued. `CR.TCEN` turns it into `SR.TOF`.
    ///
    /// In the snapshot because an indirect transaction is: a machine saved
    /// between an `AR` write and the last `DR` read has a frame open, and a
    /// restore that forgot how long it had been open would let a burst the
    /// guest split correctly run past the timeout on the far side.
    cs_cycles: u64,
}

impl State {
    /// The functional mode `CR` selects.
    const fn fmode(&self) -> u32 {
        (self.cr >> CR_FMODE_SHIFT) & CR_FMODE_MASK
    }

    /// How many bytes the attached memory holds: `2^(DEVSIZE + 1)`
    /// (AN5050 §5.2).
    const fn device_bytes(&self) -> u64 {
        1u64 << (((self.dcr1 >> DCR1_DEVSIZE_SHIFT) & DCR1_DEVSIZE_MASK) + 1)
    }

    /// The chip-select boundary `DCR3.CSBOUND` names, in bytes, or [`None`]
    /// when the field is zero and the feature is off.
    ///
    /// A transaction that would cross one is split there and the chip select
    /// is released, which is how a driver reads across a PSRAM's 1 KiB page
    /// wrap: `CSBOUND = 10`.
    const fn cs_boundary(&self) -> Option<u64> {
        match (self.dcr3 >> DCR3_CSBOUND_SHIFT) & DCR3_CSBOUND_MASK {
            0 => None,
            n => Some(1u64 << n),
        }
    }

    /// How many bytes `DCR3.MAXTRAN` allows in one chip-select assertion, or
    /// [`None`] when the field is zero.
    ///
    /// `MAXTRAN + 1`, per the field's own definition. ST put it there for
    /// tCEM: the part refreshes only while the chip select is high.
    const fn max_transfer(&self) -> Option<u64> {
        match self.dcr3 & DCR3_MAXTRAN_MASK {
            0 => None,
            n => Some(n as u64 + 1),
        }
    }

    /// The FIFO threshold, in bytes.
    const fn fifo_threshold(&self) -> u64 {
        (((self.cr >> CR_FTHRES_SHIFT) & CR_FTHRES_MASK) + 1) as u64
    }

    /// `SR`, with the live fields folded in.
    fn status(&self) -> u32 {
        let mut sr = self.sr & !(SR_BUSY | SR_FTF | (SR_FLEVEL_MASK << SR_FLEVEL_SHIFT));
        if self.open {
            sr |= SR_BUSY;
        }
        let level = if self.open && !self.writing {
            self.remaining.min(FIFO_BYTES)
        } else {
            0
        };
        sr |= (level as u32 & SR_FLEVEL_MASK) << SR_FLEVEL_SHIFT;
        if self.open && (self.writing || level >= self.fifo_threshold()) {
            sr |= SR_FTF;
        }
        sr
    }

    /// Whether a write to `register` starts an indirect or status-polling
    /// transaction under the current `CR.FMODE` and `CCR` (RM0432 Rev 9
    /// §19.4.8 and §19.4.14; the module docs have the table).
    ///
    /// Read from the raw `ADMODE`/`DMODE` fields: "an address is necessary"
    /// is `ADMODE ≠ 000`, and "data is provided by the software" is
    /// `FMODE = 00` with `DMODE ≠ 000`.
    const fn starts_on(&self, register: u64) -> bool {
        let address = (self.ccr >> CCR_ADMODE_SHIFT) & MODE_MASK != 0;
        let data = (self.ccr >> CCR_DMODE_SHIFT) & MODE_MASK != 0;
        match self.fmode() {
            FMODE_WRITE if data => register == REG_DR,
            FMODE_WRITE | FMODE_READ => {
                (address && register == REG_AR) || (!address && register == REG_IR)
            }
            FMODE_POLL => {
                (address && register == REG_AR)
                    || (!address && (register == REG_CCR || register == REG_IR))
            }
            _ => false,
        }
    }

    /// The read command: `CCR`/`TCR`/`IR`/`ABR`.
    fn read_command(&self) -> Command {
        Command::decode(self.ccr, self.tcr, self.ir, self.abr)
    }

    /// The write command: `WCCR`/`WTCR`/`WIR`/`WABR`.
    fn write_command(&self) -> Command {
        Command::decode(self.wccr, self.wtcr, self.wir, self.wabr)
    }
}

// ---------------------------------------------------------------------------
// the device
// ---------------------------------------------------------------------------

/// An STM32 OCTOSPI memory interface.
#[derive(Debug)]
pub struct Octospi {
    shared: Arc<Shared>,
    regs: RegionRef,
    window: RegionRef,
}

struct Shared {
    state: Mutex<State>,
    bus: Option<Arc<SpiBus>>,
    cs: ChipSelect,
    /// How big the memory-mapped aperture this instance decodes is.
    window: u64,
    /// The interrupt output, connected at realize time.
    irq: Mutex<Option<WireSource>>,
    /// The level it is being held at. An atomic so a debug read is free.
    irq_level: AtomicBool,
    /// `RCC_AHB3ENR.OCTOSPIxEN` and `RCC_AHB3RSTR.OCTOSPIxRST`, as a board's
    /// wires deliver them. Wiring rather than chip state, so it sits beside
    /// the register file and not inside it.
    gate: ClockGate,
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Shared");
        s.field("cs", &self.cs).field("window", &self.window);
        match self.state.try_lock() {
            Some(state) => s.field("state", &*state).finish(),
            None => s.field("state", &"<in use>").finish(),
        }
    }
}

impl Shared {
    /// Whether any enabled source is asserting.
    fn irq_state(state: &State) -> bool {
        let sr = state.status();
        let cr = state.cr;
        (cr & CR_TEIE != 0 && sr & SR_TEF != 0)
            || (cr & CR_TCIE != 0 && sr & SR_TCF != 0)
            || (cr & CR_FTIE != 0 && sr & SR_FTF != 0)
            || (cr & CR_SMIE != 0 && sr & SR_SMF != 0)
            || (cr & CR_TOIE != 0 && sr & SR_TOF != 0)
    }

    /// Re-drive the interrupt line from the state.
    fn publish_irq(&self) {
        let level = Level::from_bool(Shared::irq_state(&self.state.lock()));
        self.irq_level.store(level.is_high(), Ordering::Relaxed);
        let port = self.irq.lock().clone();
        if let Some(port) = port {
            port.set(level);
        }
    }

    /// Exchange one byte with whatever is on the chip select, on `lines`
    /// wires, and charge the chip-select-low counter for it.
    ///
    /// A byte is eight bits however wide the phase is, so what the width
    /// changes is the number of *clocks* it took: `8 / lines`. That is the
    /// arithmetic the whole timeout rests on and it is exact — every width a
    /// serial memory has divides eight.
    ///
    /// Called with no lock of ours held: it reaches another device. The cycle
    /// count comes back rather than being folded in here for the same reason.
    fn byte_on(&self, out: u8, lines: Lines) -> (u8, u64) {
        let got = self.bus.as_ref().map_or(IDLE_BYTE, |bus| {
            bus.transfer_wide(u32::from(out), lines) as u8
        });
        (got, lines.cycles(8))
    }

    /// Assert the chip select and clock the header phases of `cmd`.
    ///
    /// Returns how many serial-clock cycles that took. Called with no lock of
    /// ours held: it reaches another device.
    fn open(&self, cmd: &Command, address: u32) -> u64 {
        if let Some(bus) = &self.bus {
            bus.select(Some(self.cs));
        }
        let mut cycles = 0;
        if let Some(phase) = cmd.instruction {
            for i in (0..phase.bytes).rev() {
                cycles += self
                    .byte_on((phase.value >> (8 * u32::from(i))) as u8, phase.lines)
                    .1;
            }
        }
        if let Some((bytes, lines)) = cmd.address {
            for i in (0..bytes).rev() {
                cycles += self.byte_on((address >> (8 * u32::from(i))) as u8, lines).1;
            }
        }
        if let Some(phase) = cmd.alternate {
            for i in (0..phase.bytes).rev() {
                cycles += self
                    .byte_on((phase.value >> (8 * u32::from(i))) as u8, phase.lines)
                    .1;
            }
        }
        // The dummy phase is a count of bits on the wire; the link moves
        // bytes, so a phase that is not a whole number of them is rounded up
        // — a fractional byte is a byte, and a driver that programmed one has
        // asked for something the fabric cannot frame.
        let dummy_lines = cmd.data_lines();
        for _ in 0..cmd.dummy_bits.div_ceil(8) {
            cycles += self.byte_on(IDLE_BYTE, dummy_lines).1;
        }
        cycles
    }

    /// Release the chip select.
    fn close(&self) {
        if let Some(bus) = &self.bus {
            bus.select(None);
        }
    }

    /// End one chip-select assertion that lasted `cycles`, raising `TOF` if
    /// the timeout counter was enabled and it went on too long.
    ///
    /// The chip select is released either way — this model has no idle period
    /// with `NCS` low, which is exactly why the counter measures the assertion
    /// rather than the idle after it. See the module docs.
    fn end_select(&self, cycles: u64) {
        self.close();
        let raise = {
            let mut state = self.state.lock();
            // The counter belongs to the assertion that just ended. Zeroing it
            // here rather than at the next `open` is what keeps it out of an
            // *idle* snapshot, where a leftover count would be state the
            // peripheral no longer has — and `catalog`'s resume ledger
            // notices, because a restore normalises it and the re-save differs.
            state.cs_cycles = 0;
            if state.cr & CR_TCEN != 0 && cycles > u64::from(state.lptr) {
                state.sr |= SR_TOF;
                true
            } else {
                false
            }
        };
        if raise {
            self.publish_irq();
        }
    }

    /// Run a complete self-contained frame.
    ///
    /// The data phase is split wherever `DCR3` says the chip select must be
    /// released — at a `CSBOUND` boundary, after `MAXTRAN + 1` bytes — and
    /// each piece is a fresh frame at the address it starts from, which is
    /// what the hardware issues and what a PSRAM's tCEM needs.
    fn frame(&self, cmd: &Command, address: u32, data: &mut [u8], writing: bool) {
        let (boundary, maxtran) = {
            let state = self.state.lock();
            (state.cs_boundary(), state.max_transfer())
        };
        if !cmd.has_data() || data.is_empty() {
            let cycles = self.open(cmd, address);
            self.end_select(cycles);
            return;
        }
        let lines = cmd.data_lines();
        let mut at = 0u64;
        let total = data.len() as u64;
        while at < total {
            let base = u64::from(address) + at;
            let mut span = total - at;
            if let Some(boundary) = boundary {
                // How far it is to the next boundary from here.
                span = span.min(boundary - (base % boundary));
            }
            if let Some(maxtran) = maxtran {
                span = span.min(maxtran);
            }
            let mut cycles = self.open(cmd, base as u32);
            for byte in &mut data[at as usize..(at + span) as usize] {
                let (got, spent) = self.byte_on(if writing { *byte } else { IDLE_BYTE }, lines);
                cycles += spent;
                if !writing {
                    *byte = got;
                }
            }
            self.end_select(cycles);
            at += span;
        }
    }
}

impl Octospi {
    /// Validate `props` and build the peripheral.
    ///
    /// Properties:
    ///
    /// * `link` — required, and `"transactional"` is the only value this
    ///   peripheral can take; see the error text for why.
    /// * `bus` — the named [`SpiBus`] the memory sits on. Required.
    /// * `cs` — which chip select the memory answers on.
    /// * `window` — how much address space the memory-mapped aperture decodes.
    ///   Defaults to the architectural 256 MiB; a board that maps less says so
    ///   here rather than truncating the region in its `map` statement.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] for an unknown or missing property,
    /// [`Error::Config`] for an unusable `link`, a `cs` out of range, or a
    /// `window` that is not a power of two.
    pub fn new(props: &Props) -> Result<Octospi> {
        let mut r = props.reader();
        let link_name = r.require_str("link")?.to_string();
        let bus_name = r.require_str("bus")?.to_string();
        let cs = r.or_range("cs", 0u64, 0..=(MAX_CHIP_SELECTS as u64 - 1))?;
        let window = r.or_size("window", WINDOW_BYTES)?;
        r.finish()?;

        let link = Link::from_name(&link_name).ok_or_else(|| {
            config(alloc::format!(
                "`link` is `{link_name}`; it must be one of {:?} — see docs/buses/low-speed.md",
                Link::NAMES
            ))
        })?;
        if link != Link::Transactional {
            return Err(config(String::from(
                "OCTOSPI can only be modelled `transactional`, and the property is still \
                 required so the machine file says so out loud: a memory-mapped access happens \
                 inside a guest load, and a `wired` link would have to pace edges through the \
                 scheduler while the CPU is mid-access — which the core cannot express. Put a \
                 `spi.controller` or an `stm32.spi` on the bus if you want the edges.",
            )));
        }
        if !window.is_power_of_two() || window > WINDOW_BYTES {
            return Err(config(alloc::format!(
                "`window` is {window:#x}; the aperture is a power of two of at most \
                 {WINDOW_BYTES:#x} (AN5050 §3.3.3's 256 MiB per instance)"
            )));
        }
        let bus = buses::attach(props, &bus_name)?;
        Ok(Octospi::with_bus(Some(bus), ChipSelect(cs as u8), window))
    }

    /// A peripheral on a bus the caller already holds.
    #[must_use]
    pub fn with_bus(bus: Option<Arc<SpiBus>>, cs: ChipSelect, window: u64) -> Octospi {
        let shared = Arc::new(Shared {
            state: Mutex::with_rank(LockRank::DEVICE, State::default()),
            bus,
            cs,
            window,
            irq: Mutex::with_rank(LockRank::WIRE, None),
            irq_level: AtomicBool::new(false),
            gate: ClockGate::new(),
        });
        let regs: RegionRef = Arc::new(Region::io(
            "octospi",
            REGISTER_BYTES,
            Arc::new(RegisterBlock {
                shared: Arc::clone(&shared),
            }) as Arc<dyn MemOps>,
        ));
        let window_region: RegionRef = Arc::new(Region::io(
            "octospi-mem",
            window,
            Arc::new(MappedWindow {
                shared: Arc::clone(&shared),
            }) as Arc<dyn MemOps>,
        ));
        Octospi {
            shared,
            regs,
            window: window_region,
        }
    }

    /// The bus the memory sits on.
    #[must_use]
    pub fn bus(&self) -> Option<&Arc<SpiBus>> {
        self.shared.bus.as_ref()
    }

    /// How much address space the memory-mapped aperture decodes.
    #[must_use]
    pub fn window_bytes(&self) -> u64 {
        self.shared.window
    }

    /// `SR`, as software would read it.
    #[must_use]
    pub fn status(&self) -> u32 {
        self.shared.state.lock().status()
    }

    /// Whether a transaction is open with the chip select asserted.
    #[must_use]
    pub fn busy(&self) -> bool {
        self.shared.state.lock().open
    }

    /// Whether the interrupt output is asserted.
    #[must_use]
    pub fn irq_asserted(&self) -> bool {
        self.shared.irq_level.load(Ordering::Relaxed)
    }
}

impl Gated for Shared {
    fn clock_gate(&self) -> &ClockGate {
        &self.gate
    }

    fn gate_reset(&self) {
        // `RCC_AHB3RSTR.OCTOSPIxRST`: the register file goes back to its reset
        // values, which is what `Device::reset` does to it — chip select
        // included, because a block held in reset is not still holding a part
        // selected halfway through an indirect transfer.
        let was_open = {
            let mut state = self.state.lock();
            let open = state.open;
            *state = State::default();
            open
        };
        if was_open {
            self.close();
        }
        self.publish_irq();
    }
}

// ---------------------------------------------------------------------------
// the register block
// ---------------------------------------------------------------------------

struct RegisterBlock {
    shared: Arc<Shared>,
}

impl fmt::Debug for RegisterBlock {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("RegisterBlock").finish_non_exhaustive()
    }
}

/// What a register write asks for once the state lock is released.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum After {
    Nothing,
    /// Open a transaction: this command, at this address, writing or reading.
    Start {
        cmd: Command,
        address: u32,
        writing: bool,
    },
    /// The transaction ended; release the chip select.
    Close,
    /// Run one automatic-status poll of this command at this address.
    Poll {
        cmd: Command,
        address: u32,
    },
}

impl RegisterBlock {
    fn read_register(&self, offset: u64, debug: bool) -> u32 {
        let state = self.shared.state.lock();
        match offset {
            0x000 => state.cr,
            0x008 => state.dcr1,
            0x00c => state.dcr2,
            0x010 => state.dcr3,
            0x014 => state.dcr4,
            0x020 => state.status(),
            0x040 => state.dlr,
            0x048 => state.ar,
            // `DR` is handled by the caller, which has to clock the bus and so
            // cannot hold this lock. AN5050 §3.3.3: in memory-mapped mode it
            // "has no meaning and returns 0".
            0x050 => 0,
            0x080 => state.psmkr,
            0x088 => state.psmar,
            0x090 => state.pir,
            0x100 => state.ccr,
            0x108 => state.tcr,
            0x110 => state.ir,
            0x120 => state.abr,
            0x130 => state.lptr,
            0x140 => state.wpccr,
            0x148 => state.wptcr,
            0x150 => state.wpir,
            0x160 => state.wpabr,
            0x180 => state.wccr,
            0x188 => state.wtcr,
            0x190 => state.wir,
            0x1a0 => state.wabr,
            0x200 => state.hlcr,
            _ => {
                let _ = debug;
                0
            }
        }
    }

    fn write_register(&self, offset: u64, value: u32) -> After {
        let mut state = self.shared.state.lock();
        match offset {
            0x000 => {
                let was_enabled = state.cr & CR_EN != 0;
                state.cr = value & !CR_ABORT;
                if value & CR_ABORT != 0 || (was_enabled && state.cr & CR_EN == 0) {
                    // An abort — or disabling the peripheral — ends whatever
                    // was in flight and releases the chip select. `ABORT` is
                    // self-clearing, which is why it is masked out above.
                    if state.open {
                        state.open = false;
                        state.remaining = 0;
                        state.sr |= SR_TCF;
                        return After::Close;
                    }
                }
                After::Nothing
            }
            0x008 => {
                state.dcr1 = value;
                After::Nothing
            }
            0x00c => {
                state.dcr2 = value;
                After::Nothing
            }
            0x010 => {
                state.dcr3 = value;
                After::Nothing
            }
            0x014 => {
                state.dcr4 = value;
                After::Nothing
            }
            // `SR` is read-only; `FCR` clears what it is written with.
            0x020 => After::Nothing,
            0x024 => {
                state.sr &= !(value & FCR_MASK);
                After::Nothing
            }
            0x040 => {
                state.dlr = value;
                After::Nothing
            }
            REG_AR => {
                state.ar = value;
                // Writing `AR` triggers a transaction that has an address
                // phase and no data for the software to supply.
                if state.starts_on(REG_AR) {
                    self.trigger(&mut state, value)
                } else {
                    After::Nothing
                }
            }
            0x080 => {
                state.psmkr = value;
                After::Nothing
            }
            0x088 => {
                state.psmar = value;
                After::Nothing
            }
            0x090 => {
                state.pir = value;
                After::Nothing
            }
            REG_CCR => {
                state.ccr = value;
                // Not a trigger in indirect mode: a transaction with no
                // address phase starts when the *instruction* is written, and
                // a driver programs `CCR` before `IR`. In status polling with
                // no address phase it is one (RM0432 §19.4.14).
                if state.starts_on(REG_CCR) {
                    self.trigger(&mut state, 0)
                } else {
                    After::Nothing
                }
            }
            0x108 => {
                state.tcr = value;
                After::Nothing
            }
            REG_IR => {
                state.ir = value;
                if state.starts_on(REG_IR) {
                    self.trigger(&mut state, 0)
                } else {
                    After::Nothing
                }
            }
            0x120 => {
                state.abr = value;
                After::Nothing
            }
            0x130 => {
                state.lptr = value;
                After::Nothing
            }
            0x140 => {
                state.wpccr = value;
                After::Nothing
            }
            0x148 => {
                state.wptcr = value;
                After::Nothing
            }
            0x150 => {
                state.wpir = value;
                After::Nothing
            }
            0x160 => {
                state.wpabr = value;
                After::Nothing
            }
            0x180 => {
                state.wccr = value;
                After::Nothing
            }
            0x188 => {
                state.wtcr = value;
                After::Nothing
            }
            0x190 => {
                state.wir = value;
                After::Nothing
            }
            0x1a0 => {
                state.wabr = value;
                After::Nothing
            }
            0x200 => {
                state.hlcr = value;
                After::Nothing
            }
            _ => After::Nothing,
        }
    }

    /// Begin an indirect transaction, if the mode calls for one.
    fn trigger(&self, state: &mut State, address: u32) -> After {
        if state.cr & CR_EN == 0 || state.open {
            return After::Nothing;
        }
        let cmd = state.read_command();
        match state.fmode() {
            FMODE_POLL => After::Poll { cmd, address },
            mode @ (FMODE_READ | FMODE_WRITE) => {
                let writing = mode == FMODE_WRITE;
                if !cmd.has_data() {
                    // A command with no data phase — `06h` write enable, `20h`
                    // sector erase — is complete the moment its header has
                    // been clocked.
                    state.sr |= SR_TCF;
                    return After::Start {
                        cmd,
                        address,
                        writing,
                    };
                }
                // `DLR` holds the length less one (ST's HAL writes
                // `DLR = n - 1` and reads back `n = DLR + 1`).
                state.remaining = u64::from(state.dlr) + 1;
                state.open = true;
                state.writing = writing;
                After::Start {
                    cmd,
                    address,
                    writing,
                }
            }
            // Memory-mapped: nothing indirect happens. AN5050 §3.3.3 says
            // `DLR` has no meaning in this mode, and `AR` is not the address —
            // the bus transaction is.
            _ => After::Nothing,
        }
    }
}

impl MemOps for RegisterBlock {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        if !matches!(dst.len(), 1 | 2 | 4) {
            return Err(BusError::BadAccess);
        }
        let register = offset & !3;
        let within = offset - register;
        if within + dst.len() as u64 > 4 {
            return Err(BusError::BadAccess);
        }
        if !self.shared.gate.live() {
            // No `OCTOSPIxEN`, or `OCTOSPIxRST` standing: the block is not
            // readable and what comes back is zero ([`gate`](super::gate)). A
            // debug read sees the same nothing, because that is what the bus
            // itself returns — and a gated `DR` clocks no byte out of the
            // flash either way.
            dst.fill(0);
            return Ok(());
        }
        if register == 0x050 {
            let result = self.read_data(dst, attrs);
            if !attrs.debug {
                self.shared.publish_irq();
            }
            return result;
        }
        let bytes = self.read_register(register, attrs.debug).to_le_bytes();
        for (i, byte) in dst.iter_mut().enumerate() {
            *byte = bytes[within as usize + i];
        }
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if !matches!(src.len(), 1 | 2 | 4) {
            return Err(BusError::BadAccess);
        }
        let register = offset & !3;
        let within = offset - register;
        if within + src.len() as u64 > 4 {
            return Err(BusError::BadAccess);
        }
        if attrs.debug {
            // A debug write would start a transaction or push a byte into a
            // flash, neither of which the core can make harmless.
            return Err(BusError::BadAccess);
        }
        if !self.shared.gate.live() {
            // Not effective: the write is lost, so it opens no transaction and
            // pushes nothing into the flash.
            return Ok(());
        }
        if register == 0x050 {
            return self.write_data(src);
        }
        // A narrow store reaches its own lane and leaves the rest alone.
        let old = self.read_register(register, true);
        let mut bytes = old.to_le_bytes();
        for (i, byte) in src.iter().enumerate() {
            bytes[within as usize + i] = *byte;
        }
        let after = self.write_register(register, u32::from_le_bytes(bytes));
        self.settle(after);
        self.shared.publish_irq();
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::ANY
            .with_widths(Width::U8, Width::U32)
            .with_endian(Endian::Little)
    }
}

impl RegisterBlock {
    /// Perform the outward half of a register write.
    fn settle(&self, after: After) {
        match after {
            After::Nothing => {}
            After::Start {
                cmd,
                address,
                writing,
            } => {
                let cycles = self.shared.open(&cmd, address);
                let close = {
                    let mut state = self.shared.state.lock();
                    state.cs_cycles = cycles;
                    !state.open
                };
                if close {
                    // A header-only command: nothing more to clock, so the
                    // chip select rises here — which is where the flash
                    // commits it.
                    self.shared.end_select(cycles);
                }
                let _ = writing;
            }
            After::Close => {
                let cycles = self.shared.state.lock().cs_cycles;
                self.shared.end_select(cycles);
            }
            After::Poll { cmd, address } => self.poll(&cmd, address),
        }
    }

    /// One automatic-status poll.
    ///
    /// Exactly one, deliberately. The parts on this fabric complete a program
    /// or an erase inside the frame that commits it (`dev::flash::spinor`'s
    /// module docs say why), so a status that does not match on the first read
    /// cannot come to match: repeating would be an unbounded loop that learns
    /// nothing. `PIR`, the polling interval, is stored and read back and paces
    /// nothing.
    ///
    /// `APMS` still means what it means: with it set the transaction stops on
    /// the match, so `TCF` follows `SMF`; with it clear the peripheral would
    /// keep polling, so `TCF` does not set and the driver is expected to write
    /// `ABORT` — which this model honours and which is what ends the frame.
    fn poll(&self, cmd: &Command, address: u32) {
        let (bytes, mask, expect, any, stop) = {
            let state = self.shared.state.lock();
            (
                (u64::from(state.dlr) + 1).min(4) as usize,
                state.psmkr,
                state.psmar,
                state.cr & CR_PMM != 0,
                state.cr & CR_APMS != 0,
            )
        };
        let mut buf = alloc::vec![0u8; bytes];
        self.shared.frame(cmd, address, &mut buf, false);
        let mut got = 0u32;
        for (i, byte) in buf.iter().enumerate() {
            got |= u32::from(*byte) << (8 * i);
        }
        let matched = if any {
            (got ^ expect) & mask != mask
        } else {
            got & mask == expect & mask
        };
        let mut state = self.shared.state.lock();
        if matched {
            state.sr |= SR_SMF;
            if stop {
                state.sr |= SR_TCF;
            }
        }
    }

    /// Read from `DR`, popping bytes out of the open transaction.
    fn read_data(&self, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        if attrs.debug {
            // Popping a byte out of a flash is exactly the side effect
            // `MemAttrs::debug` forbids.
            dst.fill(0);
            return Ok(());
        }
        let mut close = false;
        let lines = self.shared.state.lock().read_command().data_lines();
        for byte in dst.iter_mut() {
            let take = {
                let mut state = self.shared.state.lock();
                if !state.open || state.writing || state.remaining == 0 {
                    false
                } else {
                    state.remaining -= 1;
                    if state.remaining == 0 {
                        state.open = false;
                        state.sr |= SR_TCF;
                        close = true;
                    }
                    true
                }
            };
            if take {
                let (got, spent) = self.shared.byte_on(IDLE_BYTE, lines);
                *byte = got;
                self.shared.state.lock().cs_cycles += spent;
            } else {
                *byte = 0;
            }
        }
        if close {
            let cycles = self.shared.state.lock().cs_cycles;
            self.shared.end_select(cycles);
        }
        Ok(())
    }

    /// Write to `DR`, pushing bytes into the open transaction.
    ///
    /// An indirect write with a data phase starts here: the first `DR` write
    /// with no transaction open asserts the chip select and clocks the
    /// header, then this write's bytes (RM0432 §19.4.8).
    fn write_data(&self, src: &[u8]) -> MemResult {
        let start = {
            let mut state = self.shared.state.lock();
            if state.cr & CR_EN != 0 && !state.open && state.starts_on(REG_DR) {
                // `DLR` holds the length less one.
                state.remaining = u64::from(state.dlr) + 1;
                state.open = true;
                state.writing = true;
                Some((state.read_command(), state.ar))
            } else {
                None
            }
        };
        if let Some((cmd, address)) = start {
            let cycles = self.shared.open(&cmd, address);
            self.shared.state.lock().cs_cycles = cycles;
        }
        let mut close = false;
        let lines = self.shared.state.lock().read_command().data_lines();
        for byte in src {
            let push = {
                let mut state = self.shared.state.lock();
                if !state.open || !state.writing || state.remaining == 0 {
                    false
                } else {
                    state.remaining -= 1;
                    if state.remaining == 0 {
                        state.open = false;
                        state.sr |= SR_TCF;
                        close = true;
                    }
                    true
                }
            };
            if push {
                let spent = self.shared.byte_on(*byte, lines).1;
                self.shared.state.lock().cs_cycles += spent;
            }
        }
        if close {
            let cycles = self.shared.state.lock().cs_cycles;
            self.shared.end_select(cycles);
        }
        Ok(())
    }
}

// ---------------------------------------------------------------------------
// the memory-mapped window
// ---------------------------------------------------------------------------

/// The aperture the flash appears in.
struct MappedWindow {
    shared: Arc<Shared>,
}

impl fmt::Debug for MappedWindow {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("MappedWindow").finish_non_exhaustive()
    }
}

impl MappedWindow {
    /// Whether the peripheral is in a position to answer, and the command to
    /// answer with.
    fn armed(&self, writing: bool) -> Option<Command> {
        if !self.shared.gate.live() {
            // A peripheral with no clock decodes nothing: it could not clock a
            // frame out of the flash to answer with, and the aperture is not a
            // register block whose "reads as zero" rule could stand in for
            // that. The caller turns this into `Unassigned`, which is what a
            // window nobody armed already gives.
            return None;
        }
        let state = self.shared.state.lock();
        if state.cr & CR_EN == 0 || state.fmode() != FMODE_MAPPED || state.open {
            return None;
        }
        Some(if writing {
            state.write_command()
        } else {
            state.read_command()
        })
    }

    /// Whether `offset .. offset + len` is inside the memory `DEVSIZE`
    /// describes.
    fn in_device(&self, offset: u64, len: u64) -> bool {
        let state = self.shared.state.lock();
        offset.saturating_add(len) <= state.device_bytes()
    }

    fn fault(&self) -> BusError {
        self.shared.state.lock().sr |= SR_TEF;
        BusError::BadAccess
    }
}

impl MemOps for MappedWindow {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        if attrs.debug {
            // See the module docs: reaching the flash means clocking a frame,
            // which moves another device's state machine. There is no
            // side-effect-free route through a bus, so the honest answer is to
            // refuse rather than to quietly disturb the guest.
            return Err(BusError::BadAccess);
        }
        let Some(cmd) = self.armed(false) else {
            // A window nothing has configured is a window that does not
            // decode: AN5050's peripheral answers only while `FMODE = 11`.
            return Err(BusError::Unassigned);
        };
        if !self.in_device(offset, dst.len() as u64) {
            // ST's own errata put it plainly: an access at or above
            // `2^(DEVSIZE+1)` "should get an error response".
            return Err(self.fault());
        }
        let Ok(address) = u32::try_from(offset) else {
            return Err(self.fault());
        };
        self.shared.frame(&cmd, address, dst, false);
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if attrs.debug {
            return Err(BusError::BadAccess);
        }
        let Some(cmd) = self.armed(true) else {
            return Err(BusError::Unassigned);
        };
        if !self.in_device(offset, src.len() as u64) {
            return Err(self.fault());
        }
        let Ok(address) = u32::try_from(offset) else {
            return Err(self.fault());
        };
        // The write set is a separate command, and a board that never
        // programmed `WCCR` gets a frame with no data phase — which is what
        // the silicon does with an unconfigured write path.
        let mut buf = src.to_vec();
        self.shared.frame(&cmd, address, &mut buf, true);
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        // Firmware executes out of this window and copies megabytes through
        // it, and both arrive as whatever width the core felt like.
        AccessConstraints::ANY
            .with_widths(Width::U8, Width::U64)
            .with_endian(Endian::Little)
    }
}

// ---------------------------------------------------------------------------
// Device
// ---------------------------------------------------------------------------

impl Device for Octospi {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // Nothing outward: `map` statements place both regions.
        Ok(())
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        // `enable` and `reset`, and an OCTOSPI has no other input: its data
        // path is a bus rather than a pin.
        gate::sink(&self.shared, port, sources)
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port != "irq" {
            return Err(Error::Config {
                at: String::from(port),
                message: String::from("an OCTOSPI drives only `irq`"),
            });
        }
        *self.shared.irq.lock() = Some(source);
        self.shared.publish_irq();
        Ok(())
    }

    fn announce(&self, _port: &str) {
        self.shared.publish_irq();
    }

    fn reset(&self, _kind: ResetKind) {
        let was_open = {
            let mut state = self.shared.state.lock();
            let open = state.open;
            *state = State::default();
            open
        };
        if was_open {
            // A reset with a frame open must release the chip select, or the
            // part on the other end stays selected for ever.
            self.shared.close();
        }
        self.shared.publish_irq();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let state = *self.shared.state.lock();
        for value in [
            state.cr,
            state.dcr1,
            state.dcr2,
            state.dcr3,
            state.dcr4,
            state.sr,
            state.dlr,
            state.ar,
            state.psmkr,
            state.psmar,
            state.pir,
            state.ccr,
            state.tcr,
            state.ir,
            state.abr,
            state.lptr,
            state.wpccr,
            state.wptcr,
            state.wpir,
            state.wpabr,
            state.wccr,
            state.wtcr,
            state.wir,
            state.wabr,
            state.hlcr,
        ] {
            w.write_u32(value)?;
        }
        // The open transaction. A snapshot taken between an `AR` write and the
        // last `DR` read has the flash selected and part-way through a frame;
        // restoring it as idle would strand the part.
        w.write_bool(state.open)?;
        w.write_bool(state.writing)?;
        w.write_u64(state.remaining)?;
        // v2: how long the open transaction has held the chip select, in
        // serial-clock cycles. See `State::cs_cycles`.
        w.write_u64(state.cs_cycles)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut values = [0u32; 25];
        for value in &mut values {
            *value = r.read_u32()?;
        }
        let open = r.read_bool()?;
        let writing = r.read_bool()?;
        let remaining = r.read_u64()?;
        let cs_cycles = r.read_u64()?;
        let state = State {
            cr: values[0],
            dcr1: values[1],
            dcr2: values[2],
            dcr3: values[3],
            dcr4: values[4],
            sr: values[5],
            dlr: values[6],
            ar: values[7],
            psmkr: values[8],
            psmar: values[9],
            pir: values[10],
            ccr: values[11],
            tcr: values[12],
            ir: values[13],
            abr: values[14],
            lptr: values[15],
            wpccr: values[16],
            wptcr: values[17],
            wpir: values[18],
            wpabr: values[19],
            wccr: values[20],
            wtcr: values[21],
            wir: values[22],
            wabr: values[23],
            hlcr: values[24],
            open,
            writing,
            // Bounded by the snapshot's own length field, so a corrupt one
            // cannot become four billion outstanding bytes.
            remaining: if open {
                remaining.min(u64::from(values[6]) + 1)
            } else {
                0
            },
            cs_cycles: if open { cs_cycles } else { 0 },
        };
        let was_open = {
            let mut slot = self.shared.state.lock();
            let was = slot.open;
            *slot = state;
            was
        };
        if was_open && !state.open {
            self.shared.close();
        }
        if state.open
            && let Some(bus) = &self.shared.bus
        {
            // The chip select this controller was holding when the snapshot
            // was taken. Put back silently: a fresh bus has nothing selected,
            // and going through `select` would deliver a falling edge the part
            // never saw, which is where a slave *starts a frame* — over the
            // open transaction this is restoring. See
            // `bus::spi::SpiBus::restore_select`.
            bus.restore_select(Some(self.shared.cs));
        }
        self.shared.publish_irq();
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        match name {
            "" | "regs" => Some(Arc::clone(&self.regs)),
            "mem" | "flash" => Some(Arc::clone(&self.window)),
            _ => None,
        }
    }
}

impl Instance for Octospi {}

/// The `stm32.octospi` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "STM32 OCTOSPI: indirect read and write, automatic status polling, and a \
              memory-mapped window a CPU can execute out of",
    properties: &[
        PropertySpec {
            name: "link",
            kind: ValueKind::Str,
            required: true,
            summary: "`transactional`; required so the machine file states the choice",
        },
        PropertySpec {
            name: "bus",
            kind: ValueKind::Str,
            required: true,
            summary: "the named SPI bus the external memory sits on",
        },
        PropertySpec {
            name: "cs",
            kind: ValueKind::Uint,
            required: false,
            summary: "which chip select the memory answers on (default 0)",
        },
        PropertySpec {
            name: "window",
            kind: ValueKind::Size,
            required: false,
            summary: "how much address space the memory-mapped aperture decodes (default 256M)",
        },
    ],
    construct: |props| Ok(Box::new(Octospi::new(props)?)),
};

/// Add [`CLASS`] to a registry.
///
/// # Errors
///
/// [`Error::Config`] if something already claimed the name.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind [`CLASS`] into the machine graph.
///
/// # Errors
///
/// [`Error::Config`] if the class is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Octospi::new(props)?)))
}

/// Register this class's snapshot upgrade steps.
///
/// `crate::machine::default_migrations` calls this, so a save state written by
/// an older build loads through [`Machine::load`](crate::machine::Machine::load)
/// with nothing for the caller to arrange.
///
/// # v1 -> v2: the chip-select cycle counter
///
/// v1 ended after the open transaction's `remaining`; v2 appends the
/// serial-clock count that `CR.TCEN` turns into `SR.TOF`. The v1 encoding is a
/// *prefix* of the v2 one, so the step is a verbatim copy followed by a zero —
/// which is what a v1 build meant by it, since a v1 build never let `TOF` set
/// at all. A snapshot taken part way through a long indirect burst therefore
/// restores with the counter back at nothing, and the timeout on the far side
/// of the restore measures only what followed. That is the honest limit: v1
/// did not record the number, so no upgrade can produce it.
///
/// The copy is verbatim rather than field-by-field for the reason
/// `dev::flash::spinor::migrations` gives: re-decoding every field only to
/// re-encode it identically is a second copy of `load` that nothing forces to
/// stay in step.
///
/// # Errors
///
/// [`Error::State`] if a step is already registered for this class.
pub fn migrations(migrations: &mut crate::core::state::Migrations) -> Result<()> {
    migrations.register(CLASS_NAME, 1, |r, out| {
        let body = r.take(r.remaining())?;
        out.extend_from_slice(body);
        out.write_u64(0)
    })
}

/// What the validator should know about `stm32.octospi`.
#[must_use]
pub fn schema() -> ClassSchema {
    let schema = ClassSchema::new(CLASS_NAME)
        .prop(
            PropSchema::new("link", ValueKind::Str)
                .required()
                .values(Link::NAMES),
        )
        .prop(PropSchema::new("bus", ValueKind::Str).required())
        .prop(PropSchema::new("cs", ValueKind::Uint).range(0, MAX_CHIP_SELECTS as u64 - 1))
        .prop(PropSchema::new("window", ValueKind::Size))
        .port("irq", crate::machine::validate::PortDir::Out)
        .region("")
        .region("regs")
        .region("mem")
        .region("flash");
    // `RCC_AHB3ENR.OCTOSPIxEN` and `RCC_AHB3RSTR.OCTOSPIxRST`.
    gate::ports(schema)
}

#[cfg(test)]
mod tests;

// A QSPI PSRAM behind this controller (`docs/split/design.md` §2.5).
#[cfg(all(test, feature = "dev-psram-qspi"))]
mod psram_tests;
