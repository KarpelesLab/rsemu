//! The STM32 **QUADSPI** memory interface of the STM32H742/743/753/750 (and
//! the F446/F469/F7 family that carries the same block), and its
//! memory-mapped window.
//!
//! # Which manual, and why this is not `stm32.octospi`
//!
//! Written from ST **RM0433** Rev 9, chapter **23** *Quad-SPI interface
//! (QUADSPI)*, with the register and bit names of ST's CMSIS device header
//! `stm32h743xx.h` (`QUADSPI_TypeDef`, `QUADSPI_CR_*`; cmsis-device-h7,
//! Apache-2.0). No emulator, driver or HAL source was consulted
//! (`ROADMAP.md` §1).
//!
//! The OCTOSPI that the L4+, H7A3/H7B3, L5 and U5 carry is the *successor* of
//! this block, and the register files do not line up: here the whole command
//! — instruction, the four phase modes and sizes, the dummy count and the
//! functional mode — is one register, `CCR`, at `0x14`; there it is spread
//! over `CR`, `CCR`, `TCR` and `IR` at `0x100`+ with a second set for writes.
//! The modes are two bits here (no octal), and there is a real **32-byte
//! FIFO** whose fill level, threshold and refill rule a driver can see. So
//! this is a class of its own, `stm32.quadspi`, and it shares the fabric —
//! [`crate::bus::spi`], [`Lines`] and the chip-select protocol — with
//! `stm32.octospi` rather than that model's state machine, which is welded to
//! OCTOSPI's `CSBOUND`/`MAXTRAN`/`TCR` registers this block does not have.
//!
//! # The register file (RM0433 §23.5, Table 202)
//!
//! | Offset | Register | What is modelled |
//! | --- | --- | --- |
//! | `0x00` | `CR` | `EN`, `ABORT`, `FTHRES`, `PMM`, `APMS` and the five interrupt enables act; `PRESCALER`, `SSHIFT`, `TCEN`, `FSEL`, `DFM` and `DMAEN` are stored |
//! | `0x04` | `DCR` | `FSIZE` bounds every access; `CSHT` and `CKMODE` are stored |
//! | `0x08` | `SR` | `TEF`, `TCF`, `FTF`, `SMF`, `TOF`, `BUSY`, `FLEVEL` |
//! | `0x0c` | `FCR` | write one to clear `TEF`/`TCF`/`SMF`/`TOF` |
//! | `0x10` | `DLR` | the data length less one; all ones is "to the end of the memory" |
//! | `0x14` | `CCR` | the command, and `FMODE`, `SIOO`, `FRCM`, `DDRM`, `DHHC` |
//! | `0x18` | `AR` | the address; ignored while `BUSY` or memory-mapped |
//! | `0x1c` | `ABR` | the alternate bytes |
//! | `0x20` | `DR` | the FIFO face: a byte access moves one byte, a half-word two, a word four |
//! | `0x24`, `0x28` | `PSMKR`, `PSMAR` | the status-polling mask and match |
//! | `0x2c` | `PIR` | the polling interval, stored (see below) |
//! | `0x30` | `LPTR` | the memory-mapped timeout, stored (see below) |
//!
//! Every field RM0433 marks "can be written only when `BUSY` = 0" ignores a
//! write while `BUSY` is set, as on the part: `DCR`, `DLR`, `CCR`, `AR`,
//! `ABR`, `PSMKR`, `PSMAR`, `PIR`, `LPTR`, and `CR`'s `PRESCALER`, `PMM`,
//! `APMS`, `FSEL`, `DFM`, `SSHIFT` and `TCEN`. `CR.DMAEN` (bit 2) is
//! "reserved" in RM0433 and defined in the CMSIS header "for software
//! compatibility"; it is stored and drives the `dma` pin.
//!
//! # When a command starts (§23.3.5)
//!
//! "A command starts as soon as firmware gives the last information that is
//! necessary for this command":
//!
//! * a **`CCR`** write, when there is no address phase and no data is to be
//!   written (`FMODE = 01`, or `DMODE = 00`);
//! * an **`AR`** write, when there is an address and no data to write;
//! * a **`DR`** write, in indirect write with a data phase.
//!
//! Automatic status polling starts the same way as indirect read (§23.3.6).
//! `ABR` never starts anything. A command only starts with `CR.EN` set.
//!
//! An address at or above `2^(FSIZE + 1)`, or an indirect transfer whose
//! `AR + DLR + 1` runs past it, sets `TEF` and starts nothing (§23.3.14).
//! `DLR = 0xFFFF_FFFF` transfers to the end of the memory, and with
//! `FSIZE = 31` for ever, until `ABORT`.
//!
//! # The FIFO (§23.3.5, "FIFO and data management")
//!
//! **Indirect read** clocks the header, then fills the 32-byte FIFO from the
//! memory. It stops when the FIFO is full and "does not restart until 4
//! bytes become vacant in the FIFO (when `FLEVEL` ≤ 11)" — sic; the rule as
//! the paragraph states it is four vacant bytes, and that is what this model
//! does. So a driver that pops one byte from a full FIFO reads `FLEVEL = 31`,
//! as on the part. The chip select rises and `TCF` sets when the last byte has
//! been read *from the memory*; `BUSY` stays set until the FIFO is also empty
//! (§23.3.15). `FTF` is "the number of valid bytes … above the threshold"
//! (`FLEVEL ≥ FTHRES + 1`), "also set if there are data in the FIFO after the
//! last byte is read from the flash memory".
//!
//! **Indirect write** drains the FIFO into the memory as soon as bytes land
//! in it, so it is always empty and `FTF` — "the number of empty bytes … above
//! the threshold" — is set whenever `FMODE = 00` and the block is enabled.
//! That is what a polled driver waits for *before* its first `DR` write, which
//! is the write that starts the command. Bytes beyond `DLR + 1` are flushed
//! "at the end of the write operation (when `TCF` is set)".
//!
//! `DR` is little-endian: the first byte out of the FIFO is `DATA[7:0]`.
//!
//! # Time
//!
//! **This block takes none**, for the reason `stm32.octospi`'s module docs
//! give: a memory-mapped access happens *inside a guest load*, so its frame is
//! clocked to completion within the access, and an indirect read's FIFO is
//! refilled within the `DR` read that made room. The memories on this fabric
//! complete a program or an erase inside the frame that commits it
//! (`flash.spinor`), so nothing a driver waits on is lost by that. Three
//! consequences, stated rather than hidden:
//!
//! * **Status polling** (§23.3.6) polls once when it starts, and then **once
//!   more each time the guest reads `SR`** while `BUSY` says polling is still
//!   going on — the polls the part would have made in the time that read
//!   stood for. `PIR` paces nothing. A debug read of `SR` polls nothing.
//! * **The memory-mapped timeout** (`CR.TCEN`, `LPTR`) counts idle cycles
//!   after a prefetch, and this model neither prefetches nor holds `NCS` low
//!   between accesses — each access is a complete frame. So the state the
//!   counter exists to end never arises: `TOF` never sets, and `BUSY` stays
//!   high after the first mapped access until `ABORT` or `EN = 0`, which is
//!   what §23.3.15 says the part does with `TCEN` clear.
//! * `PRESCALER`, `CSHT`, `SSHIFT`, `CKMODE` and `DHHC` shape timing on the
//!   wire and are stored.
//!
//! # What is not modelled
//!
//! * **Dual-flash mode** (`CR.DFM`) and **flash 2** (`CR.FSEL`). There is one
//!   memory, on `bus`/`cs`; the bits are stored and the two side effects the
//!   register descriptions give for `DFM` — `DLR[0]` and `AR[0]` stuck — are
//!   applied, but a dual-flash command still reaches the one part.
//! * **DDR** (`CCR.DDRM`). The link moves bytes, so a DDR frame carries the
//!   same bytes as an SDR one; a part that cares about the clock edge has no
//!   way to see it. The dummy phase stays `DCYC` full clocks either way, as
//!   §23.3.3 says.
//! * **Free-running clock mode** (`CCR.FRCM`) sets `BUSY` with the chip select
//!   high and clocks nothing to anyone; `ABORT` leaves it (§23.3.8).
//! * Memory-mapped **writes**: the QUADSPI's window is read-only, and a store
//!   into it is a bus error.
//!
//! # The memory-mapped window (§23.3.7)
//!
//! The `mem` region, mapped by a board at `QSPI_BASE` (`0x9000_0000` on an
//! H7, 256 MiB). A read inside it with `CR.EN` set and `FMODE = 11` is a frame
//! built from `CCR`/`ABR` with the bus address as the address phase, clocked
//! down [`crate::bus::spi`] to the part on `cs` — so a core executing out of
//! the window executes the bytes really in the flash. Byte, half-word, word
//! and wider accesses are all one frame. With `SIOO` set the instruction goes
//! out only on the first frame after a `CCR` write (§23.3.13), which is what
//! a part in continuous-read mode expects.
//!
//! An access outside `2^(FSIZE + 1)`, or with the block disabled or not in
//! memory-mapped mode, is a **bus error** — "a bus error is generated as a
//! response to the faulty bus master request" (§23.3.14). With the clock gated
//! the window does not decode at all (`Unassigned`), as `stm32.octospi`'s
//! does. A **debug read is refused**: reaching the flash means clocking a
//! frame, which moves the part's command state machine.
//!
//! # Pins
//!
//! * `irq` — `(TEIE & TEF) | (TCIE & TCF) | (FTIE & FTF) | (SMIE & SMF) |
//!   (TOIE & TOF)` (§23.4, Table 201).
//! * `dma` — `FTF` while `CR.DMAEN` is set. On an H743 the QUADSPI is served
//!   by the MDMA, which is not modelled, so that board leaves it unwired.
//! * `enable`, `reset` — `RCC_AHB3ENR.QSPIEN` / `AHB3RSTR.QSPIRST`, with the
//!   rules of [`gate`].
//!
//! `no_std + alloc`, no `unsafe`, no dependencies.

use alloc::boxed::Box;
use alloc::string::{String, ToString};
use alloc::sync::Arc;
use alloc::vec::Vec;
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
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "stm32.quadspi";

/// The snapshot chunk version. Bump with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// How much address space the register block occupies. Table 202 ends at
/// `LPTR` (`0x30`); the rest of the slot reads as zero.
pub const REGISTER_BYTES: u64 = 0x400;

/// The memory-mapped aperture: "No more than 256 Mbytes can addressed even if
/// the flash memory capacity is larger" (RM0433 §23.3.7).
pub const WINDOW_BYTES: u64 = 256 * 1024 * 1024;

/// The FIFO, in bytes (§23.3.5).
#[doc(hidden)]
pub const FIFO_BYTES: usize = 32;

/// How many vacant bytes it takes to restart an indirect read (§23.3.5).
const REFILL_ROOM: usize = 4;

// -- offsets (Table 202) ----------------------------------------------------

#[doc(hidden)]
pub const CR: u64 = 0x00;
#[doc(hidden)]
pub const DCR: u64 = 0x04;
#[doc(hidden)]
pub const SR: u64 = 0x08;
#[doc(hidden)]
pub const FCR: u64 = 0x0c;
#[doc(hidden)]
pub const DLR: u64 = 0x10;
#[doc(hidden)]
pub const CCR: u64 = 0x14;
#[doc(hidden)]
pub const AR: u64 = 0x18;
#[doc(hidden)]
pub const ABR: u64 = 0x1c;
#[doc(hidden)]
pub const DR: u64 = 0x20;
#[doc(hidden)]
pub const PSMKR: u64 = 0x24;
#[doc(hidden)]
pub const PSMAR: u64 = 0x28;
#[doc(hidden)]
pub const PIR: u64 = 0x2c;
#[doc(hidden)]
pub const LPTR: u64 = 0x30;

// -- CR (§23.5.1) -----------------------------------------------------------

#[doc(hidden)]
pub const CR_EN: u32 = 1 << 0;
#[doc(hidden)]
pub const CR_ABORT: u32 = 1 << 1;
#[doc(hidden)]
pub const CR_DMAEN: u32 = 1 << 2;
#[doc(hidden)]
pub const CR_TCEN: u32 = 1 << 3;
#[doc(hidden)]
pub const CR_SSHIFT: u32 = 1 << 4;
#[doc(hidden)]
pub const CR_DFM: u32 = 1 << 6;
#[doc(hidden)]
pub const CR_FSEL: u32 = 1 << 7;
#[doc(hidden)]
pub const CR_FTHRES_SHIFT: u32 = 8;
const CR_FTHRES_MASK: u32 = 0x1f;
#[doc(hidden)]
pub const CR_TEIE: u32 = 1 << 16;
#[doc(hidden)]
pub const CR_TCIE: u32 = 1 << 17;
#[doc(hidden)]
pub const CR_FTIE: u32 = 1 << 18;
#[doc(hidden)]
pub const CR_SMIE: u32 = 1 << 19;
#[doc(hidden)]
pub const CR_TOIE: u32 = 1 << 20;
#[doc(hidden)]
pub const CR_APMS: u32 = 1 << 22;
#[doc(hidden)]
pub const CR_PMM: u32 = 1 << 23;
/// `PRESCALER[7:0]`, bits 31:24.
const CR_PRESCALER: u32 = 0xff << 24;
/// Every implemented `CR` bit; 21, 15:13 and 5 are reserved.
const CR_MASK: u32 = 0xffdf_1fdf;
/// The `CR` fields RM0433 lets software change only while `BUSY` = 0.
const CR_LOCKED: u32 = CR_PRESCALER | CR_PMM | CR_APMS | CR_FSEL | CR_DFM | CR_SSHIFT | CR_TCEN;

// -- DCR (§23.5.2) ----------------------------------------------------------

#[doc(hidden)]
pub const DCR_FSIZE_SHIFT: u32 = 16;
const DCR_FSIZE_MASK: u32 = 0x1f;
/// `FSIZE`, `CSHT[2:0]` and `CKMODE`.
const DCR_MASK: u32 = 0x001f_0701;

// -- SR / FCR (§23.5.3, §23.5.4) ---------------------------------------------

#[doc(hidden)]
pub const SR_TEF: u32 = 1 << 0;
#[doc(hidden)]
pub const SR_TCF: u32 = 1 << 1;
#[doc(hidden)]
pub const SR_FTF: u32 = 1 << 2;
#[doc(hidden)]
pub const SR_SMF: u32 = 1 << 3;
#[doc(hidden)]
pub const SR_TOF: u32 = 1 << 4;
#[doc(hidden)]
pub const SR_BUSY: u32 = 1 << 5;
#[doc(hidden)]
pub const SR_FLEVEL_SHIFT: u32 = 8;
/// The sticky flags, which `FCR` clears.
const SR_STICKY: u32 = SR_TEF | SR_TCF | SR_SMF | SR_TOF;

// -- CCR (§23.5.6) ----------------------------------------------------------

#[doc(hidden)]
pub const CCR_IMODE_SHIFT: u32 = 8;
#[doc(hidden)]
pub const CCR_ADMODE_SHIFT: u32 = 10;
#[doc(hidden)]
pub const CCR_ADSIZE_SHIFT: u32 = 12;
#[doc(hidden)]
pub const CCR_ABMODE_SHIFT: u32 = 14;
#[doc(hidden)]
pub const CCR_ABSIZE_SHIFT: u32 = 16;
#[doc(hidden)]
pub const CCR_DCYC_SHIFT: u32 = 18;
#[doc(hidden)]
pub const CCR_DMODE_SHIFT: u32 = 24;
#[doc(hidden)]
pub const CCR_FMODE_SHIFT: u32 = 26;
#[doc(hidden)]
pub const CCR_SIOO: u32 = 1 << 28;
#[doc(hidden)]
pub const CCR_FRCM: u32 = 1 << 29;
/// Every bit but the reserved bit 23.
const CCR_MASK: u32 = 0xff7f_ffff;

/// `FMODE` = indirect write.
#[doc(hidden)]
pub const FMODE_WRITE: u32 = 0;
/// `FMODE` = indirect read.
#[doc(hidden)]
pub const FMODE_READ: u32 = 1;
/// `FMODE` = automatic status polling.
#[doc(hidden)]
pub const FMODE_POLL: u32 = 2;
/// `FMODE` = memory-mapped.
#[doc(hidden)]
pub const FMODE_MAPPED: u32 = 3;

/// `PIR.INTERVAL` and `LPTR.TIMEOUT` are sixteen bits.
const HALF_MASK: u32 = 0xffff;

/// A data length of all ones: "undefined", to the end of the memory.
const DLR_UNDEFINED: u32 = u32::MAX;

/// A transfer that never ends: `DLR` all ones with `FSIZE = 31`.
const ENDLESS: u64 = u64::MAX;

/// What an idle line reads, and what the controller drives in a dummy phase
/// or a read.
const IDLE_BYTE: u8 = 0xff;

fn config(message: String) -> Error {
    Error::Config {
        at: CLASS_NAME.to_string(),
        message,
    }
}

// ---------------------------------------------------------------------------
// the command `CCR` describes
// ---------------------------------------------------------------------------

/// A two-bit `CCR` mode field: `00` no phase, then one, two or four lines.
const fn mode_lines(mode: u32) -> Option<Lines> {
    match mode & 3 {
        0 => None,
        1 => Some(Lines::SINGLE),
        2 => Some(Lines::DUAL),
        _ => Some(Lines::QUAD),
    }
}

/// `CCR` and `ABR`, decoded.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Command {
    /// `INSTRUCTION`, and the lines it goes out on.
    instruction: Option<(u8, Lines)>,
    /// How many address bytes, on how many lines.
    address: Option<(u8, Lines)>,
    /// `ABR`, how many of its bytes, on how many lines.
    alternate: Option<(u32, u8, Lines)>,
    /// The dummy phase in whole bytes on the wire: `DCYC` clocks at the data
    /// phase's width, rounded up.
    dummy_bytes: u64,
    /// The data phase's width, or none.
    data: Option<Lines>,
}

impl Command {
    fn decode(ccr: u32, abr: u32) -> Command {
        let field = |shift: u32| (ccr >> shift) & 3;
        let data = mode_lines(field(CCR_DMODE_SHIFT));
        // §23.3.3: "The operating mode of the dummy-cycles phase is determined
        // by DMODE", and DCYC counts clocks. `0Bh` is 8 clocks on one line,
        // one byte; `EBh`'s 4 clocks on four lines are two.
        let dummy_lines = data.unwrap_or(Lines::SINGLE);
        let dcyc = u64::from((ccr >> CCR_DCYC_SHIFT) & 0x1f);
        Command {
            instruction: mode_lines(field(CCR_IMODE_SHIFT)).map(|lines| (ccr as u8, lines)),
            address: mode_lines(field(CCR_ADMODE_SHIFT))
                .map(|lines| (field(CCR_ADSIZE_SHIFT) as u8 + 1, lines)),
            alternate: mode_lines(field(CCR_ABMODE_SHIFT))
                .map(|lines| (abr, field(CCR_ABSIZE_SHIFT) as u8 + 1, lines)),
            dummy_bytes: (dcyc * u64::from(dummy_lines.count())).div_ceil(8),
            data,
        }
    }

    fn data_lines(&self) -> Lines {
        self.data.unwrap_or(Lines::SINGLE)
    }
}

// ---------------------------------------------------------------------------
// state
// ---------------------------------------------------------------------------

/// What the block is doing, which is what `BUSY` reports.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
enum Op {
    #[default]
    Idle,
    /// An indirect read: the FIFO is filling or still holds data.
    Read,
    /// An indirect write, waiting for `DR`.
    Write,
    /// Automatic status polling that has not stopped.
    Poll,
    /// Memory-mapped, after the first access.
    Mapped,
    /// Free-running clock mode.
    FreeRun,
}

impl Op {
    const fn code(self) -> u8 {
        match self {
            Op::Idle => 0,
            Op::Read => 1,
            Op::Write => 2,
            Op::Poll => 3,
            Op::Mapped => 4,
            Op::FreeRun => 5,
        }
    }

    const fn from_code(code: u8) -> Option<Op> {
        Some(match code {
            0 => Op::Idle,
            1 => Op::Read,
            2 => Op::Write,
            3 => Op::Poll,
            4 => Op::Mapped,
            5 => Op::FreeRun,
            _ => return None,
        })
    }
}

/// Everything the guest can see or change.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
struct State {
    cr: u32,
    dcr: u32,
    /// The sticky flags only; the live ones are folded in by `status`.
    sr: u32,
    dlr: u32,
    ccr: u32,
    ar: u32,
    abr: u32,
    psmkr: u32,
    psmar: u32,
    pir: u32,
    lptr: u32,
    /// The FIFO, oldest byte first.
    fifo: [u8; FIFO_BYTES],
    /// How many of its bytes are valid: `FLEVEL`.
    level: usize,
    op: Op,
    /// Data bytes still to move over the bus, or [`ENDLESS`].
    remaining: u64,
    /// Whether this block is holding the chip select low. Snapshot state: a
    /// machine saved mid-transfer has a frame open on the part.
    cs: bool,
    /// Whether the instruction has gone out since the last `CCR` write, for
    /// `SIOO` (§23.3.13).
    sent_instruction: bool,
    /// The last status bytes polled, which `DR` returns in polling mode.
    status_bytes: u32,
    /// `FTF` in polling mode: set by each completed poll, cleared by a `DR`
    /// read (§23.5.3).
    fresh: bool,
}

impl State {
    const fn fmode(&self) -> u32 {
        (self.ccr >> CCR_FMODE_SHIFT) & 3
    }

    const fn enabled(&self) -> bool {
        self.cr & CR_EN != 0
    }

    const fn busy(&self) -> bool {
        !matches!(self.op, Op::Idle)
    }

    /// `2^(FSIZE + 1)` bytes (§23.5.2).
    const fn flash_bytes(&self) -> u64 {
        1u64 << (((self.dcr >> DCR_FSIZE_SHIFT) & DCR_FSIZE_MASK) + 1)
    }

    /// `FTHRES + 1`, in bytes.
    const fn threshold(&self) -> usize {
        (((self.cr >> CR_FTHRES_SHIFT) & CR_FTHRES_MASK) + 1) as usize
    }

    fn command(&self) -> Command {
        Command::decode(self.ccr, self.abr)
    }

    /// `FTF`, per mode (§23.3.5, §23.3.6, §23.5.3).
    fn ftf(&self) -> bool {
        match self.fmode() {
            FMODE_READ => {
                self.level >= self.threshold()
                    || (self.level > 0 && self.op == Op::Read && !self.cs)
            }
            FMODE_WRITE => self.enabled() && FIFO_BYTES - self.level >= self.threshold(),
            FMODE_POLL => self.fresh,
            _ => false,
        }
    }

    /// `SR`, with the live fields folded in.
    fn status(&self) -> u32 {
        let mut sr = self.sr & SR_STICKY;
        if self.busy() {
            sr |= SR_BUSY;
        }
        if self.ftf() {
            sr |= SR_FTF;
        }
        // "In memory-mapped mode and in automatic status-polling mode,
        // FLEVEL is zero."
        if matches!(self.fmode(), FMODE_READ | FMODE_WRITE) {
            sr |= (self.level as u32) << SR_FLEVEL_SHIFT;
        }
        sr
    }

    fn irq(&self) -> bool {
        let sr = self.status();
        let cr = self.cr;
        (cr & CR_TEIE != 0 && sr & SR_TEF != 0)
            || (cr & CR_TCIE != 0 && sr & SR_TCF != 0)
            || (cr & CR_FTIE != 0 && sr & SR_FTF != 0)
            || (cr & CR_SMIE != 0 && sr & SR_SMF != 0)
            || (cr & CR_TOIE != 0 && sr & SR_TOF != 0)
    }

    fn dma(&self) -> bool {
        self.cr & CR_DMAEN != 0 && self.ftf()
    }

    /// Pop up to `n` bytes off the FIFO.
    fn pop(&mut self, n: usize) -> Vec<u8> {
        let n = n.min(self.level);
        let out = self.fifo[..n].to_vec();
        self.fifo.copy_within(n..self.level, 0);
        self.level -= n;
        out
    }

    /// Push as many of `bytes` as fit.
    fn push(&mut self, bytes: &[u8]) {
        for &byte in bytes {
            if self.level == FIFO_BYTES {
                break;
            }
            self.fifo[self.level] = byte;
            self.level += 1;
        }
    }

    /// End whatever is going on: the FIFO is flushed and `BUSY` falls. Returns
    /// whether the chip select has to be released.
    fn stop(&mut self) -> bool {
        let was = self.cs;
        self.op = Op::Idle;
        self.level = 0;
        self.remaining = 0;
        self.cs = false;
        self.fresh = false;
        was
    }
}

// ---------------------------------------------------------------------------
// the device
// ---------------------------------------------------------------------------

/// An STM32H7 QUADSPI memory interface.
#[derive(Debug)]
pub struct Quadspi {
    shared: Arc<Shared>,
    regs: RegionRef,
    window: RegionRef,
}

struct Shared {
    state: Mutex<State>,
    bus: Option<Arc<SpiBus>>,
    cs: ChipSelect,
    window: u64,
    irq: Mutex<Option<WireSource>>,
    dma: Mutex<Option<WireSource>>,
    irq_level: AtomicBool,
    dma_level: AtomicBool,
    /// `RCC_AHB3ENR.QSPIEN` and `RCC_AHB3RSTR.QSPIRST`.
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

/// The outward half of a register write, performed with the lock released.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum After {
    Nothing,
    /// Release the chip select.
    Release,
    /// Clock a command with no data phase.
    HeaderOnly {
        cmd: Command,
        address: u32,
    },
    /// Open an indirect read and fill the FIFO.
    Read {
        cmd: Command,
        address: u32,
    },
    /// Open an indirect write and drain the FIFO.
    Write {
        cmd: Command,
        address: u32,
    },
    /// Run one status poll.
    Poll {
        cmd: Command,
        address: u32,
    },
}

impl Shared {
    /// Re-drive both outputs from the state.
    fn publish(&self) {
        let (irq, dma) = {
            let state = self.state.lock();
            (state.irq(), state.dma())
        };
        self.irq_level.store(irq, Ordering::Relaxed);
        self.dma_level.store(dma, Ordering::Relaxed);
        if let Some(port) = self.irq.lock().clone() {
            port.set(Level::from_bool(irq));
        }
        if let Some(port) = self.dma.lock().clone() {
            port.set(Level::from_bool(dma));
        }
    }

    fn byte(&self, out: u8, lines: Lines) -> u8 {
        self.bus.as_ref().map_or(IDLE_BYTE, |bus| {
            bus.transfer_wide(u32::from(out), lines) as u8
        })
    }

    fn release(&self) {
        if let Some(bus) = &self.bus {
            bus.select(None);
        }
    }

    /// Assert the chip select and clock everything before the data phase.
    /// Called with no lock of ours held: it reaches another device.
    fn header(&self, cmd: &Command, address: u32) {
        let skip = {
            let mut state = self.state.lock();
            let skip = state.ccr & CCR_SIOO != 0 && state.sent_instruction;
            state.sent_instruction = true;
            skip
        };
        if let Some(bus) = &self.bus {
            bus.select(Some(self.cs));
        }
        if let Some((op, lines)) = cmd.instruction
            && !skip
        {
            self.byte(op, lines);
        }
        if let Some((bytes, lines)) = cmd.address {
            for i in (0..bytes).rev() {
                self.byte((address >> (8 * u32::from(i))) as u8, lines);
            }
        }
        if let Some((value, bytes, lines)) = cmd.alternate {
            for i in (0..bytes).rev() {
                self.byte((value >> (8 * u32::from(i))) as u8, lines);
            }
        }
        let lines = cmd.data_lines();
        for _ in 0..cmd.dummy_bytes {
            self.byte(IDLE_BYTE, lines);
        }
    }

    /// Read from the memory into the FIFO while it has room (§23.3.5's
    /// four-vacant-bytes rule), and close the frame after the last byte.
    fn refill(&self) {
        let lines = self.state.lock().command().data_lines();
        loop {
            let want = {
                let state = self.state.lock();
                if state.op != Op::Read || !state.cs || state.remaining == 0 {
                    return;
                }
                let room = FIFO_BYTES - state.level;
                if room < REFILL_ROOM && state.level != 0 {
                    return;
                }
                if state.remaining == ENDLESS {
                    room
                } else {
                    room.min(usize::try_from(state.remaining).unwrap_or(room))
                }
            };
            let got: Vec<u8> = (0..want).map(|_| self.byte(IDLE_BYTE, lines)).collect();
            let close = {
                let mut state = self.state.lock();
                state.push(&got);
                if state.remaining != ENDLESS {
                    state.remaining -= got.len() as u64;
                }
                if state.remaining == 0 {
                    state.cs = false;
                    state.sr |= SR_TCF;
                    if state.level == 0 {
                        state.op = Op::Idle;
                    }
                    true
                } else {
                    false
                }
            };
            if close {
                self.release();
                return;
            }
        }
    }

    /// Send what the FIFO holds to the memory, and close the frame once
    /// `DLR + 1` bytes have gone.
    fn drain(&self) {
        let (bytes, lines) = {
            let mut state = self.state.lock();
            if state.op != Op::Write || !state.cs {
                return;
            }
            let n = if state.remaining == ENDLESS {
                state.level
            } else {
                state
                    .level
                    .min(usize::try_from(state.remaining).unwrap_or(state.level))
            };
            (state.pop(n), state.command().data_lines())
        };
        for &byte in &bytes {
            self.byte(byte, lines);
        }
        let close = {
            let mut state = self.state.lock();
            if state.remaining != ENDLESS {
                state.remaining -= bytes.len() as u64;
            }
            if state.remaining == 0 {
                // "the extra bytes are flushed from the FIFO at the end of the
                // write operation (when TCF is set)".
                state.stop();
                state.sr |= SR_TCF;
                true
            } else {
                false
            }
        };
        if close {
            self.release();
        }
    }

    /// One automatic status poll (§23.3.6).
    fn poll(&self, cmd: &Command, address: u32) {
        let count = ((self.state.lock().dlr & 3) + 1) as usize;
        self.header(cmd, address);
        let lines = cmd.data_lines();
        let mut got = 0u32;
        for i in 0..count {
            got |= u32::from(self.byte(IDLE_BYTE, lines)) << (8 * i);
        }
        self.release();
        let mut state = self.state.lock();
        if state.op != Op::Poll {
            // An abort or a disable got in first.
            return;
        }
        state.status_bytes = got;
        state.fresh = true;
        let (mask, want) = (state.psmkr, state.psmar);
        let matched = if state.cr & CR_PMM != 0 {
            // OR mode: any unmasked bit that matches.
            !(got ^ want) & mask != 0
        } else {
            (got ^ want) & mask == 0
        };
        if matched {
            state.sr |= SR_SMF;
            if state.cr & CR_APMS != 0 {
                state.op = Op::Idle;
            }
        }
    }

    fn settle(&self, after: After) {
        match after {
            After::Nothing => {}
            After::Release => self.release(),
            After::HeaderOnly { cmd, address } => {
                self.header(&cmd, address);
                self.release();
                self.state.lock().sr |= SR_TCF;
            }
            After::Read { cmd, address } => {
                self.header(&cmd, address);
                self.refill();
            }
            After::Write { cmd, address } => {
                self.header(&cmd, address);
                self.drain();
            }
            After::Poll { cmd, address } => self.poll(&cmd, address),
        }
    }

    /// A command has all it needs: work out whether and how it starts.
    /// `with_data` is set when the trigger is a `DR` write.
    fn trigger(state: &mut State, with_data: bool) -> After {
        if !state.enabled() || state.busy() || state.ccr & CCR_FRCM != 0 {
            return After::Nothing;
        }
        let cmd = state.command();
        let address = if cmd.address.is_some() { state.ar } else { 0 };
        let size = state.flash_bytes();
        if cmd.address.is_some() && u64::from(address) >= size {
            // §23.3.14: a wrong address in `AR`.
            state.sr |= SR_TEF;
            return After::Nothing;
        }
        let fmode = state.fmode();
        if fmode == FMODE_POLL {
            state.op = Op::Poll;
            state.fresh = false;
            return After::Poll { cmd, address };
        }
        if cmd.data.is_none() {
            // `06h`, `20h`: complete once the header is out.
            return After::HeaderOnly { cmd, address };
        }
        let length = if state.dlr == DLR_UNDEFINED {
            if size == 1 << 32 {
                ENDLESS
            } else {
                size - u64::from(address)
            }
        } else {
            let length = u64::from(state.dlr) + 1;
            if u64::from(address) + length > size {
                // "if the address plus the data length exceeds the flash
                // memory size, TEF is set as soon as the access is
                // triggered."
                state.sr |= SR_TEF;
                return After::Nothing;
            }
            length
        };
        state.remaining = length;
        state.cs = true;
        if fmode == FMODE_READ {
            state.op = Op::Read;
            state.level = 0;
            After::Read { cmd, address }
        } else {
            debug_assert!(with_data, "a write with data starts on DR");
            state.op = Op::Write;
            After::Write { cmd, address }
        }
    }
}

impl Gated for Shared {
    fn clock_gate(&self) -> &ClockGate {
        &self.gate
    }

    fn gate_reset(&self) {
        let was_open = {
            let mut state = self.state.lock();
            let open = state.cs;
            *state = State::default();
            open
        };
        if was_open {
            self.release();
        }
        self.publish();
    }
}

impl Quadspi {
    /// Validate `props` and build the peripheral.
    ///
    /// Properties, as `stm32.octospi`'s:
    ///
    /// * `link` — required; `"transactional"` is the only value it can take.
    /// * `bus` — the named [`SpiBus`] flash 1 sits on. Required.
    /// * `cs` — which chip select it answers on (default 0).
    /// * `window` — how much address space the `mem` aperture decodes, a power
    ///   of two up to the architectural 256 MiB (the default).
    ///
    /// # Errors
    ///
    /// [`Error::Property`] for an unknown or missing property,
    /// [`Error::Config`] for an unusable `link`, a `cs` out of range, or a
    /// `window` that is not a power of two of at most 256 MiB.
    pub fn new(props: &Props) -> Result<Quadspi> {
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
                "QUADSPI can only be modelled `transactional`: a memory-mapped access happens \
                 inside a guest load, and a `wired` link would have to pace edges through the \
                 scheduler while the CPU is mid-access",
            )));
        }
        if !window.is_power_of_two() || window > WINDOW_BYTES {
            return Err(config(alloc::format!(
                "`window` is {window:#x}; the aperture is a power of two of at most \
                 {WINDOW_BYTES:#x} (RM0433 §23.3.7's 256 MiB)"
            )));
        }
        let bus = buses::attach(props, &bus_name)?;
        Ok(Quadspi::with_bus(Some(bus), ChipSelect(cs as u8), window))
    }

    /// A peripheral on a bus the caller already holds.
    #[must_use]
    pub fn with_bus(bus: Option<Arc<SpiBus>>, cs: ChipSelect, window: u64) -> Quadspi {
        let shared = Arc::new(Shared {
            state: Mutex::with_rank(LockRank::DEVICE, State::default()),
            bus,
            cs,
            window,
            irq: Mutex::with_rank(LockRank::WIRE, None),
            dma: Mutex::with_rank(LockRank::WIRE, None),
            irq_level: AtomicBool::new(false),
            dma_level: AtomicBool::new(false),
            gate: ClockGate::new(),
        });
        let regs: RegionRef = Arc::new(Region::io(
            "quadspi",
            REGISTER_BYTES,
            Arc::new(RegisterBlock {
                shared: Arc::clone(&shared),
            }) as Arc<dyn MemOps>,
        ));
        let window_region: RegionRef = Arc::new(Region::io(
            "quadspi-mem",
            window,
            Arc::new(MappedWindow {
                shared: Arc::clone(&shared),
            }) as Arc<dyn MemOps>,
        ));
        Quadspi {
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

    /// `SR`, as a debugger would read it.
    #[must_use]
    pub fn status(&self) -> u32 {
        self.shared.state.lock().status()
    }

    /// Whether the chip select is held low.
    #[must_use]
    pub fn selecting(&self) -> bool {
        self.shared.state.lock().cs
    }

    /// Whether the interrupt output is asserted.
    #[must_use]
    pub fn irq_asserted(&self) -> bool {
        self.shared.irq_level.load(Ordering::Relaxed)
    }

    /// Whether the DMA request output is asserted.
    #[must_use]
    pub fn dma_requesting(&self) -> bool {
        self.shared.dma_level.load(Ordering::Relaxed)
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

impl RegisterBlock {
    fn read_register(state: &State, offset: u64) -> u32 {
        match offset {
            CR => state.cr,
            DCR => state.dcr,
            SR => state.status(),
            DLR => state.dlr,
            CCR => state.ccr,
            AR => state.ar,
            ABR => state.abr,
            PSMKR => state.psmkr,
            PSMAR => state.psmar,
            PIR => state.pir,
            LPTR => state.lptr,
            _ => 0,
        }
    }

    fn write_register(&self, offset: u64, value: u32) -> After {
        let mut state = self.shared.state.lock();
        let busy = state.busy();
        match offset {
            CR => {
                let keep = if busy { CR_LOCKED } else { 0 };
                let was_enabled = state.enabled();
                state.cr = ((value & CR_MASK & !keep) | (state.cr & keep)) & !CR_ABORT;
                if value & CR_ABORT != 0 {
                    // §23.3.15: the abort ends any operation and flushes the
                    // FIFO; TCF is "set … in any mode when the transfer is
                    // aborted".
                    let release = state.stop();
                    state.sr |= SR_TCF;
                    return if release {
                        After::Release
                    } else {
                        After::Nothing
                    };
                }
                if was_enabled && !state.enabled() && state.stop() {
                    return After::Release;
                }
                After::Nothing
            }
            DCR if !busy => {
                state.dcr = value & DCR_MASK;
                After::Nothing
            }
            FCR => {
                state.sr &= !(value & SR_STICKY);
                After::Nothing
            }
            DLR if !busy => {
                // §23.5.5: "DL[0] is stuck at 1 in dual-flash mode".
                state.dlr = if state.cr & CR_DFM != 0 {
                    value | 1
                } else {
                    value
                };
                After::Nothing
            }
            CCR if !busy => {
                state.ccr = value & CCR_MASK;
                state.sent_instruction = false;
                if state.ccr & CCR_FRCM != 0 {
                    // §23.3.8: BUSY, NCS high, until ABORT.
                    if state.enabled() {
                        state.op = Op::FreeRun;
                    }
                    return After::Nothing;
                }
                let cmd = state.command();
                let fmode = state.fmode();
                let starts = cmd.address.is_none()
                    && match fmode {
                        FMODE_READ | FMODE_POLL => true,
                        FMODE_WRITE => cmd.data.is_none(),
                        _ => false,
                    };
                if starts {
                    Shared::trigger(&mut state, false)
                } else {
                    After::Nothing
                }
            }
            AR if !busy && state.fmode() != FMODE_MAPPED => {
                state.ar = if state.cr & CR_DFM != 0 {
                    value & !1
                } else {
                    value
                };
                let cmd = state.command();
                let starts =
                    cmd.address.is_some() && (state.fmode() != FMODE_WRITE || cmd.data.is_none());
                if starts {
                    Shared::trigger(&mut state, false)
                } else {
                    After::Nothing
                }
            }
            ABR if !busy => {
                state.abr = value;
                After::Nothing
            }
            PSMKR if !busy => {
                state.psmkr = value;
                After::Nothing
            }
            PSMAR if !busy => {
                state.psmar = value;
                After::Nothing
            }
            PIR if !busy => {
                state.pir = value & HALF_MASK;
                After::Nothing
            }
            LPTR if !busy => {
                state.lptr = value & HALF_MASK;
                After::Nothing
            }
            _ => After::Nothing,
        }
    }

    /// `DR` read: pop the FIFO in indirect read, the last status in polling.
    fn read_data(&self, dst: &mut [u8], debug: bool) {
        dst.fill(0);
        let bytes = {
            let mut state = self.shared.state.lock();
            match state.fmode() {
                FMODE_POLL => {
                    let word = state.status_bytes.to_le_bytes();
                    if !debug {
                        state.fresh = false;
                    }
                    word[..dst.len()].to_vec()
                }
                FMODE_READ if debug => state.fifo[..dst.len().min(state.level)].to_vec(),
                FMODE_READ => {
                    let out = state.pop(dst.len());
                    if state.level == 0 && state.op == Op::Read && !state.cs {
                        state.op = Op::Idle;
                    }
                    out
                }
                _ => Vec::new(),
            }
        };
        dst[..bytes.len()].copy_from_slice(&bytes);
        if !debug {
            self.shared.refill();
        }
    }

    /// `DR` write: push into the FIFO; the first push of an indirect write
    /// with a data phase is what starts it.
    fn write_data(&self, src: &[u8]) {
        let after = {
            let mut state = self.shared.state.lock();
            if state.fmode() != FMODE_WRITE || !state.enabled() {
                return;
            }
            let after = if state.op == Op::Idle && state.command().data.is_some() {
                Shared::trigger(&mut state, true)
            } else {
                After::Nothing
            };
            if state.op == Op::Write {
                state.push(src);
            }
            after
        };
        match after {
            After::Write { cmd, address } => {
                self.shared.header(&cmd, address);
                self.shared.drain();
            }
            _ => self.shared.drain(),
        }
    }
}

impl MemOps for RegisterBlock {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        if !matches!(dst.len(), 1 | 2 | 4) {
            return Err(BusError::BadAccess);
        }
        let register = offset & !3;
        let within = (offset - register) as usize;
        if within + dst.len() > 4 {
            return Err(BusError::BadAccess);
        }
        if !self.shared.gate.live() {
            dst.fill(0);
            return Ok(());
        }
        if register == DR {
            // §23.5.9: narrow accesses are to the bottom of the register.
            if within != 0 {
                return Err(BusError::BadAccess);
            }
            self.read_data(dst, attrs.debug);
            if !attrs.debug {
                self.shared.publish();
            }
            return Ok(());
        }
        if register == SR && !attrs.debug {
            // The polls the part would have made while the guest was away.
            let poll = {
                let state = self.shared.state.lock();
                (state.op == Op::Poll).then(|| (state.command(), state.ar))
            };
            if let Some((cmd, ar)) = poll {
                let address = if cmd.address.is_some() { ar } else { 0 };
                self.shared.poll(&cmd, address);
                self.shared.publish();
            }
        }
        let value = Self::read_register(&self.shared.state.lock(), register);
        let bytes = value.to_le_bytes();
        dst.copy_from_slice(&bytes[within..within + dst.len()]);
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if !matches!(src.len(), 1 | 2 | 4) {
            return Err(BusError::BadAccess);
        }
        let register = offset & !3;
        let within = (offset - register) as usize;
        if within + src.len() > 4 {
            return Err(BusError::BadAccess);
        }
        if attrs.debug {
            // A debug write would start a command or push into a flash.
            return Err(BusError::BadAccess);
        }
        if !self.shared.gate.live() {
            return Ok(());
        }
        if register == DR {
            if within != 0 {
                return Err(BusError::BadAccess);
            }
            self.write_data(src);
            self.shared.publish();
            return Ok(());
        }
        let old = Self::read_register(&self.shared.state.lock(), register);
        let mut bytes = old.to_le_bytes();
        bytes[within..within + src.len()].copy_from_slice(src);
        let after = self.write_register(register, u32::from_le_bytes(bytes));
        self.shared.settle(after);
        self.shared.publish();
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::ANY
            .with_widths(Width::U8, Width::U32)
            .with_endian(Endian::Little)
    }
}

// ---------------------------------------------------------------------------
// the memory-mapped window
// ---------------------------------------------------------------------------

struct MappedWindow {
    shared: Arc<Shared>,
}

impl fmt::Debug for MappedWindow {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("MappedWindow").finish_non_exhaustive()
    }
}

impl MemOps for MappedWindow {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        if !self.shared.gate.live() {
            return Err(BusError::Unassigned);
        }
        if attrs.debug {
            // Reaching the flash means clocking a frame; see the module docs.
            return Err(BusError::BadAccess);
        }
        let cmd = {
            let state = self.shared.state.lock();
            let limit = state.flash_bytes().min(self.shared.window);
            if !state.enabled()
                || state.fmode() != FMODE_MAPPED
                || state.ccr & CCR_FRCM != 0
                || offset.saturating_add(dst.len() as u64) > limit
            {
                // §23.3.14: out of range, disabled, or not memory-mapped —
                // all a bus error to the master.
                return Err(BusError::BadAccess);
            }
            state.command()
        };
        let address = offset as u32;
        self.shared.header(&cmd, address);
        let lines = cmd.data_lines();
        if cmd.data.is_some() {
            for byte in dst.iter_mut() {
                *byte = self.shared.byte(IDLE_BYTE, lines);
            }
        } else {
            dst.fill(0);
        }
        self.shared.release();
        let mut state = self.shared.state.lock();
        if state.enabled() {
            // "BUSY goes high as soon as the first memory-mapped access
            // occurs" (§23.3.7).
            state.op = Op::Mapped;
        }
        Ok(())
    }

    fn write(&self, _offset: u64, _src: &[u8], attrs: MemAttrs) -> MemResult {
        if !self.shared.gate.live() && !attrs.debug {
            return Err(BusError::Unassigned);
        }
        // The QUADSPI's memory-mapped mode reads; a store is a bus error.
        Err(BusError::BadAccess)
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::ANY
            .with_widths(Width::U8, Width::U64)
            .with_endian(Endian::Little)
    }
}

// ---------------------------------------------------------------------------
// Device
// ---------------------------------------------------------------------------

impl Device for Quadspi {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // Nothing outward: `map` statements place both regions.
        Ok(())
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        gate::sink(&self.shared, port, sources)
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        match port {
            "irq" => *self.shared.irq.lock() = Some(source),
            "dma" => *self.shared.dma.lock() = Some(source),
            _ => {
                return Err(Error::Config {
                    at: String::from(port),
                    message: String::from("a QUADSPI drives only `irq` and `dma`"),
                });
            }
        }
        self.shared.publish();
        Ok(())
    }

    fn announce(&self, _port: &str) {
        self.shared.publish();
    }

    fn reset(&self, _kind: ResetKind) {
        self.shared.gate_reset();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let state = *self.shared.state.lock();
        for value in [
            state.cr,
            state.dcr,
            state.sr,
            state.dlr,
            state.ccr,
            state.ar,
            state.abr,
            state.psmkr,
            state.psmar,
            state.pir,
            state.lptr,
            state.status_bytes,
        ] {
            w.write_u32(value)?;
        }
        w.write_bytes(&state.fifo[..state.level])?;
        w.write_u8(state.op.code())?;
        w.write_u64(state.remaining)?;
        w.write_bool(state.cs)?;
        w.write_bool(state.sent_instruction)?;
        w.write_bool(state.fresh)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut v = [0u32; 12];
        for value in &mut v {
            *value = r.read_u32()?;
        }
        let held = r.read_bytes()?;
        let level = held.len();
        if level > FIFO_BYTES {
            return Err(Error::State(alloc::format!(
                "QUADSPI snapshot holds {level} FIFO bytes; the FIFO has {FIFO_BYTES}"
            )));
        }
        let mut fifo = [0u8; FIFO_BYTES];
        fifo[..level].copy_from_slice(held);
        let code = r.read_u8()?;
        let op = Op::from_code(code)
            .ok_or_else(|| Error::State(alloc::format!("QUADSPI snapshot has operation {code}")))?;
        let remaining = r.read_u64()?;
        let cs = r.read_bool()?;
        let sent_instruction = r.read_bool()?;
        let fresh = r.read_bool()?;
        let state = State {
            cr: v[0] & CR_MASK,
            dcr: v[1] & DCR_MASK,
            sr: v[2] & SR_STICKY,
            dlr: v[3],
            ccr: v[4] & CCR_MASK,
            ar: v[5],
            abr: v[6],
            psmkr: v[7],
            psmar: v[8],
            pir: v[9] & HALF_MASK,
            lptr: v[10] & HALF_MASK,
            status_bytes: v[11],
            fifo,
            level,
            op,
            // Only an open read or write is still moving bytes.
            remaining: if cs { remaining } else { 0 },
            cs: cs && matches!(op, Op::Read | Op::Write),
            sent_instruction,
            fresh,
        };
        let was_open = {
            let mut slot = self.shared.state.lock();
            let was = slot.cs;
            *slot = state;
            was
        };
        if was_open && !state.cs {
            self.shared.release();
        }
        if state.cs
            && let Some(bus) = &self.shared.bus
        {
            // Put back the select silently, as `stm32.octospi` does: a falling
            // edge here would start a new frame over the open one.
            bus.restore_select(Some(self.shared.cs));
        }
        self.shared.publish();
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

impl Instance for Quadspi {}

/// The `stm32.quadspi` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "STM32H7 QUADSPI (RM0433 §23): indirect read and write through its 32-byte FIFO, \
              automatic status polling, and a memory-mapped window a CPU can execute out of",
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
    construct: |props| Ok(Box::new(Quadspi::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Quadspi::new(props)?)))
}

/// What the validator should know about `stm32.quadspi`.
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
        .port("irq", PortDir::Out)
        .port("dma", PortDir::Out)
        .region("")
        .region("regs")
        .region("mem")
        .region("flash");
    // `RCC_AHB3ENR.QSPIEN` and `RCC_AHB3RSTR.QSPIRST`.
    gate::ports(schema)
}

#[cfg(test)]
mod tests;
