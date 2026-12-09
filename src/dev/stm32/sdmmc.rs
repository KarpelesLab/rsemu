//! The STM32H7 **SDMMC** host controller.
//!
//! # Which family, and why this one
//!
//! **The H7's SDMMC, from ST's RM0433 (`STM32H742/743/753/750`), §55.** Not the
//! F4's SDIO, which is a different peripheral wearing a similar register map,
//! and the difference is not cosmetic:
//!
//! * The H7's SDMMC has an **internal DMA** — `IDMACTRLR`, `IDMABSIZER`,
//!   `IDMABASE0R`, `IDMABASE1R` — so the controller is a bus master in its own
//!   right and moves a block into guest memory by itself. The F4's SDIO has
//!   none; it raises a request line and an external DMA2 stream does the work.
//!   Nothing in this tree models a DMA2 yet, so an F4 model would be the FIFO
//!   path and a dangling request, and "SDMMC transfers are usually DMA-driven"
//!   would be a sentence in a comment rather than a code path under test.
//! * `SDMMC_CMDR` gained `CMDTRANS` and `CMDSTOP`: on the H7 the command state
//!   machine starts and stops the *data* state machine, where on the F4
//!   software sets `DCTRL.DTEN` itself. Both are accepted here, because a
//!   driver may still set `DTEN` directly.
//! * `WAITRESP = 10b` means "short response, no CRC check" on the H7 (it is
//!   what `R3` and `R4` use). On the F4 it means "no response". A driver
//!   written for one will be told the wrong thing by the other, which is
//!   exactly why this file names its family.
//! * The FIFO is **sixteen** words deep here, thirty-two on the F4, and the
//!   status register's bits 12 to 21 are laid out differently.
//!
//! Everything below is the H7 layout. An F4 SDIO is a sibling file when
//! somebody has a DMA2 to hang off it, not a property of this one.
//!
//! # What it talks to
//!
//! [`crate::dev::sd::SdCard`], through the four calls that model's
//! documentation argues for. **There is not one SD command index anywhere in
//! this file**, which is the check on whether the split is in the right place:
//! a controller forwards an index and an argument and reacts to the *shape* of
//! what comes back, and the moment it needs to know that seventeen means "read
//! a block", the card model is missing something.
//!
//! # The interrupt
//!
//! **One output pin called `irq`, and no interrupt number anywhere in this
//! file.** A Cortex-M's NVIC is inside the core, so there is no
//! interrupt-controller object to sit between a peripheral and the CPU: a board
//! wires the peripheral's pin straight to the core's, and the core publishes
//! `irq0` … `irq239` for external interrupt *n* at exception *n + 16*.
//!
//! ```text
//!   wire sdmmc1.irq -> cpu.irq49
//! ```
//!
//! Forty-nine is the SDMMC1 global interrupt's vector position on an H7, and it
//! is a fact about the *part* rather than about this peripheral — the same
//! block wired into a different device would be a different number. So it
//! belongs in the `.machine` file where the part is chosen, and this device
//! neither knows it nor has a property for it.
//!
//! The line is a **level**: it is `STA & MASK` reduced to "any bit set", driven
//! after every register access. A driver clears it by clearing the flag through
//! `ICR` or by masking it in `MASKR`, which is what the silicon requires and
//! what makes a handler that forgets both loop forever, as it would on hardware.
//!
//! # The clock gate
//!
//! Two *inputs* arrive from the reset and clock controller: `enable`, which is
//! `SDMMC1EN` in the H7's `RCC_AHB3ENR`, and `reset`, which is `SDMMC1RST` in
//! `RCC_AHB3RSTR` at the same position (RM0433 §8.7, the `AHBxENR`/`AHBxRSTR`
//! map; SDMMC1 sits in the D1 domain alongside the FMC and the QUADSPI). Which
//! bit of it is a fact about the *part*, exactly as the vector number above is,
//! so it belongs in the board file and is written `n` here:
//!
//! ```text
//!   wire rcc.ahb3en{n}  -> sdmmc1.enable
//!   wire rcc.ahb3rst{n} -> sdmmc1.reset
//! ```
//!
//! A board draws them or it does not; an **undrawn `enable` leaves the
//! controller clocked**, so no machine file written before the gate changes
//! behaviour. [`gate`] has the rules and what a gated block does.
//! What it means here is that a gated controller sends no command, moves no
//! FIFO word and masters no IDMA burst — all three happen inside a register
//! write, and a write to a block without a clock is not effective.
//!
//! # Time
//!
//! **A polled card-to-host transfer is paced by `SDMMC_CK`.** The board gives
//! the block its kernel clock, `SDMMC_KER_CK`, as `clock`, and must: the
//! block is lazily advanced, so a machine file without one does not build.
//! Everything else below is zero time, as it always was.
//!
//! RM0433 §55.5.3 (RM0432 §54.5.3, RM0456 §31.5.3) has the DPSM move data
//! off DAT into the FIFO at the card clock, and `DCNTR` (§55.10.10) count
//! down as it does, `DATAEND` setting when it reaches zero; `DBCKEND` sets
//! once a block's CRC has been checked (§55.10.11). So on a clocked block a
//! card-to-host transfer started without `IDMAEN` lands each word in the FIFO
//! `32 / width` bit periods after the one before it (half that with
//! `CLKCR.DDR`), a start bit ahead of each block's first; a bit period is
//! `2 × CLKDIV` ticks of the kernel clock, or one with `CLKDIV = 0`
//! (§55.10.2). `DCNTR` follows the words as they land. The last block's CRC16 and end
//! bit cross seventeen bit periods after its last word, and `DATAEND` then
//! sets once the FIFO is empty: RM0432 Table 400 (the same table is in
//! RM0433 and RM0456) has it "set at the end of the complete data transfer
//! when the CRC is OK and all data has been read (DATACOUNT = 0 and FIFO is
//! empty)", and `DBCKEND` on a receive only ahead of a read wait, which is
//! not modelled. ST's L4+ HAL reads the SCR (`ACMD51`) and the SD status
//! (`ACMD13`) with a loop that stops at `DATAEND`/`DBCKEND` and reads the
//! FIFO while it is not empty; it sees the words first, as on the part. A
//! read of an empty receive FIFO while a word is still crossing DAT is handed
//! that word (`Shared::read_fifo` has why). A full FIFO holds the card's clock
//! (what `CLKCR.HWFC_EN` does), so `RXOVERR` stays unreachable.
//!
//! The paced path is [lazily advanced](crate::core::sched): an access catches
//! the block up first, and an event is published for the next word or CRC only
//! while an interrupt is enabled in `MASKR`. Not modelled: the card's access
//! time ahead of its first block (`NAC`), `PWRSAV`, `NEGEDGE`.
//!
//! The rest is **deliberately zero**, and the argument for it follows.
//!
//! * A command completes inside the bus cycle that writes `CMDR`: the response
//!   registers are already loaded and `STA.CMDREND` already set by the time the
//!   write returns. A driver polling `STA` sees it on its first read; a driver
//!   using the interrupt takes it at the next instruction boundary, because the
//!   `irq` output is driven from inside the write.
//! * A **DMA** transfer completes inside the write that starts it. All of
//!   `DLEN` bytes are in guest memory, `DCNTR` is zero and `DATAEND` is set
//!   before the guest's store instruction retires.
//! * A **FIFO** transfer on a block with no `clock`, and every host-to-card
//!   FIFO transfer, is paced by the guest instead, which is the honest
//!   thing to do and not a compromise. The card streams into the sixteen-word
//!   FIFO as the guest drains it, so the FIFO's occupancy — and therefore
//!   `RXFIFOHF`, `RXFIFOF`, `RXFIFOE` and `TXFIFOE` — is always the real depth
//!   of a real FIFO, never a pretend-infinite buffer. `DCNTR` counts the bytes
//!   the card has not yet handed over, exactly as the silicon's does.
//!
//! Two flags are consequently **unreachable**, and that is a claim rather than
//! an omission: `RXOVERR` cannot happen because the card never runs ahead of
//! the reader, and `TXUNDERR` cannot happen because the writer never runs ahead
//! of the card. On real silicon both are the driver being too slow, which is a
//! property of the wall clock and not of the guest. `DTIMER` is likewise
//! decoded and stored but never expires: `DTIMEOUT` is raised when the *card*
//! has nothing to say, which is the case that actually matters.
//!
//! The internal DMA stays zero time on a clocked block too: nothing but the
//! flags observes when its words cross, and those latch inside the write that
//! starts it. What is *not* deferred is
//! the seam: the card is asked [`SdCard::is_busy`] rather than assumed idle, so
//! `STA.BUSYD0` comes from the card and starts telling the truth the moment the
//! card does.
//!
//! # Where this knowingly differs from the manual
//!
//! * **`DBCKEND` on the zero-time paths.** A receive that is not paced (no
//!   `clock`, or `IDMAEN`) latches `DBCKEND` at each block, as this model
//!   always did; Table 400 has it only ahead of a read wait. `DATAEND`
//!   follows the table on every path: it sets once the card has handed over
//!   the last word **and the FIFO is empty**, so a driver that reads until
//!   `DATAEND` — ST's H7 HAL does, and reads nothing after — gets every word
//!   of the block.
//! * **A command is sent while `DTEN` is set.** RM0433 §55.10.4 (RM0432
//!   §54.10.4) says that "when DTEN = 1, no command is transfered nor boot
//!   procedure is started. CPSMEN is cleared to 0", and §55.10.9 that `DTEN`
//!   "must not be used with SD or e•MMC cards". This model instead lets a
//!   driver arm the data path with `DTEN` and then send the read or write
//!   command, the older SDIO sequence, and the transfer runs. That path is
//!   tested and left as it is; a driver following the manual uses `CMDTRANS`
//!   and never meets the difference.
//!
//! # The STM32U5's SDMMC: `variant = "u5"`
//!
//! RM0456 §31 is this IP one revision on, and everything above holds except
//! the internal DMA, which trades the double buffer for a **linked list**
//! (§31.5.6, §31.10.15–§31.10.19):
//!
//! * `IDMACTRLR.IDMABMODE` selects single-buffer (one run at `IDMABASER`,
//!   `0x58`) or linked-list mode; there is no `IDMABACT` and no second base,
//!   so `0x5c` is reserved.
//! * `IDMABSIZER.IDMABNDT` is twelve bits, 16:5: up to 64 KiB a buffer.
//! * `IDMALAR` (`0x64`) holds `ULA`, `ULS`, `ABR` and the item offset
//!   `IDMALA`; `IDMABAR` (`0x68`) the list's base. When a buffer is used up
//!   and `ULA` is set, `IDMABTC` rises and, with data left, the next item is
//!   loaded from `IDMABAR + IDMALA`: its `IDMALAR`, its `IDMABASER` and —
//!   when the current item's `ULS` is set — its `IDMABSIZER`, the full and
//!   compacted structures of Figure 201 (whose word order ST's
//!   `SDMMC_DMALinkNodeTypeDef` confirms). A loaded item with `ABR` clear, a
//!   list that ends with data left, or an item the bus refuses is `IDMATE`,
//!   and the transfer stops.
//! * Not TrustZone-aware, the IDMA takes the security and privilege of its
//!   accesses from GTZC1's TZSC (`src/dev/stm32/master.rs`), so on a
//!   `TZEN = 1` part its `SECCFGR3`/`PRIVCFGR3` bit is what lets it into
//!   Secure SRAM.
//!
//! The H7 chunk's snapshot encoding is unchanged; a U5's appends `IDMALAR`
//! and `IDMABAR`.
//!
//! # Sources
//!
//! * **ST, RM0433**, *STM32H742, STM32H743/753 and STM32H750 Value line
//!   advanced Arm-based 32-bit MCUs*, §55 "SDMMC controller (SDMMC)": the
//!   register map of §55.10, the command and data state machines of §55.5, the
//!   status flags of §55.8.10 and the internal DMA of §55.6.
//! * **ST, RM0432** Rev 9, the L4+ reference manual, §54: the same IP as the
//!   L4S5 carries it. `CMDR` (§54.10.4) and `DLENR` (§54.10.8) agree with the
//!   H7's word for word.
//! * **ST, RM0456** Rev 7, the STM32U5 reference manual, §31: the U5's
//!   register map and its linked-list IDMA.
//! * The SD Association's *Physical Layer Simplified Specification* for what
//!   the other end of the link does — but only through
//!   [`crate::dev::sd`], never here.
//!
//! No emulator source of any licence was consulted, and no operating system's
//! MMC subsystem was read.

use alloc::boxed::Box;
use alloc::collections::VecDeque;
use alloc::string::{String, ToString};
use alloc::sync::{Arc, Weak};
use core::fmt;

use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use crate::core::device::{Export, ExportId};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::{LazyHandle, LazyLink};
use crate::core::space::{
    AccessConstraints, AddressSpace, MemAttrs, MemOps, MemResult, Region, RegionRef, RequesterId,
};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU64, LockRank, Mutex, Ordering};
use crate::core::value::{Endian, Width};
use crate::core::wire::{Level, WireId, WireSource};
use crate::dev::sd::card::{Data, Reply, SdCard};
use crate::dev::sd::slots::{self, Slot};
use crate::dev::stm32::gate::{self, ClockGate, Gated};
use crate::dev::stm32::master::{MasterAttrs, TZSC_MASTER};
use crate::machine::realize::{BindCtx, Instance};
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "stm32.sdmmc";

/// The snapshot chunk version. Bump with the encoding, never on its own.
///
/// v2 appends the block's tick and where a paced transfer is on DAT
/// ([`migrations`] has the step from v1).
const STATE_VERSION: u32 = 2;

/// No deadline: nothing is crossing DAT on a paced transfer.
const NO_DEADLINE: u64 = u64::MAX;

/// Bit periods a block's tail takes on DAT once its data is across: the
/// CRC16 and the end bit.
const CRC_END_BITS: u64 = 17;

/// How many bytes of address space the register block occupies.
///
/// The 1 KiB aperture an STM32 peripheral gets in the memory map. Only the
/// first `0xc0` bytes decode to anything; the rest reads zero, which is what a
/// reserved word on this part does.
pub const REGISTER_BYTES: u64 = 0x400;

/// How many 32-bit words the data FIFO holds. Sixteen on the H7.
pub const FIFO_WORDS: usize = 16;

/// Where this controller's register lock sits in the ranked order.
///
/// Below [`LockRank::DEVICE`], because the lock **is** held
/// across the call into the card: moving a block is one step, and dropping the
/// register lock in the middle would let a second access interleave with a
/// half-updated `DCNTR`. That is the same argument `bus::usb`'s `HCD_RANK` and
/// `bus::spi`'s `SHIFTER_RANK` make. The ladder is written out on
/// [`crate::dev::sd::slots::SLOT_RANK`].
pub const REGISTER_RANK: LockRank = LockRank::new(0x4d00);

/// The rank of this controller's smaller cells — the interrupt output, the
/// address space its DMA masters and its identity on it.
///
/// Above the register lock because `run_idma` reaches them while it holds it,
/// and below the interrupt wire because the interrupt cell is held across the
/// call that drives it.
const CELL_RANK: LockRank = LockRank::new(0x4f00);

/// Whose instance of the IP.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[non_exhaustive]
pub enum Variant {
    /// The H7's (RM0433 §55) and the L4+'s (RM0432 §54): the internal DMA
    /// in single- or double-buffer mode, `IDMABASE0R`/`IDMABASE1R`. The
    /// default.
    #[default]
    H7,
    /// The STM32U5's (RM0456 §31): the internal DMA in single-buffer or
    /// **linked-list** mode, `IDMABASER`, `IDMALAR`, `IDMABAR`, a 12-bit
    /// `IDMABNDT`. See the module documentation.
    U5,
}

impl Variant {
    /// Every spelling a machine file may write.
    pub const NAMES: &'static [&'static str] = &["h7", "u5"];

    /// The spelling a machine file writes.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Variant::H7 => "h7",
            Variant::U5 => "u5",
        }
    }

    /// The variant a machine file names, or `None`.
    #[must_use]
    pub fn from_name(name: &str) -> Option<Variant> {
        match name {
            "h7" => Some(Variant::H7),
            "u5" => Some(Variant::U5),
            _ => None,
        }
    }
}

/// The pin names a machine description wires.
pub mod pin {
    /// The interrupt request the NVIC sees: `STA & MASK` reduced to a level.
    pub const IRQ: &str = "irq";
}

// ---------------------------------------------------------------------------
// The register map (RM0433 §55.10)
// ---------------------------------------------------------------------------

const R_POWER: u64 = 0x00;
const R_CLKCR: u64 = 0x04;
const R_ARGR: u64 = 0x08;
const R_CMDR: u64 = 0x0c;
const R_RESPCMDR: u64 = 0x10;
const R_RESP1R: u64 = 0x14;
const R_RESP4R: u64 = 0x20;
const R_DTIMER: u64 = 0x24;
const R_DLENR: u64 = 0x28;
const R_DCTRL: u64 = 0x2c;
const R_DCNTR: u64 = 0x30;
const R_STAR: u64 = 0x34;
const R_ICR: u64 = 0x38;
const R_MASKR: u64 = 0x3c;
const R_ACKTIMER: u64 = 0x40;
const R_IDMACTRLR: u64 = 0x50;
const R_IDMABSIZER: u64 = 0x54;
const R_IDMABASE0R: u64 = 0x58;
const R_IDMABASE1R: u64 = 0x5c;
/// `variant = "u5"`: the linked-list item offset (RM0456 §31.10.18).
const R_IDMALAR: u64 = 0x64;
/// `variant = "u5"`: the linked-list base (RM0456 §31.10.19).
const R_IDMABAR: u64 = 0x68;
const R_FIFOR: u64 = 0x80;
const R_FIFOR_END: u64 = R_FIFOR + (FIFO_WORDS as u64) * 4;

// -- POWER ------------------------------------------------------------------

/// `POWER` bits 1:0. `11b` is the only value that powers the card.
const POWER_PWRCTRL: u32 = 0x3;
/// The `PWRCTRL` encoding for "power on".
const POWER_ON: u32 = 0x3;
/// Everything `POWER` defines: `PWRCTRL`, `VSWITCH`, `VSWITCHEN`, `DIRPOL`.
const POWER_MASK: u32 = 0x1f;

// -- CLKCR ------------------------------------------------------------------

/// `CLKCR` bits 9:0, the clock divider.
const CLKCR_CLKDIV: u32 = 0x3ff;
/// `CLKCR` bits 15:14, `WIDBUS`.
const CLKCR_WIDBUS_SHIFT: u32 = 14;
const CLKCR_WIDBUS_MASK: u32 = 0x3;
/// `CLKCR` bit 18, `DDR`: data on both clock edges.
const CLKCR_DDR: u32 = 1 << 18;
/// Everything `CLKCR` defines: `CLKDIV` 9:0, `PWRSAV` 12, `WIDBUS` 15:14,
/// `NEGEDGE`, `HWFC_EN`, `DDR`, `BUSSPEED` and `SELCLKRX` 21:20 (RM0433
/// §55.10.2, RM0456 §31.10.2).
const CLKCR_MASK: u32 = 0x003f_d3ff;

// -- CMDR -------------------------------------------------------------------

/// `CMDR` bits 5:0, the command index.
const CMD_INDEX: u32 = 0x3f;
/// `CMDR` bit 6: the CPSM starts the DPSM once the response arrives.
const CMD_TRANS: u32 = 1 << 6;
/// `CMDR` bit 7: the command stops a transfer in flight.
const CMD_STOP: u32 = 1 << 7;
/// `CMDR` bits 9:8, how long a response to wait for.
const CMD_WAITRESP_SHIFT: u32 = 8;
const CMD_WAITRESP_MASK: u32 = 0x3;
/// `CMDR` bit 12: enable the command state machine. Self-clearing: it reads
/// back as zero once the CPSM is idle again, which here is always.
const CMD_CPSMEN: u32 = 1 << 12;
/// Everything `CMDR` defines.
const CMD_MASK: u32 = 0x0001_ffff;

/// `WAITRESP = 00b`: no response at all, and `CMDSENT` when the command is out.
pub const WAITRESP_NONE: u32 = 0b00;
/// `WAITRESP = 01b`: a 48-bit response whose CRC is checked.
pub const WAITRESP_SHORT: u32 = 0b01;
/// `WAITRESP = 10b`: a 48-bit response whose CRC is **not** checked, which is
/// what `R3` and `R4` need because they carry none. The F4's SDIO gives this
/// encoding a different meaning; see the module note.
pub const WAITRESP_SHORT_NOCRC: u32 = 0b10;
/// `WAITRESP = 11b`: a 136-bit response.
pub const WAITRESP_LONG: u32 = 0b11;

/// How many bits the command state machine waits for.
///
/// The two-bit `WAITRESP` field with its two short encodings collapsed, which
/// is what makes the response-shape match below exhaustive rather than needing
/// an unreachable arm for a value the mask forbids.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Shape {
    /// Nothing. The CPSM reports `CMDSENT` and hears whatever the card said as
    /// silence.
    None,
    /// 48 bits, with or without the CRC check.
    Short,
    /// 136 bits.
    Long,
}

impl Shape {
    fn of(waitresp: u32) -> Shape {
        match waitresp & CMD_WAITRESP_MASK {
            WAITRESP_NONE => Shape::None,
            WAITRESP_SHORT | WAITRESP_SHORT_NOCRC => Shape::Short,
            _ => Shape::Long,
        }
    }
}

// -- DCTRL ------------------------------------------------------------------

/// `DCTRL` bit 0: enable the data state machine.
const DCTRL_DTEN: u32 = 1 << 0;
/// `DCTRL` bit 1: `0` is controller to card, `1` is card to controller.
const DCTRL_DTDIR: u32 = 1 << 1;
/// `DCTRL` bits 7:4, the base-two logarithm of the block size.
const DCTRL_DBLOCKSIZE_SHIFT: u32 = 4;
const DCTRL_DBLOCKSIZE_MASK: u32 = 0xf;
/// `DCTRL` bit 13: reset the FIFO. Self-clearing.
const DCTRL_FIFORST: u32 = 1 << 13;
/// Everything `DCTRL` defines.
const DCTRL_MASK: u32 = 0x3fff;

// -- STA / ICR / MASK (RM0433 §55.10.11) ------------------------------------

/// Command response CRC failed.
const STA_CCRCFAIL: u32 = 1 << 0;
/// Data block CRC failed.
const STA_DCRCFAIL: u32 = 1 << 1;
/// Command response timeout.
const STA_CTIMEOUT: u32 = 1 << 2;
/// Data timeout.
const STA_DTIMEOUT: u32 = 1 << 3;
/// Transmit FIFO underrun.
const STA_TXUNDERR: u32 = 1 << 4;
/// Receive FIFO overrun.
const STA_RXOVERR: u32 = 1 << 5;
/// Command response received, CRC passed.
const STA_CMDREND: u32 = 1 << 6;
/// Command sent, no response required.
const STA_CMDSENT: u32 = 1 << 7;
/// Data end: `DCNTR` reached zero.
const STA_DATAEND: u32 = 1 << 8;
/// Data transfer held.
const STA_DHOLD: u32 = 1 << 9;
/// Data block sent or received, CRC passed.
const STA_DBCKEND: u32 = 1 << 10;
/// Data transfer aborted by `CMD12`.
const STA_DABORT: u32 = 1 << 11;
/// The data state machine is running. Read-only, not clearable.
const STA_DPSMACT: u32 = 1 << 12;
/// The command state machine is running. Read-only, not clearable.
const STA_CPSMACT: u32 = 1 << 13;
/// The transmit FIFO is half empty or better.
const STA_TXFIFOHE: u32 = 1 << 14;
/// The receive FIFO is half full or better.
const STA_RXFIFOHF: u32 = 1 << 15;
/// The transmit FIFO is full.
const STA_TXFIFOF: u32 = 1 << 16;
/// The receive FIFO is full.
const STA_RXFIFOF: u32 = 1 << 17;
/// The transmit FIFO is empty.
const STA_TXFIFOE: u32 = 1 << 18;
/// The receive FIFO is empty.
const STA_RXFIFOE: u32 = 1 << 19;
/// The card is holding DAT0 low.
const STA_BUSYD0: u32 = 1 << 20;
/// DAT0 was released. Clearable.
const STA_BUSYD0END: u32 = 1 << 21;
/// An SDIO interrupt arrived on DAT1.
const STA_SDIOIT: u32 = 1 << 22;
/// The boot acknowledgement was wrong.
const STA_ACKFAIL: u32 = 1 << 23;
/// The boot acknowledgement timed out.
const STA_ACKTIMEOUT: u32 = 1 << 24;
/// The voltage switch finished.
const STA_VSWEND: u32 = 1 << 25;
/// The clock is stopped for a voltage switch.
const STA_CKSTOP: u32 = 1 << 26;
/// An internal DMA transfer error.
const STA_IDMATE: u32 = 1 << 27;
/// An internal DMA buffer transfer completed.
const STA_IDMABTC: u32 = 1 << 28;

/// The bits `ICR` clears. Everything else in `STA` is computed, not latched.
const ICR_MASK: u32 = STA_CCRCFAIL
    | STA_DCRCFAIL
    | STA_CTIMEOUT
    | STA_DTIMEOUT
    | STA_TXUNDERR
    | STA_RXOVERR
    | STA_CMDREND
    | STA_CMDSENT
    | STA_DATAEND
    | STA_DHOLD
    | STA_DBCKEND
    | STA_DABORT
    | STA_BUSYD0END
    | STA_SDIOIT
    | STA_ACKFAIL
    | STA_ACKTIMEOUT
    | STA_VSWEND
    | STA_CKSTOP
    | STA_IDMATE
    | STA_IDMABTC;

/// The bits that live in the latch rather than being derived from the FIFO.
const STA_LATCHED: u32 = ICR_MASK;

/// The bits computed on every read from the FIFO's occupancy, the data state
/// machine and the card, rather than latched.
const STA_DERIVED: u32 = STA_DPSMACT
    | STA_CPSMACT
    | STA_TXFIFOHE
    | STA_RXFIFOHF
    | STA_TXFIFOF
    | STA_RXFIFOF
    | STA_TXFIFOE
    | STA_RXFIFOE
    | STA_BUSYD0;

// A bit is one or the other and never both: a derived bit that `ICR` could
// clear would come straight back, and a latched bit that a read recomputed
// would never be clearable. The one place this could go wrong silently is a
// typo in a shift, so it is checked at compile time.
const _: () = assert!(STA_LATCHED & STA_DERIVED == 0);
const _: () = assert!(STA_LATCHED | STA_DERIVED == 0x1fff_ffff);

/// Everything `MASKR` can enable.
///
/// Every clearable flag, plus the four FIFO **level** flags — which are not
/// clearable, because they are a level rather than an event, and *are*
/// interrupt sources: a driver moving a block through the FIFO under interrupt
/// enables `RXFIFOHFIE` and does nothing else. Leaving them out would silently
/// drop that write and the interrupt would never fire.
///
/// Not maskable: `DPSMACT` and `CPSMACT` (bits 12 and 13) and `BUSYD0` (bit
/// 20), which are states rather than requests, and the two "FIFO full" flags.
const MASK_MASK: u32 = ICR_MASK | STA_TXFIFOHE | STA_RXFIFOHF | STA_TXFIFOE | STA_RXFIFOE;

// -- IDMA -------------------------------------------------------------------

/// `IDMACTRLR` bit 0: the internal DMA moves the data.
const IDMA_EN: u32 = 1 << 0;
/// `IDMACTRLR` bit 1: double-buffer mode, alternating between the two bases.
const IDMA_BMODE: u32 = 1 << 1;
/// `IDMACTRLR` bit 2: which buffer is in use. Read-only to software.
const IDMA_BACT: u32 = 1 << 2;
/// Everything software may write into `IDMACTRLR`.
const IDMA_WRITABLE: u32 = IDMA_EN | IDMA_BMODE;

/// `IDMABSIZER` bits 12:5, the buffer size in units of eight double words.
const IDMABSIZE_SHIFT: u32 = 5;
const IDMABSIZE_MASK: u32 = 0xff;
/// `variant = "u5"`: `IDMABNDT` is twelve bits, 16:5 (RM0456 §31.10.16).
const IDMABSIZE_MASK_U5: u32 = 0xfff;
/// `IDMALAR.ULA`: load the next linked-list item when this buffer is done.
const IDMALAR_ULA: u32 = 1 << 31;
/// `IDMALAR.ULS`: the next item carries an `IDMABSIZER` word.
const IDMALAR_ULS: u32 = 1 << 30;
/// `IDMALAR.ABR`: a loaded item's buffer is ready.
const IDMALAR_ABR: u32 = 1 << 29;
/// `IDMALAR.IDMALA[13:0]`, the word-aligned offset of the next item.
const IDMALAR_LA: u32 = 0xfffc;
/// Everything `IDMALAR` keeps.
const IDMALAR_MASK: u32 = IDMALAR_ULA | IDMALAR_ULS | IDMALAR_ABR | IDMALAR_LA;
/// How many bytes one unit of `IDMABNDT` is: eight 32-bit transfers.
const IDMABSIZE_UNIT: u32 = 32;

/// `DLENR` bits 24:0.
const DLEN_MASK: u32 = 0x01ff_ffff;

// ---------------------------------------------------------------------------
// State
// ---------------------------------------------------------------------------

/// Where a paced card-to-host transfer is on the DAT lines.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Phase {
    /// Nothing on DAT yet, or the transfer is not paced.
    Waiting,
    /// `word` is crossing the bus and lands in the FIFO at tick `at`.
    Word { at: u64, word: u32 },
    /// A block's CRC and end bit are crossing, and are across at `at`.
    Crc { at: u64 },
    /// Every word is across and checked; the DPSM waits in `Wait_R` for the
    /// FIFO to be empty, and `DATAEND` sets when it is.
    Drain,
}

impl Phase {
    /// The tick the phase ends at, if it is one that ends with time.
    const fn deadline(self) -> Option<u64> {
        match self {
            Phase::Waiting | Phase::Drain => None,
            Phase::Word { at, .. } | Phase::Crc { at } => Some(at),
        }
    }

    /// The same phase, `ticks` later: the clock was gated meanwhile.
    const fn later(self, ticks: u64) -> Phase {
        match self {
            Phase::Waiting => Phase::Waiting,
            Phase::Drain => Phase::Drain,
            Phase::Word { at, word } => Phase::Word {
                at: at.saturating_add(ticks),
                word,
            },
            Phase::Crc { at } => Phase::Crc {
                at: at.saturating_add(ticks),
            },
        }
    }
}

/// The data state machine, while it is running.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Dpsm {
    /// Card to controller.
    to_host: bool,
    /// Bytes the card still owes the FIFO, or still expects from it. This is
    /// `DCNTR`.
    left: u32,
    /// The block size the transfer is counted in.
    block: u32,
    /// Bytes left in the block being moved, for `DBCKEND`.
    block_left: u32,
    /// Whether any byte has moved yet.
    ///
    /// The DPSM can legitimately be armed before the card has anything to say:
    /// the F4-style sequence sets `DCTRL.DTEN` and *then* sends the read
    /// command, and on real silicon the data state machine simply waits on DAT.
    /// So a card with nothing to give is "not yet", while a card that stops
    /// mid-transfer is a data timeout, and this is what tells them apart.
    started: bool,
    /// Whether the data crosses DAT at `SDMMC_CK` (the module's *Time*): a
    /// card-to-host transfer started without `IDMAEN` on a clocked block.
    paced: bool,
    /// Where a paced transfer is on DAT. [`Phase::Waiting`] when not paced.
    phase: Phase,
}

/// Everything the register block holds.
#[derive(Debug)]
struct Regs {
    power: u32,
    clkcr: u32,
    arg: u32,
    cmd: u32,
    respcmd: u32,
    resp: [u32; 4],
    dtimer: u32,
    dlen: u32,
    dctrl: u32,
    acktimer: u32,
    idmactrl: u32,
    idmabsize: u32,
    idmabase: [u32; 2],
    /// `variant = "u5"`: `IDMALAR`.
    idmalar: u32,
    /// `variant = "u5"`: `IDMABAR`.
    idmabar: u32,
    /// The latched half of `STA`. The FIFO level bits are computed.
    sta: u32,
    mask: u32,
    /// The data FIFO, oldest word first.
    fifo: VecDeque<u32>,
    /// The transfer in flight, if any.
    dpsm: Option<Dpsm>,
    /// Where the block has advanced to in its clock domain (the kernel
    /// clock). Always zero on a block with no `clock`.
    tick: u64,
}

impl Regs {
    fn reset() -> Regs {
        Regs {
            power: 0,
            clkcr: 0,
            arg: 0,
            cmd: 0,
            respcmd: 0,
            resp: [0; 4],
            dtimer: 0,
            dlen: 0,
            dctrl: 0,
            acktimer: 0,
            idmactrl: 0,
            idmabsize: 0,
            idmabase: [0; 2],
            idmalar: 0,
            idmabar: 0,
            sta: 0,
            mask: 0,
            fifo: VecDeque::with_capacity(FIFO_WORDS),
            dpsm: None,
            tick: 0,
        }
    }

    /// The reset state, at `tick`: the cursor in the clock domain is not
    /// architectural state.
    fn reset_at(tick: u64) -> Regs {
        let mut regs = Regs::reset();
        regs.tick = tick;
        regs
    }

    /// Ticks of the kernel clock per `SDMMC_CK` period: `2 × CLKDIV`, or one
    /// with `CLKDIV = 0` (RM0433 §55.10.2, RM0456 §31.10.2).
    fn bit_ticks(&self) -> u64 {
        match u64::from(self.clkcr & CLKCR_CLKDIV) {
            0 => 1,
            div => 2 * div,
        }
    }

    /// Ticks one 32-bit word takes on the DAT lines `WIDBUS` selects.
    fn word_ticks(&self) -> u64 {
        let lines = match (self.clkcr >> CLKCR_WIDBUS_SHIFT) & CLKCR_WIDBUS_MASK {
            0b01 => 4,
            0b10 => 8,
            _ => 1,
        };
        let edges = if self.clkcr & CLKCR_DDR != 0 { 2 } else { 1 };
        (self.bit_ticks() * (32 / lines) / edges).max(1)
    }

    /// When a paced transfer next changes on its own, strictly after `tick`.
    fn next_change(&self) -> Option<u64> {
        let dpsm = self.dpsm.filter(|d| d.paced)?;
        let at = dpsm.phase.deadline()?;
        (at > self.tick).then_some(at)
    }

    fn powered(&self) -> bool {
        self.power & POWER_PWRCTRL == POWER_ON
    }

    /// `STA` as a guest reads it: the latch, plus the bits derived from the
    /// FIFO and the two state machines.
    fn status(&self, card_busy: bool) -> u32 {
        let mut sta = self.sta & STA_LATCHED;
        let level = self.fifo.len();
        if level == 0 {
            sta |= STA_TXFIFOE | STA_RXFIFOE;
        }
        if level >= FIFO_WORDS {
            sta |= STA_TXFIFOF | STA_RXFIFOF;
        }
        if level >= FIFO_WORDS / 2 {
            sta |= STA_RXFIFOHF;
        }
        if level <= FIFO_WORDS / 2 {
            sta |= STA_TXFIFOHE;
        }
        if self.dpsm.is_some() {
            sta |= STA_DPSMACT;
        }
        if card_busy {
            sta |= STA_BUSYD0;
        }
        // CPSMACT is never set: a command completes inside the write to CMDR.
        sta
    }

    fn dcount(&self) -> u32 {
        self.dpsm.map_or(0, |d| d.left)
    }
}

// ---------------------------------------------------------------------------
// The device
// ---------------------------------------------------------------------------

/// The STM32H7 SDMMC host controller.
pub struct Sdmmc {
    shared: Arc<Shared>,
    region: RegionRef,
}

impl fmt::Debug for Sdmmc {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Sdmmc")
            .field("slot", &self.shared.slot_name)
            .finish_non_exhaustive()
    }
}

/// What both halves of the device reach.
struct Shared {
    regs: Mutex<Regs>,
    /// The socket the card is in. Always present; possibly empty.
    slot: Arc<Slot>,
    slot_name: String,
    /// The interrupt output, once a `wire` statement connects it.
    irq: Mutex<Option<WireSource>>,
    /// The address space the internal DMA traverses, and who we are on it.
    /// `None` until `bind`, and legitimately `None` forever on a board that
    /// only uses the FIFO path.
    ///
    /// **Weak.** The register block is mapped into the very space the IDMA
    /// masters (`map mem 0x52007000 size 1K = sdmmc`, with `space = mem`), so
    /// a strong handle closes a reference cycle: the space owns the mapping,
    /// the mapping owns [`Port`] as its [`MemOps`], `Port` owns this `Shared`,
    /// and `Shared` would own the space. Nothing in this tree breaks such a
    /// cycle — there is no unbind — so every byte of guest RAM outlives the
    /// machine that was torn down. `virtio.mmio` had the same defect and its
    /// fuzz target measured it at 6.5 MB an iteration under LeakSanitizer.
    ///
    /// Every other bus master here already holds a `Weak` — `ahci::hba`,
    /// `nvme::ctrl`, `usb::xhci`, `usb::ehci`, `ncr53c710`, `pc::dma`,
    /// `stm32::dma` — and `CLAUDE.md` states the rule for the analogous case,
    /// that a wire's sinks are weak refs. A controller whose space has gone
    /// does no DMA rather than keeping it alive.
    bus: Mutex<Option<Weak<AddressSpace>>>,
    requester: Mutex<RequesterId>,
    /// `RCC_AHB3ENR.SDMMC1EN` and `RCC_AHB3RSTR.SDMMC1RST`, as a board's wires
    /// deliver them. Wiring rather than chip state, so it sits beside `regs`
    /// and not in it.
    gate: ClockGate,
    /// Which IP this is.
    variant: Variant,
    /// `variant = "u5"`: the security and privilege GTZC1's TZSC gives the
    /// internal DMA's accesses (`src/dev/stm32/master.rs`). Derived, never
    /// saved.
    master: Arc<MasterAttrs>,
    /// Whether the board gave the block a `clock`, and so whether a polled
    /// card-to-host transfer is paced by `SDMMC_CK`. Construction, not state.
    clocked: bool,
    /// The catch-up handle the access paths sync through.
    lazy: LazyLink,
    /// [`Regs::tick`], republished on every change (no lock: the scheduler
    /// asks [`Device::current_tick`] holding a leaf lock).
    tick: AtomicU64,
    /// [`Regs::next_change`], or [`NO_DEADLINE`]. Same no-lock rule.
    next_change: AtomicU64,
    /// [`Shared::next_change`] while an interrupt is enabled in `MASKR`, and
    /// [`NO_DEADLINE`] otherwise. Same no-lock rule.
    next_event: AtomicU64,
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Shared")
            .field("slot", &self.slot_name)
            .finish_non_exhaustive()
    }
}

impl Sdmmc {
    /// Validate `props` and allocate the controller.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if a property is missing or of the wrong kind.
    pub fn new(props: &Props) -> Result<Sdmmc> {
        let mut r = props.reader();
        let slot_name = r.or_str("slot", crate::dev::sd::DEFAULT_SLOT)?.to_string();
        let variant_name = r.or_str("variant", "h7")?.to_string();
        r.finish()?;
        let variant = Variant::from_name(&variant_name).ok_or_else(|| {
            Error::Property(alloc::format!(
                "`variant` is `{variant_name}`; it must be one of {:?}",
                Variant::NAMES
            ))
        })?;
        // Acquiring the socket is allocation, not an outward action: the card
        // may not have been constructed yet, and whichever end runs first
        // creates the rendezvous (`core::hosts`).
        let slot = slots::attach(props, &slot_name)?;
        // Built from a machine file, the block is always clocked: it is lazily
        // advanced, so the builder requires its `clock` (the module's
        // *Time*). The resolver consumes `clock` itself; it never reaches
        // `props`, which is why this is not a test of the property.
        Ok(Sdmmc::with_variant_clocked(slot, slot_name, variant, true))
    }

    /// Build a controller around a socket that already exists: the H7's.
    #[must_use]
    pub fn with_slot(slot: Arc<Slot>, slot_name: String) -> Sdmmc {
        Sdmmc::with_variant(slot, slot_name, Variant::H7)
    }

    /// Build a controller of `variant` around a socket that already exists.
    #[must_use]
    pub fn with_variant(slot: Arc<Slot>, slot_name: String, variant: Variant) -> Sdmmc {
        Sdmmc::with_variant_clocked(slot, slot_name, variant, false)
    }

    /// Build a controller of `variant` around a socket that already exists;
    /// `clocked` paces a polled card-to-host transfer by `SDMMC_CK`, in ticks
    /// of the domain the scheduler (or a test, through
    /// [`Device::advance_to`]) advances it in.
    #[must_use]
    pub fn with_variant_clocked(
        slot: Arc<Slot>,
        slot_name: String,
        variant: Variant,
        clocked: bool,
    ) -> Sdmmc {
        let shared = Arc::new(Shared {
            regs: Mutex::with_rank(REGISTER_RANK, Regs::reset()),
            slot,
            slot_name,
            irq: Mutex::with_rank(CELL_RANK, None),
            bus: Mutex::with_rank(CELL_RANK, None),
            requester: Mutex::with_rank(CELL_RANK, RequesterId::ANONYMOUS),
            gate: ClockGate::new(),
            variant,
            master: Arc::new(MasterAttrs::new()),
            clocked,
            lazy: LazyLink::new(),
            tick: AtomicU64::new(0),
            next_change: AtomicU64::new(NO_DEADLINE),
            next_event: AtomicU64::new(NO_DEADLINE),
        });
        let port = Arc::new(Port {
            shared: Arc::clone(&shared),
        });
        let region: RegionRef = Arc::new(Region::io(
            CLASS_NAME,
            REGISTER_BYTES,
            port as Arc<dyn MemOps>,
        ));
        Sdmmc { shared, region }
    }

    /// Which IP this is.
    #[must_use]
    pub fn variant(&self) -> Variant {
        self.shared.variant
    }

    /// The socket this controller is wired to.
    #[must_use]
    pub fn slot(&self) -> &Arc<Slot> {
        &self.shared.slot
    }

    /// Connect the interrupt request line.
    pub fn attach_irq(&self, source: WireSource) {
        *self.shared.irq.lock() = Some(source);
        self.shared.refresh_irq();
    }

    /// Give the internal DMA an address space to master, and an identity on it.
    ///
    /// The reference is **weak**: the space maps this controller's own
    /// register block, so holding it strongly would be a cycle that leaks the
    /// whole machine. See the `bus` field on this device's shared state.
    pub fn attach_bus(&self, space: &Arc<AddressSpace>, requester: RequesterId) {
        *self.shared.bus.lock() = Some(Arc::downgrade(space));
        *self.shared.requester.lock() = requester;
    }

    /// `STA` as a guest would read it, without disturbing anything.
    #[must_use]
    pub fn status(&self) -> u32 {
        let busy = self.shared.card_busy();
        self.shared.regs.lock().status(busy)
    }

    /// `CLKCR.CLKDIV`: the divider from the kernel clock to `SDMMC_CK`.
    ///
    /// On a block with a `clock` it sets how fast a polled card-to-host
    /// transfer crosses DAT (the module note on time); otherwise it is only
    /// stored. It is read back so a driver that programs it and checks sees
    /// what it wrote.
    #[must_use]
    pub fn clock_divider(&self) -> u32 {
        self.shared.regs.lock().clkcr & CLKCR_CLKDIV
    }
}

impl Gated for Shared {
    fn clock_gate(&self) -> &ClockGate {
        &self.gate
    }

    /// Either level about to move: what crosses DAT before the edge goes by
    /// the level it had, and a reset drops the transfer whose next word is
    /// the next event (`Gated::gate_edge`).
    fn gate_edge(&self) {
        if self.clocked {
            self.lazy.sync_marked(self.tick.load(Ordering::Relaxed));
        }
    }

    fn gate_reset(&self) {
        // `RCC_AHB3RSTR.SDMMC1RST`: the register block, the FIFO and the DPSM
        // go back to their reset values and the interrupt follows. The **card**
        // does not — it is its own device on the other side of the socket, and
        // pulling the controller's reset line is not a `POWER` cycle. Nor does
        // the address space the IDMA masters: that is the machine's wiring and
        // survives a peripheral reset exactly as the wire handles do. Both are
        // the lines `Device::reset` draws, for the same reasons.
        {
            let mut regs = self.regs.lock();
            *regs = Regs::reset_at(regs.tick);
        }
        self.refresh_irq();
    }

    fn gate_enable(&self, high: bool) {
        if self.gate.clocked() == high || !self.clocked {
            self.gate.set_enable(high);
            return;
        }
        // Caught up by `gate_edge`, before the level moved. `irq` reads low
        // without a clock and from the flags with one, so it follows the
        // level now rather than at the next catch-up — which on a block a
        // round's close passes by (`Device::quiet_between_events`) may be
        // any number of rounds later.
        self.gate.set_enable(high);
        self.refresh_irq();
    }
}

impl Shared {
    fn card(&self) -> Option<Arc<SdCard>> {
        self.slot.card()
    }

    fn card_busy(&self) -> bool {
        self.card().is_some_and(|c| c.is_busy())
    }

    /// Drive `irq` from `STA & MASK`.
    ///
    /// Called with **no** lock held: driving a wire reaches into whatever is
    /// listening, and the re-entrancy contract says to release first
    /// (`CLAUDE.md`, "Concurrency").
    fn refresh_irq(&self) {
        let asserted = if self.gate.live() {
            let busy = self.card_busy();
            let regs = self.regs.lock();
            self.publish(&regs);
            regs.status(busy) & regs.mask & MASK_MASK != 0
        } else {
            self.publish(&self.regs.lock());
            // `STA & MASK` is combinational from a register image the block
            // cannot present without a clock, so a gated controller raises no
            // interrupt. The latched `STA` behind it is untouched, so the level
            // comes back exactly as it was when the clock does.
            false
        };
        if let Some(irq) = self.irq.lock().as_ref() {
            irq.set(Level::from(asserted));
        }
    }

    // -- time ----------------------------------------------------------------

    /// Republish what the lock-free lazy surface reads. Called with the
    /// register lock held, after anything that moves the tick or the phase.
    fn publish(&self, regs: &Regs) {
        self.tick.store(regs.tick, Ordering::Relaxed);
        let change = regs.next_change().unwrap_or(NO_DEADLINE);
        self.next_change.store(change, Ordering::Relaxed);
        // An event only if an interrupt has to see the change at its
        // instant: a read catches the block up before it is answered anyway.
        let event = if regs.mask & MASK_MASK != 0 {
            change
        } else {
            NO_DEADLINE
        };
        self.next_event.store(event, Ordering::Relaxed);
    }

    fn next_event_tick(&self) -> Option<u64> {
        match self.next_event.load(Ordering::Relaxed) {
            NO_DEADLINE => None,
            at => Some(at),
        }
    }

    fn next_change_tick(&self) -> Option<u64> {
        match self.next_change.load(Ordering::Relaxed) {
            NO_DEADLINE => None,
            at => Some(at),
        }
    }

    /// Catch the block up before an access is dispatched to it. A debug
    /// access advances nothing (`ROADMAP.md` §15, invariant 5).
    fn sync(&self, attrs: MemAttrs) {
        if !self.clocked || attrs.debug {
            return;
        }
        let at = self.lazy.accessor_tick(attrs.requester.0);
        self.lazy.sync(self.tick.load(Ordering::Relaxed));
        if let Some(at) = at {
            self.advance_to(at);
        }
    }

    /// The other half of [`Shared::sync`], at the end of the access.
    fn settle(&self) {
        if self.clocked {
            self.lazy.settle(self.next_event_tick());
        }
    }

    /// Advance to `target` of the block's clock domain.
    fn advance_to(&self, target: u64) {
        // The socket ranks above the register lock: read it first.
        let card = self.card();
        {
            let mut regs = self.regs.lock();
            if target <= regs.tick {
                return;
            }
            let elapsed = target - regs.tick;
            regs.tick = target;
            if self.gate.live() {
                Self::run_paced(&mut regs, card.as_deref(), target);
            } else if let Some(dpsm) = regs.dpsm.as_mut() {
                // No kernel clock, no `SDMMC_CK`: what was crossing DAT is
                // exactly as far from landing as it was.
                dpsm.phase = dpsm.phase.later(elapsed);
            }
            self.publish(&regs);
        }
        self.refresh_irq();
    }

    /// Land every word and close every block a paced transfer has reached by
    /// `now`, each at its own instant.
    fn run_paced(regs: &mut Regs, card: Option<&SdCard>, now: u64) {
        loop {
            let Some(dpsm) = regs.dpsm.filter(|d| d.paced) else {
                return;
            };
            match dpsm.phase {
                Phase::Word { at, word } if at <= now => {
                    if regs.fifo.len() >= FIFO_WORDS {
                        // The card's clock is held until there is room.
                        return;
                    }
                    regs.fifo.push_back(word);
                    Self::land(regs, card, at);
                }
                Phase::Crc { at } if at <= now => Self::close_block(regs, card, at),
                Phase::Drain if regs.fifo.is_empty() => {
                    regs.sta |= STA_DATAEND;
                    Self::finish(regs);
                }
                _ => return,
            }
        }
    }

    /// A word landed in the FIFO at `at`: charge it to `DCNTR`, and put the
    /// next thing on DAT.
    fn land(regs: &mut Regs, card: Option<&SdCard>, at: u64) {
        let bit = regs.bit_ticks();
        let word = regs.word_ticks();
        let Some(dpsm) = regs.dpsm.as_mut() else {
            return;
        };
        let run = dpsm.left.min(4);
        dpsm.started = true;
        dpsm.left -= run;
        dpsm.block_left -= run.min(dpsm.block_left);
        if dpsm.block_left == 0 {
            dpsm.block_left = dpsm.block.min(dpsm.left);
            dpsm.phase = Phase::Crc {
                at: at + CRC_END_BITS * bit,
            };
        } else {
            Self::stage(regs, card, at + word);
        }
    }

    /// A block's CRC and end bit are across at `at`.
    ///
    /// RM0432 Table 400 (RM0433 and RM0456 have the same table): on a receive
    /// `DATAEND` is "set at the end of the complete data transfer when the
    /// CRC is OK and all data has been read (DATACOUNT = 0 and FIFO is
    /// empty)", and `DBCKEND` only when a read wait (`RWSTART`) follows the
    /// block — which this model does not do — so neither latches here. After
    /// the last block the DPSM waits for the FIFO to empty ([`Phase::Drain`]).
    fn close_block(regs: &mut Regs, card: Option<&SdCard>, at: u64) {
        if let Some(dpsm) = regs.dpsm.as_mut()
            && dpsm.left == 0
        {
            dpsm.phase = Phase::Drain;
            return;
        }
        // The next block, behind its start bit.
        let next = at + regs.bit_ticks() + regs.word_ticks();
        Self::stage(regs, card, next);
    }

    /// Take the next word off the card, to land at `at`.
    fn stage(regs: &mut Regs, card: Option<&SdCard>, at: u64) {
        let Some(dpsm) = regs.dpsm.as_mut() else {
            return;
        };
        dpsm.phase = Phase::Waiting;
        let run = dpsm.left.min(4) as usize;
        let mut word = [0u8; 4];
        match card {
            Some(card) if card.read_data(&mut word[..run]) == Data::Moved => {
                dpsm.phase = Phase::Word {
                    at,
                    word: u32::from_le_bytes(word),
                };
            }
            _ => Self::stalled(regs),
        }
    }

    // -- the command state machine -----------------------------------------

    /// Run one command, as a write to `CMDR` with `CPSMEN` set does.
    ///
    /// The card is passed in rather than looked up, because the socket ranks
    /// *above* the register lock: it is read once, before the registers are
    /// touched, and released. `None` is an empty socket.
    fn run_command(&self, regs: &mut Regs, card: Option<&SdCard>) {
        let index = (regs.cmd & CMD_INDEX) as u8;
        let waitresp = (regs.cmd >> CMD_WAITRESP_SHIFT) & CMD_WAITRESP_MASK;
        let arg = regs.arg;

        if !regs.powered() {
            // No clock on the bus, so nothing answers. This is also what an
            // empty socket looks like, and a driver cannot tell them apart on
            // real hardware either.
            regs.sta |= STA_CTIMEOUT;
            return;
        }
        let Some(card) = card else {
            // An empty socket answers nothing — but a command that expects no
            // answer still goes out on CMD and the CPSM reports it sent
            // ("CMDSENT: Command sent (no response required)"): it waits for
            // no card, so it cannot time out on one. A driver's CMD0 to an
            // empty slot completes; the CMD8 after it is what times out.
            regs.sta |= if Shape::of(waitresp) == Shape::None {
                STA_CMDSENT
            } else {
                STA_CTIMEOUT
            };
            return;
        };

        // CMDSTOP means this command aborts a transfer in flight. The card is
        // told by the command itself; this is the controller's own half.
        if regs.cmd & CMD_STOP != 0 && regs.dpsm.is_some() {
            Self::finish(regs);
            regs.fifo.clear();
            regs.sta |= STA_DABORT;
        }

        let reply = card.command(index, arg);
        match (Shape::of(waitresp), reply) {
            (Shape::None, _) => {
                // The CPSM did not wait for anything, so whatever the card
                // said went unheard. That is the silicon's behaviour and it is
                // why a driver must set WAITRESP correctly.
                regs.sta |= STA_CMDSENT;
            }
            (_, Reply::None) => regs.sta |= STA_CTIMEOUT,
            (Shape::Long, Reply::Long(words)) => {
                // R2 has no command index; the corresponding field is all ones
                // and that is what RESPCMDR latches.
                regs.respcmd = CMD_INDEX;
                regs.resp = words;
                regs.sta |= STA_CMDREND;
            }
            (Shape::Long, Reply::Short { .. }) => {
                // 48 bits arrived where 136 were expected: the CPSM keeps
                // waiting and eventually gives up.
                regs.sta |= STA_CTIMEOUT;
            }
            // Both short encodings, WAITRESP 01b and 10b. The only difference
            // is whether the CPSM checks the CRC, and this card never sends a
            // bad one.
            (Shape::Short, Reply::Short { index, value, .. }) => {
                regs.respcmd = u32::from(index) & CMD_INDEX;
                regs.resp[0] = value;
                regs.sta |= STA_CMDREND;
            }
            (Shape::Short, Reply::Long(_)) => {
                // 136 bits arrived where 48 were expected, so the bits the CPSM
                // sampled as a CRC are not one.
                regs.sta |= STA_CCRCFAIL;
            }
        }

        // On the H7 the CPSM starts the DPSM, rather than software setting
        // DTEN itself (RM0433 §55.5.4). Both routes end up here.
        if regs.cmd & CMD_TRANS != 0 && regs.sta & STA_CMDREND != 0 {
            self.start_data(regs, card);
        } else {
            // The other route: `DTEN` was set first and the data state machine
            // has been waiting on DAT for the card to start talking. It has
            // now been asked to.
            self.pump(regs, card);
        }
    }

    // -- the data state machine --------------------------------------------

    /// Start a transfer, as `DTEN` or a `CMDTRANS` command does.
    fn start_data(&self, regs: &mut Regs, card: &SdCard) {
        let len = regs.dlen & DLEN_MASK;
        let to_host = regs.dctrl & DCTRL_DTDIR != 0;
        let shift = (regs.dctrl >> DCTRL_DBLOCKSIZE_SHIFT) & DCTRL_DBLOCKSIZE_MASK;
        // DBLOCKSIZE is the base-two logarithm, capped at 14 (16 KiB).
        let block = 1u32 << shift.min(14);
        if len == 0 {
            Self::finish(regs);
            return;
        }
        regs.fifo.clear();
        regs.dpsm = Some(Dpsm {
            to_host,
            left: len,
            block,
            block_left: block.min(len),
            started: false,
            paced: self.clocked && to_host && regs.idmactrl & IDMA_EN == 0,
            phase: Phase::Waiting,
        });
        self.pump(regs, card);
    }

    /// Move whatever the transfer in flight can move right now.
    ///
    /// Idempotent and re-entrant-safe: it is called when the transfer is armed,
    /// when a command completes, and on every FIFO access, and it does nothing
    /// when there is nothing to do. That is what lets both the H7 sequence
    /// (`CMDTRANS` starts the DPSM) and the older one (`DTEN` first, command
    /// second) work without either being special-cased.
    fn pump(&self, regs: &mut Regs, card: &SdCard) {
        let Some(dpsm) = regs.dpsm else { return };
        if dpsm.paced {
            let now = regs.tick;
            match dpsm.phase {
                // The card starts sending, a start bit and a word, once it
                // has something to send.
                Phase::Waiting => {
                    let at = now + regs.bit_ticks() + regs.word_ticks();
                    Self::stage(regs, Some(card), at);
                }
                // A word held back by a full FIFO lands the moment there is
                // room, which is now.
                Phase::Word { at, word } if at < now && regs.fifo.len() < FIFO_WORDS => {
                    if let Some(d) = regs.dpsm.as_mut() {
                        d.phase = Phase::Word { at: now, word };
                    }
                }
                _ => {}
            }
            Self::run_paced(regs, Some(card), now);
        } else if regs.idmactrl & IDMA_EN != 0 {
            self.run_idma(regs, card);
        } else if dpsm.to_host {
            self.fill_fifo(regs, card);
        } else {
            self.drain_fifo(regs, card);
        }
    }

    /// Pull bytes from the card into the FIFO until one or the other is done.
    fn fill_fifo(&self, regs: &mut Regs, card: &SdCard) {
        while regs.fifo.len() < FIFO_WORDS {
            let Some(dpsm) = regs.dpsm else { return };
            if dpsm.left == 0 {
                return;
            }
            let run = dpsm.left.min(4) as usize;
            let mut word = [0u8; 4];
            if card.read_data(&mut word[..run]) == Data::Ended {
                Self::stalled(regs);
                return;
            }
            regs.fifo.push_back(u32::from_le_bytes(word));
            Self::advance(regs, run as u32);
        }
    }

    /// Push whatever the FIFO holds at the card.
    fn drain_fifo(&self, regs: &mut Regs, card: &SdCard) {
        while !regs.fifo.is_empty() {
            let Some(dpsm) = regs.dpsm else { return };
            if dpsm.left == 0 {
                return;
            }
            let word = regs.fifo.pop_front().expect("not empty");
            let run = dpsm.left.min(4) as usize;
            if card.write_data(&word.to_le_bytes()[..run]) == Data::Ended {
                Self::stalled(regs);
                return;
            }
            Self::advance(regs, run as u32);
        }
    }

    /// End the data path, clearing `DCTRL.DTEN` as the hardware does.
    ///
    /// RM0433 §55.10.8: `DTEN` "is cleared by hardware when the data transfer
    /// completes". A model that left it set would refuse to arm the *next*
    /// transfer, because software writes `DTEN` again and the bit never made an
    /// edge.
    fn finish(regs: &mut Regs) {
        regs.dpsm = None;
        regs.dctrl &= !DCTRL_DTEN;
    }

    /// The card had nothing to say.
    ///
    /// Before the first byte that is the ordinary state of a data path waiting
    /// on DAT for a command that has not been sent yet, and the DPSM stays
    /// armed. After it, the card has stopped mid-transfer, which is silence
    /// past `DTIMER`.
    fn stalled(regs: &mut Regs) {
        if regs.dpsm.is_some_and(|d| d.started) {
            Self::finish(regs);
            regs.sta |= STA_DTIMEOUT;
        }
    }

    /// Charge `moved` bytes to the transfer, raising `DBCKEND` and `DATAEND`
    /// where the counters say to.
    fn advance(regs: &mut Regs, moved: u32) {
        let Some(dpsm) = regs.dpsm.as_mut() else {
            return;
        };
        dpsm.started = true;
        dpsm.left -= moved;
        dpsm.block_left -= moved.min(dpsm.block_left);
        if dpsm.block_left == 0 {
            regs.sta |= STA_DBCKEND;
            let block = dpsm.block;
            dpsm.block_left = block.min(dpsm.left);
        }
        if dpsm.left == 0 {
            // A receive ends once the FIFO is empty too: Table 400's "all
            // data has been read (DATACOUNT = 0 and FIFO is empty)". The
            // card's last word has only just entered the FIFO here, so the
            // DPSM stays until a read empties it (`Shared::read_fifo`).
            if dpsm.to_host && !regs.fifo.is_empty() {
                return;
            }
            regs.sta |= STA_DATAEND;
            Self::finish(regs);
        }
    }

    /// Move the whole transfer through the internal DMA.
    ///
    /// The controller is a bus master here: it reaches guest memory through the
    /// address space a `space =` statement bound, under its own
    /// [`RequesterId`], exactly as any other DMA engine in this tree does.
    fn run_idma(&self, regs: &mut Regs, card: &SdCard) {
        let Some(dpsm) = regs.dpsm else { return };
        // Upgraded once per transfer and held across it: the machine that
        // owns the space cannot go away mid-burst, and this is one atomic pair
        // against a whole IDMA run rather than one per access.
        let space = self.bus.lock().clone();
        let Some(space) = space.as_ref().and_then(Weak::upgrade) else {
            // IDMAEN with no address space bound is a machine-file mistake, and
            // the flag that says so already exists.
            Self::finish(regs);
            regs.sta |= STA_IDMATE;
            return;
        };
        let mut attrs = MemAttrs {
            requester: *self.requester.lock(),
            privileged: true,
            ..MemAttrs::DEFAULT
        };
        if self.variant == Variant::U5 {
            // Not TrustZone-aware: the TZSC decides (`master.rs`).
            attrs = self.master.apply(attrs);
            self.run_idma_u5(regs, card, &space, attrs);
            return;
        }
        let double = regs.idmactrl & IDMA_BMODE != 0;
        let buffer_bytes = ((regs.idmabsize >> IDMABSIZE_SHIFT) & IDMABSIZE_MASK) * IDMABSIZE_UNIT;
        // In double-buffer mode the transfer alternates between the two bases
        // every IDMABSIZER bytes; in single-buffer mode it is one contiguous
        // run at IDMABASE0R and IDMABSIZER is not consulted at all.
        if double && buffer_bytes == 0 {
            Self::finish(regs);
            regs.sta |= STA_IDMATE;
            return;
        }
        let mut which = usize::from(regs.idmactrl & IDMA_BACT != 0);
        let mut at = regs.idmabase[if double { which } else { 0 }];
        let mut in_buffer = 0u32;
        // A chunk is one block, so DBCKEND lands where the silicon puts it and
        // a large DLEN does not allocate a large buffer.
        let chunk = dpsm.block.min(dpsm.left).max(1) as usize;
        let mut buf = alloc::vec![0u8; chunk];

        while regs.dpsm.is_some_and(|d| d.left > 0) {
            let dpsm = regs.dpsm.expect("still running");
            let mut run = (dpsm.left as usize).min(chunk);
            if double {
                run = run.min((buffer_bytes - in_buffer) as usize);
            }
            let slice = &mut buf[..run];
            // Which end failed decides which flag is raised, so the two are
            // kept apart rather than folded into one `ok`: a card that has
            // nothing to say is a data path still waiting on DAT, while an
            // address space that refuses is an IDMA transfer error.
            let (card_ok, space_ok) = if dpsm.to_host {
                let card_ok = card.read_data(slice) != Data::Ended;
                let space_ok = !card_ok || space.write_bytes(u64::from(at), slice, attrs).is_ok();
                (card_ok, space_ok)
            } else {
                let space_ok = space.read_bytes(u64::from(at), slice, attrs).is_ok();
                let card_ok = !space_ok || card.write_data(slice) != Data::Ended;
                (card_ok, space_ok)
            };
            if !card_ok {
                Self::stalled(regs);
                break;
            }
            if !space_ok {
                Self::finish(regs);
                regs.sta |= STA_IDMATE;
                break;
            }
            at += run as u32;
            in_buffer += run as u32;
            Self::advance(regs, run as u32);
            if double && in_buffer == buffer_bytes {
                regs.sta |= STA_IDMABTC;
                which ^= 1;
                at = regs.idmabase[which];
                in_buffer = 0;
            }
        }
        if double {
            regs.idmactrl = (regs.idmactrl & !IDMA_BACT) | ((which as u32) << 2);
        }
    }

    /// The U5's internal DMA: one buffer at `IDMABASER`, or a linked list of
    /// them (RM0456 §31.5.6).
    ///
    /// In linked-list mode each buffer is `IDMABNDT × 32` bytes. When one is
    /// used up and `IDMALAR.ULA` is set, `IDMABTC` is raised and — if data
    /// remain — the next item is loaded from `IDMABAR + IDMALA`: the new
    /// `IDMALAR`, the new `IDMABASER` and, when the *current* item's `ULS` is
    /// set, the new `IDMABSIZER` (Figure 201's full and compacted
    /// structures). A loaded item whose `ABR` is clear, a list that ends
    /// (`ULA = 0`) with data left, or an item the bus refuses is an IDMA
    /// transfer error, and the transfer stops. The registers are left
    /// holding the last item loaded, as the silicon's are.
    fn run_idma_u5(&self, regs: &mut Regs, card: &SdCard, space: &AddressSpace, attrs: MemAttrs) {
        let Some(dpsm) = regs.dpsm else { return };
        let linked = regs.idmactrl & IDMA_BMODE != 0;
        let buffer_of = |regs: &Regs| {
            ((regs.idmabsize >> IDMABSIZE_SHIFT) & IDMABSIZE_MASK_U5) * IDMABSIZE_UNIT
        };
        let mut buffer_bytes = buffer_of(regs);
        if linked && buffer_bytes == 0 {
            Self::finish(regs);
            regs.sta |= STA_IDMATE;
            return;
        }
        let mut at = regs.idmabase[0];
        let mut in_buffer = 0u32;
        let chunk = dpsm.block.min(dpsm.left).max(1) as usize;
        let mut buf = alloc::vec![0u8; chunk];

        while regs.dpsm.is_some_and(|d| d.left > 0) {
            let dpsm = regs.dpsm.expect("still running");
            let mut run = (dpsm.left as usize).min(chunk);
            if linked {
                run = run.min((buffer_bytes - in_buffer) as usize);
            }
            let slice = &mut buf[..run];
            let (card_ok, space_ok) = if dpsm.to_host {
                let card_ok = card.read_data(slice) != Data::Ended;
                let space_ok = !card_ok || space.write_bytes(u64::from(at), slice, attrs).is_ok();
                (card_ok, space_ok)
            } else {
                let space_ok = space.read_bytes(u64::from(at), slice, attrs).is_ok();
                let card_ok = !space_ok || card.write_data(slice) != Data::Ended;
                (card_ok, space_ok)
            };
            if !card_ok {
                Self::stalled(regs);
                break;
            }
            if !space_ok {
                Self::finish(regs);
                regs.sta |= STA_IDMATE;
                break;
            }
            at = at.wrapping_add(run as u32);
            in_buffer += run as u32;
            Self::advance(regs, run as u32);
            if !linked || in_buffer < buffer_bytes {
                continue;
            }
            // This buffer is used up.
            let running = regs.dpsm.is_some();
            if regs.idmalar & IDMALAR_ULA == 0 {
                if running {
                    // "the linked list ends with ULA = 0 ... and not all SDMMC
                    // data according DATALENGTH has been transfered": stop.
                    Self::finish(regs);
                    regs.sta |= STA_IDMATE;
                }
                break;
            }
            regs.sta |= STA_IDMABTC;
            if !running {
                break;
            }
            let item = u64::from(regs.idmabar.wrapping_add(regs.idmalar & IDMALAR_LA));
            let words = if regs.idmalar & IDMALAR_ULS != 0 {
                3
            } else {
                2
            };
            let mut raw = [0u8; 12];
            if space
                .read_bytes(item, &mut raw[..words * 4], attrs)
                .is_err()
            {
                Self::finish(regs);
                regs.sta |= STA_IDMATE;
                break;
            }
            let word = |i: usize| {
                u32::from_le_bytes([raw[4 * i], raw[4 * i + 1], raw[4 * i + 2], raw[4 * i + 3]])
            };
            regs.idmalar = word(0) & IDMALAR_MASK;
            regs.idmabase[0] = word(1) & !0x3;
            if words == 3 {
                regs.idmabsize = word(2) & (IDMABSIZE_MASK_U5 << IDMABSIZE_SHIFT);
            }
            buffer_bytes = buffer_of(regs);
            if regs.idmalar & IDMALAR_ABR == 0 || buffer_bytes == 0 {
                // "When ABR indicates that the new linked list buffer is not
                // ready, an IDMA transfer error is generated."
                Self::finish(regs);
                regs.sta |= STA_IDMATE;
                break;
            }
            at = regs.idmabase[0];
            in_buffer = 0;
        }
    }

    // -- the register block ------------------------------------------------

    fn read_register(&self, offset: u64, debug: bool) -> u32 {
        if (R_FIFOR..R_FIFOR_END).contains(&offset) {
            return self.read_fifo(debug);
        }
        let busy = self.card_busy();
        let regs = self.regs.lock();
        match offset {
            R_POWER => regs.power,
            R_CLKCR => regs.clkcr,
            R_ARGR => regs.arg,
            R_CMDR => regs.cmd,
            R_RESPCMDR => regs.respcmd,
            R_RESP1R..=R_RESP4R => regs.resp[((offset - R_RESP1R) / 4) as usize],
            R_DTIMER => regs.dtimer,
            R_DLENR => regs.dlen,
            R_DCTRL => regs.dctrl & !DCTRL_FIFORST,
            R_DCNTR => regs.dcount(),
            R_STAR => regs.status(busy),
            // ICR reads back the bits it would clear, which is what the
            // reference manual's reset value and access column say.
            R_ICR => regs.sta & ICR_MASK,
            R_MASKR => regs.mask,
            R_ACKTIMER => regs.acktimer,
            R_IDMACTRLR => regs.idmactrl,
            R_IDMABSIZER => regs.idmabsize,
            R_IDMABASE0R => regs.idmabase[0],
            R_IDMABASE1R if self.variant == Variant::H7 => regs.idmabase[1],
            R_IDMALAR if self.variant == Variant::U5 => regs.idmalar,
            R_IDMABAR if self.variant == Variant::U5 => regs.idmabar,
            // Reserved. Zero, which is what this part answers — and the whole
            // register file is otherwise decoded, so a hole here is a hole in
            // the manual rather than a hole in the model.
            _ => 0,
        }
    }

    /// Pop the FIFO, or peek at it for a debugger.
    ///
    /// The rule this device exists to demonstrate: a debugger reading `FIFOR`
    /// must not consume a word, and must not let the card stream another one in
    /// behind it (`ROADMAP.md` §15, invariant 5).
    fn read_fifo(&self, debug: bool) -> u32 {
        if debug {
            return self.regs.lock().fifo.front().copied().unwrap_or(0);
        }
        let card = self.card();
        let mut regs = self.regs.lock();
        if regs.fifo.is_empty() {
            // A read of an empty receive FIFO while a paced word is still
            // crossing DAT is handed that word. RM0432 does not say what
            // such a read returns; but ST's L4+ and H7 HAL read the SCR's
            // two words on one `RXFIFOE` edge, and the transfer then ends
            // with `DATAEND`, which on a receive needs the FIFO empty
            // (Table 400) — so on the part the second read gets the second
            // word, as here.
            let now = regs.tick;
            if let Some(dpsm) = regs.dpsm.as_mut()
                && dpsm.paced
                && let Phase::Word { at, word } = dpsm.phase
                && at > now
            {
                dpsm.phase = Phase::Word { at: now, word };
                Self::run_paced(&mut regs, card.as_deref(), now);
            }
        }
        let word = regs.fifo.pop_front().unwrap_or(0);
        if let Some(card) = card.as_deref() {
            // Draining made room, so the card streams the next words in. This
            // is what keeps the modelled FIFO exactly sixteen words deep.
            self.pump(&mut regs, card);
        }
        // An unpaced receive whose card has handed over everything ends with
        // the read that empties the FIFO (`advance`).
        if regs.fifo.is_empty()
            && regs
                .dpsm
                .is_some_and(|d| !d.paced && d.to_host && d.left == 0)
        {
            regs.sta |= STA_DATAEND;
            Self::finish(&mut regs);
        }
        word
    }

    fn write_register(&self, offset: u64, value: u32) {
        if (R_FIFOR..R_FIFOR_END).contains(&offset) {
            self.write_fifo(value);
            return;
        }
        let card = self.card();
        let mut regs = self.regs.lock();
        match offset {
            R_POWER => {
                let was_on = regs.powered();
                regs.power = value & POWER_MASK;
                if was_on && !regs.powered() {
                    // Taking the supply away resets the card, which is exactly
                    // what this register is for: a driver that cannot get a
                    // card to answer power-cycles it and starts again.
                    if let Some(card) = card.as_deref() {
                        card.power_cycle();
                    }
                    Self::finish(&mut regs);
                    regs.fifo.clear();
                }
            }
            R_CLKCR => regs.clkcr = value & CLKCR_MASK,
            R_ARGR => regs.arg = value,
            R_CMDR => {
                regs.cmd = value & CMD_MASK;
                if value & CMD_CPSMEN != 0 {
                    if value & CMD_TRANS != 0 && regs.dlen & DLEN_MASK == 0 {
                        // A data command with nothing to move is not sent:
                        // "when DATALENGTH = 0 no data are transfered, when
                        // requested by a CPSMEN and CMDTRANS = 1 also no
                        // command is transfered. DTEN and CPSMEN are cleared
                        // to 0" (RM0433 §55.10.8, RM0432 §54.10.8). The card
                        // hears nothing, so it is not left in a data state
                        // waiting on a transfer that will never start.
                        regs.dctrl &= !DCTRL_DTEN;
                    } else {
                        self.run_command(&mut regs, card.as_deref());
                    }
                }
                // CPSMEN is "written 1 by firmware, and cleared by hardware
                // when the CPSM enters the Idle state" (RM0433 §55.10.4;
                // RM0432 §54.10.4 for the L4+'s copy of this IP). A command
                // completes inside this write, so the CPSM is already back in
                // Idle and the bit must not read back. If it did, the
                // read-modify-write a driver uses to clear CMDTRANS after a
                // data command would carry CPSMEN with it and send the card
                // the same command a second time.
                regs.cmd &= !CMD_CPSMEN;
            }
            R_DTIMER => regs.dtimer = value,
            R_DLENR => regs.dlen = value & DLEN_MASK,
            R_DCTRL => {
                if value & DCTRL_FIFORST != 0 {
                    regs.fifo.clear();
                }
                regs.dctrl = value & DCTRL_MASK & !DCTRL_FIFORST;
                if value & DCTRL_DTEN != 0 && regs.dpsm.is_none() {
                    if let Some(card) = card.as_deref() {
                        self.start_data(&mut regs, card);
                    } else {
                        regs.sta |= STA_DTIMEOUT;
                    }
                }
            }
            R_ICR => regs.sta &= !(value & ICR_MASK),
            R_MASKR => regs.mask = value & MASK_MASK,
            R_ACKTIMER => regs.acktimer = value,
            R_IDMACTRLR => {
                regs.idmactrl = (regs.idmactrl & IDMA_BACT) | (value & IDMA_WRITABLE);
            }
            R_IDMABSIZER => {
                let field = match self.variant {
                    Variant::H7 => IDMABSIZE_MASK,
                    Variant::U5 => IDMABSIZE_MASK_U5,
                };
                regs.idmabsize = value & (field << IDMABSIZE_SHIFT);
            }
            R_IDMABASE0R => regs.idmabase[0] = value & !0x3,
            R_IDMABASE1R if self.variant == Variant::H7 => regs.idmabase[1] = value & !0x3,
            R_IDMALAR if self.variant == Variant::U5 => regs.idmalar = value & IDMALAR_MASK,
            R_IDMABAR if self.variant == Variant::U5 => regs.idmabar = value & !0x3,
            // RESPCMDR, RESPnR, DCNTR and STAR are read-only; reserved words
            // swallow the write. Neither is an error on this bus.
            _ => {}
        }
    }

    fn write_fifo(&self, value: u32) {
        let card = self.card();
        let mut regs = self.regs.lock();
        if regs.dpsm.is_none_or(|d| d.to_host) {
            // Nothing is expecting data. On real silicon the word goes into a
            // FIFO the DPSM will never read, which is indistinguishable from
            // dropping it.
            return;
        }
        if regs.fifo.len() < FIFO_WORDS {
            regs.fifo.push_back(value);
        }
        if let Some(card) = card.as_deref() {
            self.pump(&mut regs, card);
        }
    }
}

// ---------------------------------------------------------------------------
// The bus port
// ---------------------------------------------------------------------------

/// What an address space dispatches to.
struct Port {
    shared: Arc<Shared>,
}

impl fmt::Debug for Port {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Port").finish_non_exhaustive()
    }
}

impl MemOps for Port {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        let res = self.read_access(offset, dst, attrs);
        self.shared.settle();
        res
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        let res = self.write_access(offset, src, attrs);
        self.shared.settle();
        res
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little)
    }
}

impl Port {
    /// [`MemOps::read`], less the note that ends it.
    fn read_access(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        if dst.len() != 4 || !offset.is_multiple_of(4) {
            return Err(BusError::BadAccess);
        }
        if !self.shared.gate.live() {
            // No `RCC_AHB3ENR.SDMMC1EN`, or `SDMMC1RST` standing: the block is
            // not readable and zero is what the bridge returns
            // ([`gate`](super::gate)). A debug read sees the same nothing,
            // because that is what the bus itself answers — and it is also the
            // one read that must not pop the FIFO, which this one cannot.
            dst.fill(0);
            if !attrs.debug {
                // RCC driving `enable` low does not call back into a peripheral
                // — the gate has no hook for it — so the interrupt level
                // settles at the first access afterwards.
                self.shared.refresh_irq();
            }
            return Ok(());
        }
        self.shared.sync(attrs);
        let value = self.shared.read_register(offset, attrs.debug);
        dst.copy_from_slice(&value.to_le_bytes());
        if !attrs.debug {
            self.shared.refresh_irq();
        }
        Ok(())
    }

    /// [`MemOps::write`], less the note that ends it.
    fn write_access(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if src.len() != 4 || !offset.is_multiple_of(4) {
            return Err(BusError::BadAccess);
        }
        if attrs.debug {
            // A debug write would send a command, move a block or clear a
            // status bit; none of those can be made harmless.
            return Err(BusError::BadAccess);
        }
        if !self.shared.gate.live() {
            // Not effective: no command goes out, no FIFO word moves and no
            // IDMA burst is mastered. All three happen inside this call, so
            // dropping it is the whole of stopping them.
            self.shared.refresh_irq();
            return Ok(());
        }
        self.shared.sync(attrs);
        self.shared
            .write_register(offset, u32::from_le_bytes([src[0], src[1], src[2], src[3]]));
        self.shared.refresh_irq();
        Ok(())
    }
}

// ---------------------------------------------------------------------------
// Device
// ---------------------------------------------------------------------------

impl Device for Sdmmc {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // Nothing outward: a `map` statement places the register block and a
        // `wire` statement connects the interrupt.
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        {
            let mut regs = self.shared.regs.lock();
            *regs = Regs::reset_at(regs.tick);
        }
        // The card is its own device and resets itself; this controller must
        // not reach across and do it a second time, because a board reset is
        // delivered to every device exactly once.
        self.shared.refresh_irq();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let regs = self.shared.regs.lock();
        w.write_u32(regs.power)?;
        w.write_u32(regs.clkcr)?;
        w.write_u32(regs.arg)?;
        w.write_u32(regs.cmd)?;
        w.write_u32(regs.respcmd)?;
        for word in regs.resp {
            w.write_u32(word)?;
        }
        w.write_u32(regs.dtimer)?;
        w.write_u32(regs.dlen)?;
        w.write_u32(regs.dctrl)?;
        w.write_u32(regs.acktimer)?;
        w.write_u32(regs.idmactrl)?;
        w.write_u32(regs.idmabsize)?;
        w.write_u32(regs.idmabase[0])?;
        w.write_u32(regs.idmabase[1])?;
        w.write_u32(regs.sta & STA_LATCHED)?;
        w.write_u32(regs.mask)?;
        // A partly-filled FIFO is state: the words in it have already left the
        // card and nothing else holds them.
        w.write_seq_len(regs.fifo.len() as u64)?;
        for word in &regs.fifo {
            w.write_u32(*word)?;
        }
        match regs.dpsm {
            None => w.write_bool(false)?,
            Some(d) => {
                w.write_bool(true)?;
                w.write_bool(d.to_host)?;
                w.write_bool(d.started)?;
                w.write_u32(d.left)?;
                w.write_u32(d.block)?;
                w.write_u32(d.block_left)?;
            }
        }
        // The U5's two linked-list registers follow, and only on a U5: the
        // H7's chunk stays the encoding it always was.
        if self.shared.variant == Variant::U5 {
            w.write_u32(regs.idmalar)?;
            w.write_u32(regs.idmabar)?;
        }
        // v2: the cursor in the clock domain, which the scheduler restores the
        // domain to, and where a paced transfer is on DAT — the word on its
        // way has already left the card and nothing else holds it.
        w.write_u64(regs.tick)?;
        let (paced, phase) = regs
            .dpsm
            .map_or((false, Phase::Waiting), |d| (d.paced, d.phase));
        let (kind, at, word) = match phase {
            Phase::Waiting => (0u8, 0u64, 0u32),
            Phase::Word { at, word } => (1, at, word),
            Phase::Crc { at } => (2, at, 0),
            Phase::Drain => (3, 0, 0),
        };
        w.write_bool(paced)?;
        w.write_u8(kind)?;
        w.write_u64(at)?;
        w.write_u32(word)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut regs = Regs::reset();
        regs.power = r.read_u32()?;
        regs.clkcr = r.read_u32()?;
        regs.arg = r.read_u32()?;
        regs.cmd = r.read_u32()?;
        regs.respcmd = r.read_u32()?;
        for slot in &mut regs.resp {
            *slot = r.read_u32()?;
        }
        regs.dtimer = r.read_u32()?;
        regs.dlen = r.read_u32()?;
        regs.dctrl = r.read_u32()?;
        regs.acktimer = r.read_u32()?;
        regs.idmactrl = r.read_u32()?;
        regs.idmabsize = r.read_u32()?;
        regs.idmabase[0] = r.read_u32()?;
        regs.idmabase[1] = r.read_u32()?;
        regs.sta = r.read_u32()? & STA_LATCHED;
        regs.mask = r.read_u32()?;
        let words = r.read_seq_len(4)?;
        if words > FIFO_WORDS as u64 {
            return Err(Error::State(alloc::format!(
                "the snapshot holds {words} FIFO word(s) and this controller holds {FIFO_WORDS}"
            )));
        }
        for _ in 0..words {
            regs.fifo.push_back(r.read_u32()?);
        }
        regs.dpsm = if r.read_bool()? {
            let to_host = r.read_bool()?;
            let started = r.read_bool()?;
            let left = r.read_u32()?;
            let block = r.read_u32()?;
            let block_left = r.read_u32()?;
            if block == 0 || !block.is_power_of_two() || block_left > block || left == 0 {
                return Err(Error::State(alloc::format!(
                    "a snapshot transfer of {left} byte(s) in {block}-byte blocks is not one this \
                     controller can hold"
                )));
            }
            Some(Dpsm {
                to_host,
                left,
                block,
                block_left,
                started,
                paced: false,
                phase: Phase::Waiting,
            })
        } else {
            None
        };
        if self.shared.variant == Variant::U5 {
            regs.idmalar = r.read_u32()? & IDMALAR_MASK;
            regs.idmabar = r.read_u32()? & !0x3;
        }
        regs.tick = r.read_u64()?;
        let paced = r.read_bool()?;
        let kind = r.read_u8()?;
        let at = r.read_u64()?;
        let word = r.read_u32()?;
        let phase = match kind {
            0 => Phase::Waiting,
            1 => Phase::Word { at, word },
            2 => Phase::Crc { at },
            3 => Phase::Drain,
            other => {
                return Err(Error::State(alloc::format!(
                    "a snapshot SDMMC data phase of {other} is not one this controller has"
                )));
            }
        };
        match regs.dpsm.as_mut() {
            Some(d) if paced && (!self.shared.clocked || !d.to_host) => {
                return Err(Error::State(String::from(
                    "a snapshot paced transfer is not one this controller can hold: it has no \
                     clock, or the transfer is host-to-card",
                )));
            }
            Some(d) => {
                d.paced = paced;
                d.phase = if paced { phase } else { Phase::Waiting };
            }
            None if paced || kind != 0 => {
                return Err(Error::State(String::from(
                    "a snapshot has a paced data phase and no transfer",
                )));
            }
            None => {}
        }
        *self.shared.regs.lock() = regs;
        self.shared.refresh_irq();
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port != pin::IRQ {
            return Err(Error::Config {
                at: String::from(port),
                message: alloc::format!(
                    "an SDMMC controller drives `{}` and nothing else",
                    pin::IRQ
                ),
            });
        }
        self.attach_irq(source);
        Ok(())
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        // `enable` and `reset`, and the controller has no other input: the card
        // reaches it through the socket and the IDMA through the address space,
        // and neither of those is a pin.
        gate::sink(&self.shared, port, sources)
    }

    fn export(&self, which: ExportId) -> Option<Export> {
        // Only the U5's controller sits behind a TZSC.
        (which == TZSC_MASTER && self.shared.variant == Variant::U5)
            .then(|| Export::Opaque(Arc::clone(&self.shared.master) as _))
    }

    fn announce(&self, _port: &str) {
        self.shared.refresh_irq();
    }

    fn is_lazy(&self) -> bool {
        // A paced word lands some number of `SDMMC_CK` periods after the one
        // before it, and the guest's poll of `STAR` is what has to see it.
        self.shared.clocked
    }

    fn current_tick(&self) -> u64 {
        self.shared.tick.load(Ordering::Relaxed)
    }

    fn advance_to(&self, tick: u64) {
        self.shared.advance_to(tick);
    }

    fn next_event_tick(&self) -> Option<u64> {
        self.shared.next_event_tick()
    }

    fn next_read_change_tick(&self) -> Option<u64> {
        self.shared.next_change_tick()
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        // So that an access can be placed where its maker stands.
        handle.read_at_readers();
        self.shared.lazy.attach(handle);
    }

    /// Yes (#219). A catch-up lands the words a paced transfer has reached
    /// into the FIFO, which only a read of the block sees (and a read
    /// catches it up first); anything an interrupt waits on is an event
    /// ([`Shared::publish`]), so `irq` is driven to the level it had. Each
    /// word and block end lands on its own instant however the walk is cut,
    /// and a gated stretch slides the phase by what it crossed. The event
    /// moves only through a register access (caught up and settled through
    /// the link) or a gate edge (caught up and noted first,
    /// `Gated::gate_edge`). IDMA bursts happen inside register writes.
    fn quiet_between_events(&self) -> bool {
        true
    }
}

impl Instance for Sdmmc {
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        // Optional on purpose: a board that only ever uses the FIFO path needs
        // no address space, and requiring one would make every such machine
        // file carry a statement that means nothing. A machine that enables
        // IDMAEN without one is told so through STA.IDMATE, which is the flag
        // the part already has for it.
        if let Some(space) = ctx.space() {
            // Weak: this controller's registers are mapped into that same
            // space, so a strong handle closes a cycle. See `Shared::bus`.
            *self.shared.bus.lock() = Some(Arc::downgrade(space));
            *self.shared.requester.lock() = ctx.requester();
        }
        Ok(())
    }
}

/// The `stm32.sdmmc` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "the STM32H7/U5 SDMMC host controller: the register block, the FIFO and the internal \
              DMA",
    properties: &[
        PropertySpec {
            name: "slot",
            kind: ValueKind::Str,
            required: false,
            summary: "the named card slot this controller drives (default `sd0`)",
        },
        PropertySpec {
            name: "variant",
            kind: ValueKind::Str,
            required: false,
            summary: "`h7` (default: double-buffered IDMA) or `u5` (linked-list IDMA, RM0456 §31)",
        },
    ],
    construct: |props| Ok(Box::new(Sdmmc::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Sdmmc::new(props)?)))
}

/// The upgrade steps for this class's snapshot chunk.
///
/// # v1 -> v2: time
///
/// v2 appends the block's tick and where a paced transfer is on DAT, after
/// everything else (the U5's linked-list registers included). A v1 build had
/// no clock and paced nothing, so the step appends tick zero and an unpaced,
/// waiting phase: a transfer in flight finishes zero-time, as it would have.
///
/// # Errors
///
/// [`Error::State`] if a step is already registered for this class.
pub fn migrations(migrations: &mut crate::core::state::Migrations) -> Result<()> {
    migrations.register(CLASS_NAME, 1, |r, out| {
        let body = r.take(r.remaining())?;
        out.extend_from_slice(body);
        out.write_u64(0)?;
        out.write_bool(false)?;
        out.write_u8(0)?;
        out.write_u64(0)?;
        out.write_u32(0)
    })
}

/// What the validator should know about `stm32.sdmmc`.
#[must_use]
pub fn schema() -> ClassSchema {
    let schema = ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("slot", ValueKind::Str))
        .prop(PropSchema::new("variant", ValueKind::Str).values(Variant::NAMES))
        .port(pin::IRQ, PortDir::Out)
        .region("")
        .region("regs");
    // `RCC_AHB3ENR.SDMMC1EN` and `RCC_AHB3RSTR.SDMMC1RST`.
    gate::ports(schema)
}

#[cfg(test)]
mod tests;
