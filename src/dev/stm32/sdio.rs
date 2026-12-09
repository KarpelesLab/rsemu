//! The STM32 **SDIO** host controller — the F2/F4/F7 block, and the L1/L4's
//! `SDMMC` of the same IP.
//!
//! # Which family, and why a second file
//!
//! **ST's RM0090 (`STM32F405/415`, `F407/417`, `F427/437`, `F429/439`), §31.**
//! [`crate::dev::stm32::sdmmc`] is the *other* one — the H7's SDMMC of RM0433
//! §55 — and its header spends a page on why the two cannot be one model with a
//! `variant` property. Everything it says there is still true, so this file
//! only records what is on the other side of each of those sentences:
//!
//! * **No internal DMA.** This controller is not a bus master and takes no
//!   `space`. Data leaves through the FIFO, either a word at a time under the
//!   CPU or by an **external** DMA2 stream that this block asks for service
//!   with a request line. That line is the [`pin::DMA`] output below, and it is
//!   the reason this file could not be written when `sdmmc.rs` was: there was
//!   no DMA controller to hang it off.
//! * **`SDIO_CMD` has no `CMDTRANS` and no `CMDSTOP`.** Bits 6 and 7 are
//!   `WAITRESP`, so the command state machine never starts the data state
//!   machine: software sets `DCTRL.DTEN` itself, always. A driver written for
//!   the H7 that relies on `CMDTRANS` sets `WAITRESP = 01b` here by accident.
//! * **`WAITRESP = 10b` means *no response*** (RM0090 §31.9.4), where on the
//!   H7 it means "short response, CRC not checked". This is the incompatibility
//!   that costs the most, because it fails *quietly*: a driver that sends
//!   `ACMD41` with `10b` — the right thing on an H7 — gets `CMDSENT`, an
//!   untouched `RESP1` and an OCR of zero, and concludes the card never powered
//!   up. See `Shape::of`, which is four lines and is the whole of it.
//! * **There is no "short, no CRC" encoding at all**, which is why `R3` and
//!   `R4` — whose CRC field is all ones because they carry none (Physical Layer
//!   §4.9.4) — are sent with `WAITRESP = 01b` and come back with
//!   **`CCRCFAIL` instead of `CMDREND`**. That is not a failure, and every
//!   STM32 SD driver clears it and carries on; a model that reported `CMDREND`
//!   would be one whose `ACMD41` loop never terminates on real firmware. See
//!   `Shared::run_command`.
//! * **The FIFO is thirty-two words**, not sixteen, and the half thresholds are
//!   at eight words either way rather than at the midpoint: `TXFIFOHE` means
//!   "at least eight words can be written", `RXFIFOHF` "at least eight words
//!   are in it" (§31.9.11).
//! * **`STA` bits 11 to 21 are a different register.** `CMDACT`, `TXACT` and
//!   `RXACT` sit at 11/12/13 where the H7 has `DABORT`/`DPSMACT`/`CPSMACT`, and
//!   **`TXDAVL` and `RXDAVL` at 20 and 21 exist only here** — the H7 puts
//!   `BUSYD0` and `BUSYD0END` there. `RXDAVL` is what a CPU-driven read loop
//!   polls, so it is the flag a ported driver misses first.
//! * **Every one of `STA`'s twenty-four bits is maskable** (§31.9.13 gives an
//!   `IE` for each, `CMDACTIE` and `RXDAVLIE` included), where the H7 refuses
//!   to let three of them raise an interrupt.
//! * `SDIO_FIFOCNT` (0x48) has no counterpart on the H7 at all.
//!
//! The register block is otherwise the same on the L1 and L4, where the same IP
//! is called `SDMMC1` (ST RM0351 §47). One class covers both; nothing below
//! differs between them.
//!
//! # The DMA request, which is the point of this device
//!
//! [`pin::DMA`] is an **output**, a level, wired in the board file to the input
//! pin of whichever DMA unit the part's request matrix puts this peripheral on:
//!
//! ```text
//!   wire sdio.dma -> dma2.req3     # RM0090 Table 43: DMA2 stream 3, channel 4
//! ```
//!
//! `st.dma` then performs an ordinary bus read or write **at `CPAR`**, which
//! the driver has pointed at this block's `FIFO` aperture, and that access is
//! what moves the word — exactly as on the silicon, where the controller has no
//! data path to the peripheral either. So the whole seam is the line, and the
//! two devices share nothing else. Two things follow that a board must get
//! right, and both are mistakes a machine file can make silently: the SDIO's
//! register block has to be mapped in *the space the DMA controller masters*,
//! not only in the core's, and `CPAR` has to point at the FIFO aperture rather
//! than at `DCTRL`.
//!
//! The level is high while the FIFO can service a beat: a word is in it on a
//! card-to-host transfer, or there is room and words still owed on a
//! host-to-card one, and `DCTRL.DMAEN` is set. It is recomputed and driven
//! after every register access, **including the DMA controller's own** — which
//! is what makes the transfer converge: each beat pops a word, the card streams
//! the next one in behind it, and the line drops on the beat that empties the
//! FIFO for the last time.
//!
//! **Why not the `RXFIFOHF`/`TXFIFOHE` thresholds the manual names.** On the
//! part those exist to amortise a *burst*: ST's own configuration gives the
//! stream `PBURST = INCR4`, so one request buys four words and `DLEN`'s
//! four-word multiple makes the tail come out even. `st.dma` models no
//! bursts — one request buys one beat — so a half-full threshold here would do
//! two things the silicon does not: hold the first beat back for eight words,
//! and strand a tail of fewer than eight that no further request would ever
//! collect. Following `RXDAVL` and FIFO room instead moves the same words, in
//! the same order, at the same points in the stream. When `st.dma` grows
//! bursts, `Regs::dma_request` is the one function to revisit.
//!
//! Nothing outward happens while the register lock is held: both levels are
//! computed under it, the lock is dropped, and only then are the wires driven
//! (`CLAUDE.md`, "Concurrency").
//!
//! # The interrupt
//!
//! One output pin, `irq`, driven from `STA & MASK` reduced to a level, with no
//! interrupt number anywhere in this file — the argument is
//! [`crate::dev::stm32::sdmmc`]'s and it is unchanged. On an F407 the board
//! writes `wire sdio.irq -> cpu.irq49`, 49 being SDIO's position in RM0090
//! Table 62.
//!
//! # The clock gate
//!
//! Two *inputs* arrive from the reset and clock controller — `enable`, which on
//! an F4 is **`RCC_APB2ENR` bit 11, `SDIOEN`**, and `reset`, which is
//! `RCC_APB2RSTR` bit 11, `SDIORST` (RM0090 §7.3.10–§7.3.15 for the enable
//! registers; the bit position is the peripheral's slot in `APB2`, and it is
//! the same one in both). On an L4, where this IP is called `SDMMC1`, the pair
//! is `RCC_APB2ENR.SDMMC1EN` and `RCC_APB2RSTR.SDMMC1RST` — a different bit,
//! which is the board file's business rather than this device's.
//!
//! ```text
//!   wire rcc.apb2en11  -> sdio.enable
//!   wire rcc.apb2rst11 -> sdio.reset
//! ```
//!
//! A board draws them or it does not; an **undrawn `enable` leaves the
//! controller clocked**, so no machine file written before the gate changes
//! behaviour. [`gate`] has the rules and what a gated block does.
//!
//! # Time
//!
//! A command completes inside the write to `CMD`, as in the H7 model. The data
//! path is where time can be seen, and only on one of its four shapes.
//!
//! **A polled card-to-host transfer is paced by `SDIO_CK`.** The board gives
//! the block its clock (`clock = hse * 6`, the 48 MHz `SDIOCLK`/SDMMC kernel
//! clock), and must: the block is lazily advanced, so a machine file without
//! a `clock` on it does not build. RM0351 Rev 11 §45.3.1 has the DPSM move data from DAT into
//! the FIFO at the card clock, and §45.8.10 has `DCOUNT` count down "as data
//! is transferred" until it reaches zero and `DATAEND` sets; RM0090 §31.4.3 and
//! §31.9.8 say the same. So here each word lands in the FIFO `32 / width` bit
//! periods after the one before it (a start bit before a block's first), a
//! bit period being `CLKCR.CLKDIV + 2` ticks of `SDIOCLK` (one with `BYPASS`);
//! `DCOUNT` and `FIFOCNT` follow the words as they land; and a block's
//! `DBCKEND` — and the last block's `DATAEND` — latch only once its CRC16 and
//! end bit have crossed too, seventeen bit periods after its last word. A
//! driver that polls `STA` until `DBCKEND`, reading the FIFO whenever
//! `RXDAVL` says to — ST's L4 HAL reads the SCR (`ACMD51`) exactly so — sees
//! the words before the flags, as it does on the part.
//!
//! A full FIFO holds the card's clock rather than overrunning, which is what
//! `CLKCR.HWFC_EN` does on the part: the next word lands when the guest makes
//! room. `RXOVERR` therefore stays unreachable.
//!
//! The other three shapes are still **zero** time: a transfer started with
//! `DMAEN` set (whoever drains the FIFO is the stream, and the request line
//! converges as the module note on DMA says), any host-to-card transfer, and
//! every transfer on a block a test builds with no clock
//! ([`Sdio::with_slot`]). There the FIFO is paced by
//! whoever drains or fills it, so its occupancy is always the real depth of a
//! real thirty-two-word FIFO, and `TXUNDERR` and `RXOVERR` are unreachable:
//! the card only moves a word when somebody asks for one. A driver that
//! reads the FIFO arbitrarily slowly loses nothing here and would lose
//! nothing on the part either — the card stops clocking DAT when the FIFO
//! fills.
//!
//! The paced path is [lazily advanced](crate::core::sched): the scheduler
//! catches the block up before an access is answered, and an event is
//! published for the next word or CRC only when something outside a read
//! has to see it — an interrupt enabled in `MASK`, or `DMAEN`. Not modelled:
//! the card's access time before its first block (`NAC`), `CLKCR.CLKEN`,
//! `PWRSAV` and `NEGEDGE`.
//!
//! `DTIMER` is the exception, because one value of it *is* distinguishable
//! without a clock: **zero**. The data timeout counter is loaded from `DTIMER`
//! when the DPSM starts waiting on DAT (§31.9.6), so a driver that arms a
//! transfer having never programmed `DTIMER` gets `DTIMEOUT` immediately and no
//! data — which is the mistake the register exists to catch and the one a model
//! that ignored it would hide. Any non-zero value is "long enough", and a card
//! that goes quiet part way through is what raises `DTIMEOUT` otherwise.
//!
//! # Sources
//!
//! * **ST, RM0090** rev 21, §31 "Secure digital input/output interface (SDIO)":
//!   the register map of §31.9, the command and data state machines of §31.4,
//!   the FIFO of §31.4.4 and the status flags of §31.9.11. Table 43 for which
//!   DMA stream carries the request and Table 62 for the vector position — both
//!   facts about the part, so both live in the board file.
//! * **ST, RM0351** for the L4's `SDMMC1`, §47, which is the same block.
//! * The SD Association's *Physical Layer Simplified Specification* for what
//!   the other end of the link does — but only through [`crate::dev::sd`],
//!   never here. There is not one SD command index in this file.
//!
//! No emulator source of any licence was consulted, and no operating system's
//! MMC subsystem was read.

use alloc::boxed::Box;
use alloc::collections::VecDeque;
use alloc::string::{String, ToString};
use alloc::sync::Arc;
use core::fmt;

use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::{LazyHandle, LazyLink};
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU64, LockRank, Mutex, Ordering};
use crate::core::value::{Endian, Width};
use crate::core::wire::{DmaPeripheral, Level, WireId, WireSource};
use crate::dev::sd::card::{Data, Reply, SdCard};
use crate::dev::sd::slots::{self, Slot};
use crate::dev::stm32::gate::{self, ClockGate, Gated};
use crate::machine::realize::Instance;
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "stm32.sdio";

/// The snapshot chunk version. Bump with the encoding, never on its own.
///
/// v2 appends the block's tick and where a paced transfer is on DAT
/// ([`migrations`] has the step from v1).
const STATE_VERSION: u32 = 2;

/// No deadline: nothing is crossing DAT on a paced transfer.
const NO_DEADLINE: u64 = u64::MAX;

/// Bit periods a block's tail takes on DAT once its data is across: the CRC16
/// and the end bit (RM0090 §31.4.3, RM0351 §45.3.1).
const CRC_END_BITS: u64 = 17;

/// How many bytes of address space the register block occupies.
///
/// The 1 KiB aperture an STM32 peripheral gets in the memory map. Only the
/// first 0x100 bytes decode to anything; the rest reads zero, which is what a
/// reserved word on this part does.
pub const REGISTER_BYTES: u64 = 0x400;

/// How many 32-bit words the data FIFO holds. **Thirty-two** here, sixteen on
/// the H7 (RM0090 §31.4.4).
pub const FIFO_WORDS: usize = 32;

/// The occupancy either half-threshold flag is measured against.
///
/// Eight words, and it is eight rather than half the depth: `TXFIFOHE` is "at
/// least 8 words can be written into the FIFO" and `RXFIFOHF` is "at least 8
/// words are in the FIFO" (§31.9.11). On a thirty-two-word FIFO that is a
/// quarter and a quarter, not the midpoint the names suggest.
const HALF_WORDS: usize = 8;

/// Where this controller's register lock sits in the ranked order.
///
/// The same rung [`crate::dev::stm32::sdmmc`] uses, and for the same reason:
/// the lock **is** held across the call into the card, because moving a block
/// is one step and dropping the lock half way would let a second access see a
/// half-updated `DCOUNT`. The ladder is written out on
/// [`crate::dev::sd::slots::SLOT_RANK`].
pub const REGISTER_RANK: LockRank = LockRank::new(0x4d00);

/// The rank of this controller's two output cells.
///
/// Above the register lock, and taken only after it has been dropped: both
/// wires are driven from outside every critical section.
const CELL_RANK: LockRank = LockRank::new(0x4f00);

/// The pin names a machine description wires.
pub mod pin {
    /// The interrupt request the NVIC sees: `STA & MASK` reduced to a level.
    pub const IRQ: &str = "irq";
    /// The DMA request: high while the FIFO wants service and `DMAEN` is set.
    ///
    /// Wired to one of a DMA controller's `req` inputs. See the module note.
    pub const DMA: &str = "dma";
}

// ---------------------------------------------------------------------------
// The register map (RM0090 §31.9)
// ---------------------------------------------------------------------------

const R_POWER: u64 = 0x00;
const R_CLKCR: u64 = 0x04;
const R_ARG: u64 = 0x08;
const R_CMD: u64 = 0x0c;
const R_RESPCMD: u64 = 0x10;
const R_RESP1: u64 = 0x14;
const R_RESP4: u64 = 0x20;
const R_DTIMER: u64 = 0x24;
const R_DLEN: u64 = 0x28;
const R_DCTRL: u64 = 0x2c;
const R_DCOUNT: u64 = 0x30;
const R_STA: u64 = 0x34;
const R_ICR: u64 = 0x38;
const R_MASK: u64 = 0x3c;
const R_FIFOCNT: u64 = 0x48;
const R_FIFO: u64 = 0x80;
const R_FIFO_END: u64 = R_FIFO + (FIFO_WORDS as u64) * 4;

// -- POWER (§31.9.1) --------------------------------------------------------

/// `POWER` bits 1:0, which is everything the register has.
const POWER_PWRCTRL: u32 = 0x3;
/// The `PWRCTRL` encoding for "power on". `01b` is reserved and `10b` is the
/// power-up state in which the clock is not yet running.
const POWER_ON: u32 = 0x3;

// -- CLKCR (§31.9.2) --------------------------------------------------------

/// `CLKCR` bits 7:0, the clock divider. Eight bits here; ten on the H7.
const CLKCR_CLKDIV: u32 = 0xff;
/// `CLKCR` bit 10, `BYPASS`: `SDIO_CK` is `SDIOCLK` itself.
const CLKCR_BYPASS: u32 = 1 << 10;
/// `CLKCR` bits 12:11, the data bus width.
const CLKCR_WIDBUS_SHIFT: u32 = 11;
const CLKCR_WIDBUS_MASK: u32 = 0x3;
/// Everything `CLKCR` defines, up to `HWFC_EN` at 14.
const CLKCR_MASK: u32 = 0x7fff;

// -- CMD (§31.9.4) ----------------------------------------------------------

/// `CMD` bits 5:0, the command index.
const CMD_INDEX: u32 = 0x3f;
/// `CMD` bits 7:6, how long a response to wait for.
///
/// **Where the H7 puts `CMDTRANS` and `CMDSTOP`.** The named incompatibility.
const CMD_WAITRESP_SHIFT: u32 = 6;
const CMD_WAITRESP_MASK: u32 = 0x3;
/// `CMD` bit 10: enable the command state machine.
///
/// Unlike the H7/L4+ `SDMMC` (`sdmmc.rs`), this IP's manuals give the bit no
/// hardware clear — RM0090 §31.9.4 and RM0351 Rev 11 §45.8.4 say only "if
/// this bit is set, the CPSM is enabled" — so it reads back as written. The
/// newer IP's "cleared by hardware when the CPSM enters the Idle state" is not
/// carried over here on purpose.
const CMD_CPSMEN: u32 = 1 << 10;
/// Everything `CMD` defines, up to `CE-ATACMD` at 14.
const CMD_MASK: u32 = 0x7fff;

/// `WAITRESP = 00b`: no response, and `CMDSENT` when the command is out.
pub const WAITRESP_NONE: u32 = 0b00;
/// `WAITRESP = 01b`: a 48-bit response.
///
/// The *only* short encoding this block has, which is why `R3` and `R4` are
/// sent with it and answered with `CCRCFAIL` — see the module note.
pub const WAITRESP_SHORT: u32 = 0b01;
/// `WAITRESP = 10b`: **no response**, identically to `00b` (§31.9.4).
///
/// On the H7 this encoding means "short response, CRC not checked". A driver
/// carrying that assumption across families is told nothing and reads zero out
/// of `RESP1`.
pub const WAITRESP_NONE_ALT: u32 = 0b10;
/// `WAITRESP = 11b`: a 136-bit response.
pub const WAITRESP_LONG: u32 = 0b11;

/// How many bits the command state machine waits for.
///
/// Four encodings, three shapes, and **two of the four mean nothing at all** —
/// which is the difference from the H7 in the only form that matters.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Shape {
    /// Nothing. The CPSM reports `CMDSENT` and hears whatever the card said as
    /// silence.
    None,
    /// 48 bits.
    Short,
    /// 136 bits.
    Long,
}

impl Shape {
    fn of(waitresp: u32) -> Shape {
        match waitresp & CMD_WAITRESP_MASK {
            // `10b` lands here, not on `Short`. RM0090 §31.9.4's WAITRESP
            // table: "00: No response, expect CMDSENT flag / 01: Short
            // response, expect CMDREND or CCRCFAIL flag / 10: No response,
            // expect CMDSENT flag / 11: Long response, expect CMDREND or
            // CCRCFAIL flag".
            WAITRESP_NONE | WAITRESP_NONE_ALT => Shape::None,
            WAITRESP_SHORT => Shape::Short,
            _ => Shape::Long,
        }
    }
}

// -- DCTRL (§31.9.9) --------------------------------------------------------

/// `DCTRL` bit 0: enable the data state machine.
const DCTRL_DTEN: u32 = 1 << 0;
/// `DCTRL` bit 1: `0` is controller to card, `1` is card to controller.
const DCTRL_DTDIR: u32 = 1 << 1;
/// `DCTRL` bit 2: `0` is block, `1` is stream or multibyte.
const DCTRL_DTMODE: u32 = 1 << 2;
/// `DCTRL` bit 3: the DMA request output is enabled.
const DCTRL_DMAEN: u32 = 1 << 3;
/// `DCTRL` bits 7:4, the base-two logarithm of the block size.
const DCTRL_DBLOCKSIZE_SHIFT: u32 = 4;
const DCTRL_DBLOCKSIZE_MASK: u32 = 0xf;
/// Everything `DCTRL` defines, up to `SDIOEN` at 11.
const DCTRL_MASK: u32 = 0x0fff;

/// `DLEN` bits 24:0.
const DLEN_MASK: u32 = 0x01ff_ffff;

// -- STA / ICR / MASK (§31.9.11 to §31.9.13) --------------------------------

/// Command response CRC failed. Also what a CRC-less `R3` looks like.
const STA_CCRCFAIL: u32 = 1 << 0;
/// Data block CRC failed.
const STA_DCRCFAIL: u32 = 1 << 1;
/// Command response timeout: 64 `SDIO_CK` with nothing on CMD.
const STA_CTIMEOUT: u32 = 1 << 2;
/// Data timeout: `DTIMER` elapsed with nothing on DAT.
const STA_DTIMEOUT: u32 = 1 << 3;
/// Transmit FIFO underrun.
const STA_TXUNDERR: u32 = 1 << 4;
/// Receive FIFO overrun.
const STA_RXOVERR: u32 = 1 << 5;
/// Command response received, CRC passed.
const STA_CMDREND: u32 = 1 << 6;
/// Command sent, no response required.
const STA_CMDSENT: u32 = 1 << 7;
/// Data end: `DCOUNT` reached zero.
const STA_DATAEND: u32 = 1 << 8;
/// A start bit was not seen on every data line in wide-bus mode.
const STA_STBITERR: u32 = 1 << 9;
/// Data block sent or received, CRC passed.
const STA_DBCKEND: u32 = 1 << 10;
/// The command state machine is running. Read-only, not clearable.
///
/// **Bit 11**, where the H7 has `DABORT`.
const STA_CMDACT: u32 = 1 << 11;
/// The data state machine is transmitting. Read-only.
const STA_TXACT: u32 = 1 << 12;
/// The data state machine is receiving. Read-only.
const STA_RXACT: u32 = 1 << 13;
/// At least [`HALF_WORDS`] words can be written into the FIFO.
const STA_TXFIFOHE: u32 = 1 << 14;
/// At least [`HALF_WORDS`] words are in the FIFO.
const STA_RXFIFOHF: u32 = 1 << 15;
/// The transmit FIFO is full.
const STA_TXFIFOF: u32 = 1 << 16;
/// The receive FIFO is full.
const STA_RXFIFOF: u32 = 1 << 17;
/// The transmit FIFO is empty.
const STA_TXFIFOE: u32 = 1 << 18;
/// The receive FIFO is empty.
const STA_RXFIFOE: u32 = 1 << 19;
/// Data available in the transmit FIFO. **No counterpart on the H7.**
const STA_TXDAVL: u32 = 1 << 20;
/// Data available in the receive FIFO.
///
/// **No counterpart on the H7**, and the flag a CPU-driven read loop polls.
const STA_RXDAVL: u32 = 1 << 21;
/// An SD I/O interrupt arrived on DAT1.
const STA_SDIOIT: u32 = 1 << 22;
/// A CE-ATA command completion signal was received.
const STA_CEATAEND: u32 = 1 << 23;

/// The bits `ICR` clears (§31.9.12). Everything else in `STA` is computed.
const ICR_MASK: u32 = STA_CCRCFAIL
    | STA_DCRCFAIL
    | STA_CTIMEOUT
    | STA_DTIMEOUT
    | STA_TXUNDERR
    | STA_RXOVERR
    | STA_CMDREND
    | STA_CMDSENT
    | STA_DATAEND
    | STA_STBITERR
    | STA_DBCKEND
    | STA_SDIOIT
    | STA_CEATAEND;

/// The bits that live in the latch rather than being derived.
const STA_LATCHED: u32 = ICR_MASK;

/// The bits computed on every read from the FIFO's occupancy and the two state
/// machines, rather than latched.
const STA_DERIVED: u32 = STA_CMDACT
    | STA_TXACT
    | STA_RXACT
    | STA_TXFIFOHE
    | STA_RXFIFOHF
    | STA_TXFIFOF
    | STA_RXFIFOF
    | STA_TXFIFOE
    | STA_RXFIFOE
    | STA_TXDAVL
    | STA_RXDAVL;

// A bit is one or the other and never both, and between them they are the whole
// of the twenty-four `STA` defines. A typo in a shift is the one way this goes
// wrong silently, so it is checked at compile time.
const _: () = assert!(STA_LATCHED & STA_DERIVED == 0);
const _: () = assert!(STA_LATCHED | STA_DERIVED == 0x00ff_ffff);

/// Everything `MASK` can enable.
///
/// **All twenty-four**, which is a real difference from the H7 rather than a
/// simplification: §31.9.13 gives `SDIO_MASK` an interrupt-enable bit for every
/// `STA` bit, `CMDACTIE`, `TXACTIE`, `RXACTIE`, `TXFIFOFIE` and `RXDAVLIE`
/// included. The H7 refuses three of them.
const MASK_MASK: u32 = STA_LATCHED | STA_DERIVED;

// ---------------------------------------------------------------------------
// State
// ---------------------------------------------------------------------------

/// Where a paced card-to-host transfer is on the DAT lines.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Phase {
    /// Nothing on DAT: the card has not started sending (on this block the
    /// DPSM is armed before the command goes out), or the transfer is not
    /// paced.
    Waiting,
    /// `word` is crossing the bus and lands in the FIFO at tick `at`.
    Word { at: u64, word: u32 },
    /// A block's CRC and end bit are crossing; `DBCKEND` latches at `at`.
    Crc { at: u64 },
}

impl Phase {
    /// The tick the phase ends at, if it is one that ends with time.
    const fn deadline(self) -> Option<u64> {
        match self {
            Phase::Waiting => None,
            Phase::Word { at, .. } | Phase::Crc { at } => Some(at),
        }
    }

    /// The same phase, `ticks` later: the clock was gated meanwhile.
    const fn later(self, ticks: u64) -> Phase {
        match self {
            Phase::Waiting => Phase::Waiting,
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
    /// Stream or multibyte rather than block, from `DCTRL.DTMODE`. There are no
    /// block boundaries in that mode, so there is no `DBCKEND`.
    stream: bool,
    /// Bytes the card still owes the FIFO, or still expects from it. This is
    /// `DCOUNT`.
    left: u32,
    /// The block size the transfer is counted in.
    block: u32,
    /// Bytes left in the block being moved, for `DBCKEND`.
    block_left: u32,
    /// Whether any byte has moved yet.
    ///
    /// The DPSM is armed before the command is sent on this block — always,
    /// because there is no `CMDTRANS` — and on real silicon it simply waits on
    /// DAT. So a card with nothing to give is "not yet", while a card that
    /// stops mid-transfer is a data timeout, and this is what tells them apart.
    started: bool,
    /// Whether the data crosses DAT at `SDIO_CK` (the module's *Time*): a
    /// card-to-host transfer started without `DMAEN` on a clocked block.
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
    /// The latched half of `STA`. The rest is computed.
    sta: u32,
    mask: u32,
    /// The data FIFO, oldest word first.
    fifo: VecDeque<u32>,
    /// The transfer in flight, if any.
    dpsm: Option<Dpsm>,
    /// Where the block has advanced to in its clock domain (`SDIOCLK`).
    /// Always zero on a block with no `clock`.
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
            sta: 0,
            mask: 0,
            fifo: VecDeque::with_capacity(FIFO_WORDS),
            dpsm: None,
            tick: 0,
        }
    }

    /// The reset state, at `tick`: the cursor in the clock domain is not
    /// architectural state, and the domain does not rewind because a block on
    /// it was reset.
    fn reset_at(tick: u64) -> Regs {
        let mut regs = Regs::reset();
        regs.tick = tick;
        regs
    }

    /// Ticks of `SDIOCLK` per `SDIO_CK` period: `CLKDIV + 2`, or one with
    /// `BYPASS` (RM0090 §31.9.2, RM0351 §45.8.2).
    fn bit_ticks(&self) -> u64 {
        if self.clkcr & CLKCR_BYPASS != 0 {
            1
        } else {
            u64::from(self.clkcr & CLKCR_CLKDIV) + 2
        }
    }

    /// Ticks one 32-bit word takes on the DAT lines `WIDBUS` selects.
    fn word_ticks(&self) -> u64 {
        let lines = match (self.clkcr >> CLKCR_WIDBUS_SHIFT) & CLKCR_WIDBUS_MASK {
            0b01 => 4,
            0b10 => 8,
            _ => 1,
        };
        self.bit_ticks() * (32 / lines)
    }

    /// When a paced transfer next changes on its own, strictly after `tick`.
    ///
    /// A word that is due but held back by a full FIFO waits for a read, not
    /// for time, so it has no deadline.
    fn next_change(&self) -> Option<u64> {
        let dpsm = self.dpsm.filter(|d| d.paced)?;
        let at = dpsm.phase.deadline()?;
        (at > self.tick).then_some(at)
    }

    fn powered(&self) -> bool {
        self.power & POWER_PWRCTRL == POWER_ON
    }

    /// `STA` as a guest reads it: the latch, plus the eleven derived bits.
    ///
    /// The FIFO is **one** FIFO on the die, so the transmit and receive views of
    /// its occupancy come off the same counter and both are meaningful
    /// whichever way the transfer is going. A model that gated them on
    /// direction would report `RXFIFOE` as clear during a write, which no part
    /// does.
    fn status(&self) -> u32 {
        let mut sta = self.sta & STA_LATCHED;
        let level = self.fifo.len();
        if level == 0 {
            sta |= STA_TXFIFOE | STA_RXFIFOE;
        } else {
            sta |= STA_TXDAVL | STA_RXDAVL;
        }
        if level >= FIFO_WORDS {
            sta |= STA_TXFIFOF | STA_RXFIFOF;
        }
        if level >= HALF_WORDS {
            sta |= STA_RXFIFOHF;
        }
        if FIFO_WORDS - level >= HALF_WORDS {
            sta |= STA_TXFIFOHE;
        }
        if let Some(dpsm) = self.dpsm {
            sta |= if dpsm.to_host { STA_RXACT } else { STA_TXACT };
        }
        // CMDACT is never set: a command completes inside the write to CMD.
        sta
    }

    /// `DCOUNT`: bytes the card has not yet handed over, or taken.
    fn dcount(&self) -> u32 {
        self.dpsm.map_or(0, |d| d.left)
    }

    /// `FIFOCNT`: words that have still to pass through the FIFO *port*.
    ///
    /// §31.9.14 — "remaining number of words to be written to or read from the
    /// FIFO", loaded from `DLEN` when `DTEN` is set. It is not `DCOUNT / 4`: on
    /// a read the words already streamed into the FIFO still have to be read
    /// out of it, and on a write the words already in it have already been
    /// written into it. A data length that is not a multiple of four counts its
    /// last one to three bytes as a whole word, which the manual says in as
    /// many words and [`u32::div_ceil`] does here.
    fn fifocnt(&self) -> u32 {
        let Some(dpsm) = self.dpsm else { return 0 };
        let words = dpsm.left.div_ceil(4);
        let held = self.fifo.len() as u32;
        if dpsm.to_host {
            words + held
        } else {
            words.saturating_sub(held)
        }
    }

    /// Whether the DMA request line wants service.
    ///
    /// See the module note on why this follows `RXDAVL` and FIFO room rather
    /// than the `RXFIFOHF`/`TXFIFOHE` thresholds the manual names.
    ///
    /// The direction comes from `DCTRL.DTDIR` and not from the transfer,
    /// because the receiving case **outlives** it: `DCOUNT` reaching zero means
    /// the *card* has finished, and at that moment the last words of the block
    /// are still in the FIFO with nobody but the DMA to collect them. A request
    /// that went down with the DPSM would strand them — thirty-two words of a
    /// 128-word block, which is exactly the shape of a driver bug report that
    /// says "the last part of every read is garbage".
    fn dma_request(&self) -> bool {
        if self.dctrl & DCTRL_DMAEN == 0 {
            return false;
        }
        if self.dctrl & DCTRL_DTDIR != 0 {
            !self.fifo.is_empty()
        } else {
            self.dpsm.is_some() && self.fifo.len() < FIFO_WORDS && self.fifocnt() > 0
        }
    }
}

// ---------------------------------------------------------------------------
// The device
// ---------------------------------------------------------------------------

/// The STM32 SDIO host controller.
pub struct Sdio {
    shared: Arc<Shared>,
    region: RegionRef,
}

impl fmt::Debug for Sdio {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Sdio")
            .field("slot", &self.shared.slot_name)
            .finish_non_exhaustive()
    }
}

/// The peripheral-as-flow-controller half of the DMA seam.
///
/// The *data* never travels through this trait: a stream beat is an ordinary
/// bus read or write at `CPAR`, which is `SDIO_FIFO`, so `dma_read` and
/// `dma_write` are unreachable here and say so rather than inventing a byte.
/// What the controller needs from this side is the two questions a wire cannot
/// answer between beats — whether service is still wanted, and whether the item
/// about to move is the **card's** last.
///
/// `dma_last` is what makes `SxCR.PFCTRL` work, and it is the case ST's own F4
/// SD driver arms: `NDTR` is then a maximum and the peripheral ends the
/// transfer. Note it is deliberately *not* derived from the DPSM — `DCOUNT`
/// reaching zero means the **card** has finished while the last words are still
/// in the FIFO, so a last-item signal taken from the DPSM would cut a block
/// short by up to thirty-two words with `DATAEND` set. It is the FIFO holding
/// exactly one word, on a card-to-host transfer whose card has no more to give.
impl DmaPeripheral for Shared {
    fn dma_read(&self, _terminal: bool) -> u8 {
        unreachable!("an SDIO stream beat is a bus read at CPAR, not a trait call")
    }

    fn dma_write(&self, _byte: u8, _terminal: bool) {
        unreachable!("an SDIO stream beat is a bus write at CPAR, not a trait call")
    }

    fn dma_ready(&self) -> bool {
        // An unclocked controller asks for nothing: the DPSM is not running,
        // so there is no beat for the stream to service. Asked here as well as
        // at the wire, because `SxCR.PFCTRL` makes this the question the
        // controller puts instead of sampling the level.
        if !self.gate.live() {
            return false;
        }
        self.regs.lock().dma_request()
    }

    fn dma_last(&self) -> bool {
        if !self.gate.live() {
            return false;
        }
        let regs = self.regs.lock();
        regs.dctrl & DCTRL_DTDIR != 0
            && regs.dpsm.is_none_or(|dpsm| dpsm.left == 0)
            && regs.fifo.len() == 1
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
    /// The DMA request output, once a `wire` statement connects it.
    ///
    /// Legitimately `None` forever on a board that only ever uses the CPU path,
    /// which is why nothing here refuses `DMAEN` when nobody is listening: on
    /// the part the pin is bonded to a DMA controller that may simply not be
    /// enabled, and the symptom is the one the silicon gives — a transfer that
    /// never advances.
    drq: Mutex<Option<WireSource>>,
    /// `RCC_APB2ENR.SDIOEN` and `RCC_APB2RSTR.SDIORST`, as a board's wires
    /// deliver them. Wiring rather than chip state, so it sits beside `regs`
    /// and not in it.
    gate: ClockGate,
    /// Whether the board gave the block a `clock`, and so whether a polled
    /// card-to-host transfer is paced by `SDIO_CK`. Construction, not state.
    clocked: bool,
    /// The catch-up handle the access paths sync through.
    lazy: LazyLink,
    /// [`Regs::tick`], republished on every change: the scheduler asks
    /// [`Device::current_tick`] holding a leaf lock, so it may take none.
    tick: AtomicU64,
    /// [`Regs::next_change`], or [`NO_DEADLINE`]. Same no-lock rule.
    next_change: AtomicU64,
    /// [`Shared::next_change`] when something other than a read has to see
    /// the change at its instant — an interrupt enabled in `MASK`, or the DMA
    /// request — and [`NO_DEADLINE`] otherwise. Same no-lock rule.
    next_event: AtomicU64,
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Shared")
            .field("slot", &self.slot_name)
            .finish_non_exhaustive()
    }
}

impl Sdio {
    /// Validate `props` and allocate the controller.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if a property is missing or of the wrong kind.
    pub fn new(props: &Props) -> Result<Sdio> {
        let mut r = props.reader();
        let slot_name = r.or_str("slot", crate::dev::sd::DEFAULT_SLOT)?.to_string();
        r.finish()?;
        // Built from a machine file, the block is always clocked: it is lazily
        // advanced, so the builder requires its `clock` (the module's
        // *Time*). The resolver consumes `clock` itself; it never reaches
        // `props`, which is why this is not a test of the property.
        // Acquiring the socket is allocation, not an outward action: the card
        // may not have been constructed yet, and whichever end runs first
        // creates the rendezvous (`core::hosts`).
        let slot = slots::attach(props, &slot_name)?;
        Ok(Sdio::with_slot_clocked(slot, slot_name, true))
    }

    /// Build a controller around a socket that already exists, with no clock:
    /// every transfer is zero time. Only a test builds one so.
    #[must_use]
    pub fn with_slot(slot: Arc<Slot>, slot_name: String) -> Sdio {
        Sdio::with_slot_clocked(slot, slot_name, false)
    }

    /// Build a controller around a socket that already exists; `clocked`
    /// paces a polled card-to-host transfer by `SDIO_CK`, in ticks of the
    /// domain the scheduler (or a test, through [`Device::advance_to`])
    /// advances it in.
    #[must_use]
    pub fn with_slot_clocked(slot: Arc<Slot>, slot_name: String, clocked: bool) -> Sdio {
        let shared = Arc::new(Shared {
            regs: Mutex::with_rank(REGISTER_RANK, Regs::reset()),
            slot,
            slot_name,
            irq: Mutex::with_rank(CELL_RANK, None),
            drq: Mutex::with_rank(CELL_RANK, None),
            gate: ClockGate::new(),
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
        Sdio { shared, region }
    }

    /// The socket this controller is wired to.
    #[must_use]
    pub fn slot(&self) -> &Arc<Slot> {
        &self.shared.slot
    }

    /// Connect the interrupt request line.
    pub fn attach_irq(&self, source: WireSource) {
        *self.shared.irq.lock() = Some(source);
        self.shared.refresh_outputs();
    }

    /// Connect the DMA request line.
    pub fn attach_drq(&self, source: WireSource) {
        *self.shared.drq.lock() = Some(source);
        self.shared.refresh_outputs();
    }

    /// `STA` as a guest would read it, without disturbing anything.
    #[must_use]
    pub fn status(&self) -> u32 {
        self.shared.regs.lock().status()
    }

    /// `CLKCR.CLKDIV`: the divider from `SDIOCLK` to `SDIO_CK`.
    ///
    /// On a block with a `clock` it sets how fast a polled card-to-host
    /// transfer crosses DAT (the module note on time); otherwise it is only
    /// stored. It is read back, so a driver that programs it and checks sees
    /// what it wrote.
    #[must_use]
    pub fn clock_divider(&self) -> u32 {
        self.shared.regs.lock().clkcr & CLKCR_CLKDIV
    }

    /// How many data lines `CLKCR.WIDBUS` selects: 1, 4 or 8.
    ///
    /// The card learns its own width from `ACMD6` and not from here, so this is
    /// what the *controller* thinks — which is the half a driver can get wrong
    /// on its own.
    #[must_use]
    pub fn bus_width(&self) -> u32 {
        match (self.shared.regs.lock().clkcr >> CLKCR_WIDBUS_SHIFT) & CLKCR_WIDBUS_MASK {
            0b01 => 4,
            0b10 => 8,
            // `11b` is reserved; the block behaves as if one line were
            // selected, which is also the reset value's behaviour.
            _ => 1,
        }
    }

    /// Whether the DMA request line is currently asking for service.
    ///
    /// The *line*, so a gated controller answers false however full the FIFO
    /// is. The accessors above report register content instead and are
    /// deliberately not gated: they are a harness looking inside the chip
    /// rather than a guest looking at it through the bridge.
    #[must_use]
    pub fn dma_requesting(&self) -> bool {
        self.shared.gate.live() && self.shared.regs.lock().dma_request()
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
        // `RCC_APB2RSTR.SDIORST`: the register block, the FIFO and the DPSM go
        // back to their reset values and the two outputs follow. The **card**
        // does not — it is its own device on the other side of the socket, and
        // pulling the controller's reset line is not a `POWER` cycle. That is
        // the line `Device::reset` draws, for the same reason.
        {
            let mut regs = self.regs.lock();
            *regs = Regs::reset_at(regs.tick);
        }
        self.refresh_outputs();
    }

    fn gate_enable(&self, high: bool) {
        if self.gate.clocked() == high || !self.clocked {
            // Not an edge (a board's first drive, or RCC republishing after a
            // load), or a block with no time to count.
            self.gate.set_enable(high);
            return;
        }
        // Caught up by `gate_edge`, before the level moved. Both outputs
        // read low without a clock and from the flags with one, so they
        // follow the level now rather than at the next catch-up — which on a
        // block a round's close passes by (`Device::quiet_between_events`)
        // may be any number of rounds later.
        self.gate.set_enable(high);
        self.refresh_outputs();
    }
}

impl Shared {
    fn card(&self) -> Option<Arc<SdCard>> {
        self.slot.card()
    }

    /// Drive `irq` from `STA & MASK`, and `dma` from the FIFO.
    ///
    /// Called with **no** lock held: driving a wire reaches into whatever is
    /// listening, and the re-entrancy contract says to release first
    /// (`CLAUDE.md`, "Concurrency"). Both levels are computed in one pass so the
    /// two outputs can never disagree about the same register image.
    fn refresh_outputs(&self) {
        let (irq, drq) = if self.gate.live() {
            let regs = self.regs.lock();
            self.publish(&regs);
            (
                regs.status() & regs.mask & MASK_MASK != 0,
                regs.dma_request(),
            )
        } else {
            self.publish(&self.regs.lock());
            // Both outputs are combinational from a register image the block
            // cannot present without a clock, so a gated controller asserts
            // neither: no interrupt, and no DMA request that would otherwise
            // spin `st.dma` against an aperture answering zero. The latched
            // `STA` behind them is untouched, so both levels come back exactly
            // as they were when the clock does.
            (false, false)
        };
        if let Some(wire) = self.irq.lock().as_ref() {
            wire.set(Level::from(irq));
        }
        if let Some(wire) = self.drq.lock().as_ref() {
            wire.set(Level::from(drq));
        }
    }

    // -- time ----------------------------------------------------------------

    /// Republish what the lock-free lazy surface reads. Called with the
    /// register lock held, after anything that moves the tick or the phase.
    fn publish(&self, regs: &Regs) {
        self.tick.store(regs.tick, Ordering::Relaxed);
        let change = regs.next_change().unwrap_or(NO_DEADLINE);
        self.next_change.store(change, Ordering::Relaxed);
        // An event only if something has to see the change at its instant:
        // a read catches the block up before it is answered anyway.
        let needed = regs.mask & MASK_MASK != 0 || regs.dctrl & DCTRL_DMAEN != 0;
        let event = if needed { change } else { NO_DEADLINE };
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
        // Where the accessor stands, on a crystal it shares; `None` where
        // catch-up already gets there.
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
                // No `SDIOCLK`: no `SDIO_CK` either, so what was crossing DAT
                // is exactly as far from landing as it was.
                dpsm.phase = dpsm.phase.later(elapsed);
            }
            self.publish(&regs);
        }
        self.refresh_outputs();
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
                _ => return,
            }
        }
    }

    /// A word landed in the FIFO at `at`: charge it to the counters, and put
    /// the next thing on DAT.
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
        if dpsm.stream {
            // No blocks, so no CRC to wait for: `DATAEND` with the last word.
            if dpsm.left == 0 {
                regs.sta |= STA_DATAEND;
                Self::finish(regs);
            } else {
                Self::stage(regs, card, at + word);
            }
        } else if dpsm.block_left == 0 {
            dpsm.block_left = dpsm.block.min(dpsm.left);
            dpsm.phase = Phase::Crc {
                at: at + CRC_END_BITS * bit,
            };
        } else {
            Self::stage(regs, card, at + word);
        }
    }

    /// A block's CRC and end bit are across at `at`: `DBCKEND`, and `DATAEND`
    /// if it was the last (RM0090 §31.9.11, RM0351 §45.8.11).
    fn close_block(regs: &mut Regs, card: Option<&SdCard>, at: u64) {
        regs.sta |= STA_DBCKEND;
        if regs.dpsm.is_some_and(|d| d.left == 0) {
            regs.sta |= STA_DATAEND;
            Self::finish(regs);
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

    /// Run one command, as a write to `CMD` with `CPSMEN` set does.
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
            // real hardware either. §31.4.2: the CPSM gives up after 64
            // `SDIO_CK` and sets `CTIMEOUT`.
            regs.sta |= STA_CTIMEOUT;
            return;
        }
        let Some(card) = card else {
            regs.sta |= STA_CTIMEOUT;
            return;
        };

        let reply = card.command(index, arg);
        match (Shape::of(waitresp), reply) {
            (Shape::None, _) => {
                // The CPSM did not wait for anything, so whatever the card said
                // went unheard. This is the arm a driver ported from an H7
                // falls into with `ACMD41`.
                regs.sta |= STA_CMDSENT;
            }
            (_, Reply::None) => regs.sta |= STA_CTIMEOUT,
            (Shape::Long, Reply::Long(words)) => {
                // R2 has no command index; the corresponding field is all ones
                // and that is what RESPCMD latches. The CRC7 the card puts in
                // the last byte is a real one, so the check passes.
                regs.respcmd = CMD_INDEX;
                regs.resp = words;
                regs.sta |= STA_CMDREND;
            }
            (Shape::Long, Reply::Short { .. }) => {
                // 48 bits arrived where 136 were expected: the CPSM keeps
                // waiting and eventually gives up.
                regs.sta |= STA_CTIMEOUT;
            }
            (Shape::Short, Reply::Short { index, value, .. }) => {
                regs.respcmd = u32::from(index) & CMD_INDEX;
                regs.resp[0] = value;
                // **`R3` reports `CCRCFAIL`, not `CMDREND`.** The card drives
                // all ones where the CRC7 belongs, because `R3` carries none
                // (Physical Layer §4.9.4), and this block has no "short, no
                // CRC" `WAITRESP` encoding to be told so with — so the CPSM
                // checks a CRC that was never sent and reports a mismatch, with
                // the response still latched. Every STM32 SD driver clears the
                // flag and reads `RESP1` anyway.
                //
                // The response is recognised the way the silicon's CPSM
                // recognises it: the echoed index field is all ones too, which
                // is what `R2` and `R3` have in common and what no ordinary
                // response has.
                if u32::from(index) & CMD_INDEX == CMD_INDEX {
                    regs.sta |= STA_CCRCFAIL;
                } else {
                    regs.sta |= STA_CMDREND;
                }
            }
            (Shape::Short, Reply::Long(_)) => {
                // 136 bits arrived where 48 were expected, so the bits the CPSM
                // sampled as a CRC are not one.
                regs.sta |= STA_CCRCFAIL;
            }
        }

        // No `CMDTRANS` on this block: if a transfer is armed it has been
        // waiting on DAT since the write to `DCTRL`, and the command it was
        // waiting for has now gone out.
        self.pump(regs, card);
    }

    // -- the data state machine --------------------------------------------

    /// Start a transfer, as a write to `DCTRL` with `DTEN` set does.
    fn start_data(&self, regs: &mut Regs, card: &SdCard) {
        let len = regs.dlen & DLEN_MASK;
        let to_host = regs.dctrl & DCTRL_DTDIR != 0;
        let stream = regs.dctrl & DCTRL_DTMODE != 0;
        let shift = (regs.dctrl >> DCTRL_DBLOCKSIZE_SHIFT) & DCTRL_DBLOCKSIZE_MASK;
        // DBLOCKSIZE is the base-two logarithm, capped at 14 (16 KiB).
        let block = 1u32 << shift.min(14);
        if len == 0 {
            Self::finish(regs);
            return;
        }
        if regs.dtimer == 0 {
            // §31.9.6: the data timeout counter is loaded from `DTIMER` when
            // the DPSM starts waiting, so zero has already expired before the
            // first byte. A driver that never programmed the register finds out
            // here rather than reading a block it was not entitled to.
            Self::finish(regs);
            regs.sta |= STA_DTIMEOUT;
            return;
        }
        regs.fifo.clear();
        regs.dpsm = Some(Dpsm {
            to_host,
            stream,
            left: len,
            block,
            block_left: block.min(len),
            started: false,
            paced: self.clocked && to_host && regs.dctrl & DCTRL_DMAEN == 0,
            phase: Phase::Waiting,
        });
        self.pump(regs, card);
    }

    /// Move whatever the transfer in flight can move right now.
    ///
    /// Idempotent and re-entrant-safe: it is called when the transfer is armed,
    /// when a command completes, and on every FIFO access, and it does nothing
    /// when there is nothing to do. That is what lets the `DTEN`-first sequence
    /// this block requires work without the command path knowing about it.
    fn pump(&self, regs: &mut Regs, card: &SdCard) {
        let Some(dpsm) = regs.dpsm else { return };
        if dpsm.paced {
            let now = regs.tick;
            match dpsm.phase {
                // The card starts sending a start bit and a word after it has
                // something to send: after the command, on this block.
                Phase::Waiting => {
                    Self::stage(regs, Some(card), now + regs.bit_ticks() + regs.word_ticks())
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
        } else if dpsm.to_host {
            Self::fill_fifo(regs, card);
        } else {
            Self::drain_fifo(regs, card);
        }
    }

    /// Pull bytes from the card into the FIFO until one or the other is done.
    fn fill_fifo(regs: &mut Regs, card: &SdCard) {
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
    ///
    /// The word is **taken out only once the card has accepted it**, which
    /// matters here in a way it does not on the H7: there is no `CMDTRANS`, so
    /// software may fill the FIFO before the write command has gone out, and on
    /// this block it routinely does — a DMA stream starts pulling from memory
    /// the moment `DMAEN` and `DTEN` are set. A pop-then-offer loop would drop
    /// every one of those words on the floor.
    fn drain_fifo(regs: &mut Regs, card: &SdCard) {
        while let Some(&word) = regs.fifo.front() {
            let Some(dpsm) = regs.dpsm else { return };
            if dpsm.left == 0 {
                return;
            }
            let run = dpsm.left.min(4) as usize;
            if card.write_data(&word.to_le_bytes()[..run]) == Data::Ended {
                Self::stalled(regs);
                return;
            }
            regs.fifo.pop_front();
            Self::advance(regs, run as u32);
        }
    }

    /// End the data path, clearing `DCTRL.DTEN` as the hardware does.
    ///
    /// The DPSM leaves the Idle state on `DTEN` and returns to it when the
    /// transfer ends (§31.4.3). Clearing the bit with it is what lets software
    /// arm the *next* transfer: a driver writes `DTEN` again, and a bit that
    /// never went low makes no edge.
    fn finish(regs: &mut Regs) {
        regs.dpsm = None;
        regs.dctrl &= !DCTRL_DTEN;
    }

    /// The card had nothing to say.
    ///
    /// Before the first byte that is the ordinary state of a data path waiting
    /// on DAT for a command that has not been sent yet — which on this block is
    /// *every* transfer, because `DTEN` always precedes the command — and the
    /// DPSM stays armed. After it, the card has stopped mid-transfer, which is
    /// silence past `DTIMER`.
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
            // Stream and multibyte transfers have no block boundaries, so there
            // is nothing for `DBCKEND` to mark (§31.4.3).
            if !dpsm.stream {
                regs.sta |= STA_DBCKEND;
            }
            let block = dpsm.block;
            let left = dpsm.left;
            dpsm.block_left = block.min(left);
        }
        if dpsm.left == 0 {
            regs.sta |= STA_DATAEND;
            Self::finish(regs);
        }
    }

    // -- the register block ------------------------------------------------

    fn read_register(&self, offset: u64, debug: bool) -> u32 {
        if (R_FIFO..R_FIFO_END).contains(&offset) {
            return self.read_fifo(debug);
        }
        let regs = self.regs.lock();
        match offset {
            R_POWER => regs.power,
            R_CLKCR => regs.clkcr,
            R_ARG => regs.arg,
            R_CMD => regs.cmd,
            R_RESPCMD => regs.respcmd,
            R_RESP1..=R_RESP4 => regs.resp[((offset - R_RESP1) / 4) as usize],
            R_DTIMER => regs.dtimer,
            R_DLEN => regs.dlen,
            R_DCTRL => regs.dctrl,
            R_DCOUNT => regs.dcount(),
            R_STA => regs.status(),
            // ICR reads back the bits it would clear, which is what the
            // reference manual's reset value and access column say.
            R_ICR => regs.sta & ICR_MASK,
            R_MASK => regs.mask,
            R_FIFOCNT => regs.fifocnt(),
            // Reserved. Zero, which is what this part answers.
            _ => 0,
        }
    }

    /// Pop the FIFO, or peek at it for a debugger.
    ///
    /// A debugger reading `FIFO` must not consume a word, and must not let the
    /// card stream another one in behind it (`ROADMAP.md` §15, invariant 5).
    fn read_fifo(&self, debug: bool) -> u32 {
        if debug {
            return self.regs.lock().fifo.front().copied().unwrap_or(0);
        }
        let card = self.card();
        let mut regs = self.regs.lock();
        let word = regs.fifo.pop_front().unwrap_or(0);
        if let Some(card) = card.as_deref() {
            // Draining made room, so the card streams the next words in. This
            // is what keeps the modelled FIFO exactly thirty-two words deep.
            self.pump(&mut regs, card);
        }
        word
    }

    fn write_register(&self, offset: u64, value: u32) {
        if (R_FIFO..R_FIFO_END).contains(&offset) {
            self.write_fifo(value);
            return;
        }
        let card = self.card();
        let mut regs = self.regs.lock();
        match offset {
            R_POWER => {
                let was_on = regs.powered();
                regs.power = value & POWER_PWRCTRL;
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
            R_ARG => regs.arg = value,
            R_CMD => {
                regs.cmd = value & CMD_MASK;
                if value & CMD_CPSMEN != 0 {
                    self.run_command(&mut regs, card.as_deref());
                }
            }
            R_DTIMER => regs.dtimer = value,
            R_DLEN => regs.dlen = value & DLEN_MASK,
            R_DCTRL => {
                regs.dctrl = value & DCTRL_MASK;
                if value & DCTRL_DTEN != 0 && regs.dpsm.is_none() {
                    if let Some(card) = card.as_deref() {
                        self.start_data(&mut regs, card);
                    } else {
                        Self::finish(&mut regs);
                        regs.sta |= STA_DTIMEOUT;
                    }
                }
            }
            R_ICR => regs.sta &= !(value & ICR_MASK),
            R_MASK => regs.mask = value & MASK_MASK,
            // RESPCMD, RESPn, DCOUNT, STA and FIFOCNT are read-only; reserved
            // words swallow the write. Neither is an error on this bus.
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
            // No `RCC_APB2ENR.SDIOEN`, or `SDIORST` standing: the block is not
            // readable and zero is what the bridge returns
            // ([`gate`](super::gate)). A debug read sees the same nothing,
            // because that is what the bus itself answers — and it is also the
            // one read that must not pop the FIFO, which this one cannot.
            dst.fill(0);
            if !attrs.debug {
                // Still drive the outputs, for the same reason the ungated path
                // does it here: this is where a DMA stream's beat arrives, and
                // the request line has to go down or `st.dma` keeps asking. RCC
                // driving `enable` low does not call back into a peripheral —
                // the gate has no hook for it — so the first access after the
                // clock goes is where a level output settles.
                self.shared.refresh_outputs();
            }
            return Ok(());
        }
        self.shared.sync(attrs);
        let value = self.shared.read_register(offset, attrs.debug);
        dst.copy_from_slice(&value.to_le_bytes());
        if !attrs.debug {
            // This is also the path a DMA stream's beat arrives on, so the
            // request line is recomputed here and the transfer converges.
            self.shared.refresh_outputs();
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
            // Not effective: no command goes out, no FIFO word moves, no status
            // bit changes. This is also the path a DMA stream's beat arrives
            // on, so gating it here is what stops a transfer in flight.
            self.shared.refresh_outputs();
            return Ok(());
        }
        self.shared.sync(attrs);
        self.shared
            .write_register(offset, u32::from_le_bytes([src[0], src[1], src[2], src[3]]));
        self.shared.refresh_outputs();
        Ok(())
    }
}

// ---------------------------------------------------------------------------
// Device
// ---------------------------------------------------------------------------

impl Device for Sdio {
    /// The flow-control half of the request seam, handed over on the same pin
    /// the request level is driven from. `st.dma` samples it only while
    /// `SxCR.PFCTRL` is set; with `PFCTRL` clear the controller's own `NDTR` is
    /// the flow controller and this is never consulted.
    fn dma_peripheral(&self, port: &str) -> Option<Arc<dyn DmaPeripheral>> {
        (port == pin::DMA).then(|| Arc::clone(&self.shared) as Arc<dyn DmaPeripheral>)
    }

    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // Nothing outward: a `map` statement places the register block and two
        // `wire` statements connect the outputs. This controller is not a bus
        // master, so unlike `stm32.sdmmc` it takes no address space — which is
        // why there is no `Instance::bind` body below.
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
        self.shared.refresh_outputs();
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
        w.write_u32(regs.sta & STA_LATCHED)?;
        w.write_u32(regs.mask)?;
        // A partly-filled FIFO is state: the words in it have already left the
        // card and nothing else holds them. Up to thirty-two of them, and a
        // transfer caught mid-block keeps whichever the guest had not read yet.
        w.write_seq_len(regs.fifo.len() as u64)?;
        for word in &regs.fifo {
            w.write_u32(*word)?;
        }
        match regs.dpsm {
            None => w.write_bool(false)?,
            Some(d) => {
                w.write_bool(true)?;
                w.write_bool(d.to_host)?;
                w.write_bool(d.stream)?;
                w.write_bool(d.started)?;
                w.write_u32(d.left)?;
                w.write_u32(d.block)?;
                w.write_u32(d.block_left)?;
            }
        }
        // v2: the cursor in the clock domain, which the scheduler restores
        // the domain to, and where a paced transfer is on DAT — the word on
        // its way has already left the card and nothing else holds it.
        w.write_u64(regs.tick)?;
        let (paced, phase) = regs
            .dpsm
            .map_or((false, Phase::Waiting), |d| (d.paced, d.phase));
        let (kind, at, word) = match phase {
            Phase::Waiting => (0u8, 0u64, 0u32),
            Phase::Word { at, word } => (1, at, word),
            Phase::Crc { at } => (2, at, 0),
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
            let stream = r.read_bool()?;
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
                stream,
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
        regs.tick = r.read_u64()?;
        let paced = r.read_bool()?;
        let kind = r.read_u8()?;
        let at = r.read_u64()?;
        let word = r.read_u32()?;
        let phase = match kind {
            0 => Phase::Waiting,
            1 => Phase::Word { at, word },
            2 => Phase::Crc { at },
            other => {
                return Err(Error::State(alloc::format!(
                    "a snapshot SDIO data phase of {other} is not one this controller has"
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
        self.shared.refresh_outputs();
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        match port {
            pin::IRQ => {
                self.attach_irq(source);
                Ok(())
            }
            pin::DMA => {
                self.attach_drq(source);
                Ok(())
            }
            other => Err(Error::Config {
                at: String::from(other),
                message: alloc::format!(
                    "an SDIO controller drives `{}` and `{}` and nothing else",
                    pin::IRQ,
                    pin::DMA
                ),
            }),
        }
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        // `enable` and `reset`, and the controller has no other input: the card
        // reaches it through the socket and the DMA through the bus, and
        // neither of those is a pin.
        gate::sink(&self.shared, port, sources)
    }

    fn announce(&self, _port: &str) {
        self.shared.refresh_outputs();
    }

    fn is_lazy(&self) -> bool {
        // A paced word lands some number of `SDIO_CK` periods after the one
        // before it, and the guest's poll of `STA` is what has to see it.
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

    /// Yes (#219), on `stm32.sdmmc`'s terms. A catch-up lands the words a
    /// paced transfer has reached into the FIFO, which only a read sees (and
    /// a read catches the block up first); anything the interrupt or the DMA
    /// request waits on is an event ([`Shared::publish`]), so both outputs
    /// are driven to the levels they had. Each word and block end lands on
    /// its own instant however the walk is cut, and a gated stretch slides
    /// the phase by what it crossed. The event moves only through a
    /// register access (caught up and settled through the link) or a gate
    /// edge (caught up and noted first, `Gated::gate_edge`).
    fn quiet_between_events(&self) -> bool {
        true
    }
}

impl Instance for Sdio {}

/// The `stm32.sdio` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "the STM32 F2/F4/F7 SDIO host controller: the v1 register block, its \
              thirty-two-word FIFO and an external DMA request",
    properties: &[PropertySpec {
        name: "slot",
        kind: ValueKind::Str,
        required: false,
        summary: "the named card slot this controller drives (default `sd0`)",
    }],
    construct: |props| Ok(Box::new(Sdio::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Sdio::new(props)?)))
}

/// The upgrade steps for this class's snapshot chunk.
///
/// # v1 -> v2: time
///
/// v2 appends the block's tick and where a paced transfer is on DAT. A v1
/// build had no clock and paced nothing, so the step appends tick zero and an
/// unpaced, waiting phase: a transfer in flight finishes zero-time, as it would
/// have.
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

/// What the validator should know about `stm32.sdio`.
#[must_use]
pub fn schema() -> ClassSchema {
    let schema = ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("slot", ValueKind::Str))
        .port(pin::IRQ, PortDir::Out)
        .port(pin::DMA, PortDir::Out)
        .region("")
        .region("regs");
    // `RCC_APB2ENR.SDIOEN` and `RCC_APB2RSTR.SDIORST`.
    gate::ports(schema)
}

#[cfg(test)]
mod tests;
