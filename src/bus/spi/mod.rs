//! SPI: the Serial Peripheral Interface, both ways round.
//!
//! # There is no SPI standard
//!
//! `docs/buses/low-speed.md` says it plainly: SPI has no formal specification —
//! Motorola's original application note plus each peripheral's datasheet is all
//! there is, and *in practice the device datasheet is the specification*. So
//! this module fixes only what every SPI link agrees on — a clock, two data
//! lines, a chip select, and the fact that both directions move together — and
//! makes everything a datasheet can disagree about ([`Mode`], word size,
//! [`BitOrder`]) a per-device declaration in [`Format`].
//!
//! # The decision this module exists to make explicit
//!
//! `docs/buses/low-speed.md` again: these are *timing protocols on wires*, so
//! they model naturally onto [`crate::core::wire`] plus a clock domain — and
//! most emulators cheat and model them transactionally instead. That is faster
//! and usually fine, but **some guest firmware bit-bangs the lines directly
//! through GPIO and will notice**. So rsemu does both, the choice is a
//! machine-description property rather than an accident, and a machine file
//! says which one it is using.
//!
//! ```text
//!                     ┌──────────── Link::Transactional ────────────┐
//!   controller ───────┤  bus.transfer(cs, word)  ── one call, one    ├──► slave
//!                     │  word, no wires toggled, no clock consumed  │
//!                     └─────────────────────────────────────────────┘
//!
//!                     ┌──────────── Link::Wired ────────────────────┐
//!   controller ───────┤  drives SCK/MOSI/CS as real wires, one edge ├──► slave
//!    (or a GPIO       │  per half bit period, on the scheduler      │    pins
//!     controller,     │  ─ the slave's own Shifter reassembles the  │
//!     or the guest    │  word and calls exactly the same method     │
//!     toggling pins)  └─────────────────────────────────────────────┘
//! ```
//!
//! **The peripheral is written once.** A device model implements [`SpiSlave`],
//! which is word-level, and gets the bit-level front end for free: [`Shifter`]
//! turns SCK edges into [`SpiSlave::transfer`] calls, and [`SlavePins`] wraps a
//! `Shifter` in [`crate::core::wire::WireSink`]s so the peripheral's `sck`,
//! `mosi` and `cs` pins can be driven by *anything* — an SPI controller in
//! [`Link::Wired`] mode, a GPIO controller, or a test. That is what makes the
//! bit-banging guest work without a second device model to keep in step with
//! the first.
//!
//! # Full duplex is not optional
//!
//! MOSI and MISO shift simultaneously: the byte a controller receives during a
//! transfer is the one the slave had loaded *before* that transfer started, not
//! a reply to it. Transactional models routinely get this wrong by making the
//! call look like a request/response. [`SpiSlave::transfer`] takes the outgoing
//! word and returns the incoming one in the same call precisely so that a
//! device model cannot express the wrong thing: whatever it returns is what was
//! already in its shift register.
//!
//! # How many wires a phase runs on
//!
//! SPI proper has one data line each way, and that is what [`Shifter`] and
//! [`SlavePins`] drive. The parts that made it past that — a quad NOR flash, a
//! QSPI PSRAM — do not change what a *word* is; they change how many of its
//! bits go out per clock, and they change it **per phase of a frame**: an
//! APS6404L's `EBh` sends its opcode on one line and its address, dummy and
//! data on four.
//!
//! So the width is not in [`Format`], which is what a part declares once. It
//! rides with the word, as [`Lines`] on [`SpiSlave::transfer_wide`], because
//! the master is what decides it and it changes three times inside one frame.
//! A part that does not care implements [`SpiSlave::transfer`] and never sees
//! it; a part that does — [`crate::dev::psram`], whose command set stops being
//! decodable in the wrong width — reads it and answers accordingly.
//!
//! **The wired link is one bit per edge and stays that way.** There is one
//! `mosi` wire and one `miso` wire in the pin map, so [`SlavePins`] announces
//! [`Lines::SINGLE`] and nothing it drives can be wider. Width is carried by
//! [`Link::Transactional`] alone, which is the link a memory controller with a
//! width field in its registers uses anyway. `docs/buses/low-speed.md` records
//! it as the seam's remaining limit.
//!
//! # Frame-level delivery on a wired link
//!
//! A wired link costs one scheduler event per edge — sixteen for an eight-bit
//! frame — because something outside the master *might* be watching the
//! lines. Usually nothing is: the only parties on the nets are this module's
//! own [`SlavePins`], which react to the *sequence* of levels they are given
//! and to nothing about the instant. Then the master may let its edges fall
//! due without being woken for each: it publishes the frame's end as its next
//! event and, whenever it is caught up — at that end, at a register access, at
//! a round's close — drives every edge that has fallen due, in order, exactly
//! as it would have one wake-up at a time. Every net, shift register and
//! status flag is then where per-edge delivery would have put it at every
//! instant anything can look, which is what makes the two interchangeable
//! rather than merely close.
//!
//! [`frame_peers`] is the test a master applies, and it is deliberately
//! narrow. Every sink on every net the master drives must be a [`SlavePins`]
//! pin of a part that says [`SpiSlave::frame_level`]; the master must be the
//! only driver of those nets; every driver of its MISO input must be one of
//! those parts' MISO outputs, listened to by nothing but the master; and each
//! such part's clock and data pins must be on the master's nets and nowhere
//! else. A GPIO pad, an EXTI line, a logic probe, a second master or a timer
//! on any of those nets fails it, and the master keeps one event per edge.
//!
//! What a part may still be given from elsewhere is an input that is not its
//! clock or its data — a chip select from a GPIO, a `D/C̅` line. Before acting
//! on one it asks its master to catch up ([`SlavePins::catch_up`], through
//! [`SpiUpstream`]), so the edges that fell before the level moved reach it
//! before the level does — what a per-edge link gets by construction. A part
//! with such a pin of its own (the SSD1306's `D/C̅`) calls it itself; the
//! chip select is [`SlavePins`]' and it calls it there.
//!
//! **A frame's end is an event only if something hears it.** Frame-level
//! delivery still wakes the master at each frame's end, so a part stands
//! where per-edge delivery would put it at every frame boundary. A part needs
//! that only if something other than its master can look at it there: a
//! display the host draws, a memory a second controller maps, a timer the
//! frame starts. When every part on the link says no one can
//! ([`SpiSlave::seen_only_through_master`], tested by [`frame_end_heard`]),
//! the master may let the end pass too, and a part's state then lags by
//! whole frames until the next thing that catches the master up — a
//! register access, a chip select or other pin of the part's own, a
//! snapshot, a reset, the part's own flush. Each of those is exactly where
//! something can look, so each sees what per-edge delivery would have shown.
//! Whether the master's *own* frame end is heard — its interrupt line, its
//! DMA requests — is the master's question, not the part's.
//!
//! **Where rounds end is behaviour on a shared crystal.** When two runnables
//! take turns on the master's crystal — a processor and a DMA controller with
//! a channel enabled — each executes a whole round before the other, so a
//! round an edge long and a round a frame long interleave them differently,
//! and the guest can tell. A master therefore keeps one event per edge for
//! any round the scheduler says is crowded
//! ([`LazyHandle::crowded`](crate::core::sched::LazyHandle::crowded)), and
//! goes back to one per frame when it is not. On a round with the crystal to
//! itself the catch-up a part asks for lands where the guest stands, so a
//! level it gives a part mid-frame lands between the same two edges either
//! way.
//!
//! # Finding each other
//!
//! A controller and its slaves are separate objects in a machine description and
//! there is no `core::bus` yet, so they meet through [`buses`], a named
//! rendezvous table exactly like [`crate::host::chardev::ports`]. Both ends name
//! the same bus (`bus = "spi0"`), the slave also names its chip select
//! (`cs = 0`), and whichever is constructed first creates the [`SpiBus`].
//!
//! # Sources
//!
//! No emulator was consulted (`ROADMAP.md` §1). The mode numbering, the
//! CPOL/CPHA table and the meaning of "leading"/"trailing" edge are the
//! universal conventions restated in every SPI peripheral datasheet; the
//! concrete timing this module was checked against is the Sitronix **ST7272A**
//! datasheet v0.5, §7.1 ("3-wire Serial Interface") and §9.3.3 ("System Bus
//! Timing for 3-Wire SPI Interface"), which is the first device
//! ([`crate::dev::sitronix`]) hung off it.

pub mod controller;

#[cfg(test)]
mod tests;

use alloc::sync::{Arc, Weak};
use alloc::vec::Vec;
use core::fmt;

use crate::core::space::RamStore;
use crate::core::sync::{AtomicBool, AtomicU32, LockRank, Mutex, Ordering};
use crate::core::wire::{Level, Wire, WireId, WireSink, WireSource};

// ---------------------------------------------------------------------------
// Framing
// ---------------------------------------------------------------------------

/// Which chip select a slave answers to.
///
/// A newtype rather than a bare integer because a controller with eight chip
/// selects and a slave that thinks it is on `cs 0` is the classic SPI wiring
/// bug, and it reads identically to a correct one when both are `u8`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
#[repr(transparent)]
pub struct ChipSelect(pub u8);

impl fmt::Display for ChipSelect {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "cs{}", self.0)
    }
}

/// The four SPI modes, as every datasheet numbers them.
///
/// | Mode | CPOL | CPHA | Data is sampled on | SCK idles |
/// | --- | --- | --- | --- | --- |
/// | 0 | 0 | 0 | the rising (leading) edge | low |
/// | 1 | 0 | 1 | the falling (trailing) edge | low |
/// | 2 | 1 | 0 | the falling (leading) edge | high |
/// | 3 | 1 | 1 | the rising (trailing) edge | high |
///
/// A real `enum` rather than the extensible-newtype pattern (`CLAUDE.md`):
/// there are exactly four, there will never be a fifth, and exhaustiveness is
/// what makes the shifter's edge logic checkable.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub enum Mode {
    /// CPOL 0, CPHA 0. The most common, and what the ST7272A wants.
    #[default]
    Mode0,
    /// CPOL 0, CPHA 1.
    Mode1,
    /// CPOL 1, CPHA 0.
    Mode2,
    /// CPOL 1, CPHA 1.
    Mode3,
}

impl Mode {
    /// The mode numbered `n`, or `None` above 3.
    #[must_use]
    pub const fn from_number(n: u8) -> Option<Mode> {
        match n {
            0 => Some(Mode::Mode0),
            1 => Some(Mode::Mode1),
            2 => Some(Mode::Mode2),
            3 => Some(Mode::Mode3),
            _ => None,
        }
    }

    /// The mode's number, 0 to 3.
    #[must_use]
    pub const fn number(self) -> u8 {
        match self {
            Mode::Mode0 => 0,
            Mode::Mode1 => 1,
            Mode::Mode2 => 2,
            Mode::Mode3 => 3,
        }
    }

    /// The mode with this clock polarity and phase.
    #[must_use]
    pub const fn from_cpol_cpha(cpol: bool, cpha: bool) -> Mode {
        match (cpol, cpha) {
            (false, false) => Mode::Mode0,
            (false, true) => Mode::Mode1,
            (true, false) => Mode::Mode2,
            (true, true) => Mode::Mode3,
        }
    }

    /// Clock polarity: the level SCK idles at between words.
    #[must_use]
    pub const fn cpol(self) -> bool {
        matches!(self, Mode::Mode2 | Mode::Mode3)
    }

    /// Clock phase: `false` samples on the leading edge of each bit, `true` on
    /// the trailing one.
    #[must_use]
    pub const fn cpha(self) -> bool {
        matches!(self, Mode::Mode1 | Mode::Mode3)
    }

    /// The level SCK sits at while no word is being clocked.
    #[must_use]
    pub const fn idle_level(self) -> Level {
        if self.cpol() { Level::High } else { Level::Low }
    }

    /// Whether a transition to `to` is the edge this mode samples on.
    ///
    /// With CPHA 0 the sampling edge is the one that moves SCK *away* from
    /// idle; with CPHA 1 it is the one that moves it back. Written this way
    /// rather than as four cases so that the two polarities cannot drift apart.
    #[must_use]
    pub const fn samples_on(self, to: Level) -> bool {
        let away_from_idle = to.is_high() != self.cpol();
        away_from_idle != self.cpha()
    }
}

impl fmt::Display for Mode {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "mode{}", self.number())
    }
}

/// Which end of the word goes down the wire first.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub enum BitOrder {
    /// Most significant bit first. What almost every peripheral wants, and what
    /// the ST7272A's `R/W, A6..A0, D7..D0` framing is.
    #[default]
    MsbFirst,
    /// Least significant bit first.
    LsbFirst,
}

impl fmt::Display for BitOrder {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            BitOrder::MsbFirst => "msb-first",
            BitOrder::LsbFirst => "lsb-first",
        })
    }
}

/// The narrowest word an SPI link can carry.
pub const MIN_WORD_BITS: u8 = 1;

/// The widest. A `u32` carries the word, and 32 bits covers every framing this
/// module has met — the ST7272A's is 16 (datasheet §7.1: "Each serial command
/// consists of 16 bits of data").
pub const MAX_WORD_BITS: u8 = 32;

/// How many data lines one phase of a frame is clocked on.
///
/// One is SPI as specified; two, four and eight are the dual, quad and octal
/// extensions every serial memory has grown. The number is the count of wires,
/// so [`Lines(4)`](Lines) carries four bits per clock and an eight-bit word
/// takes two cycles rather than eight.
///
/// **Deliberately not part of [`Format`].** A part declares its framing once;
/// its *width changes inside a single frame* — an APS6404L's `EBh` is a
/// one-line opcode followed by a four-line address, dummy and data — and it is
/// the master that decides, out of its own command register. So it travels
/// with the word, on [`SpiSlave::transfer_wide`] and [`SpiBus::transfer_wide`].
///
/// A `#[repr(transparent)]` newtype with `pub const` variants rather than an
/// enum (`CLAUDE.md`, "Type conventions"): the set is open — hyperbus and the
/// 16-line parts exist — and a `match` downstream must not break when a wider
/// one appears.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(transparent)]
pub struct Lines(pub u8);

impl Lines {
    /// One wire each way. Plain SPI, and what every existing part on this
    /// fabric uses.
    pub const SINGLE: Lines = Lines(1);
    /// Two, as `3Bh`/`BBh` on a NOR flash use.
    pub const DUAL: Lines = Lines(2);
    /// Four: `IO0..IO3`, which is what "QSPI" means in a part number.
    pub const QUAD: Lines = Lines(4);
    /// Eight, the OCTOSPI's reason for existing.
    pub const OCTAL: Lines = Lines(8);

    /// The wire count, with zero read as one.
    ///
    /// Zero is what a controller's mode field means by "this phase does not
    /// happen"; a phase that *is* happening is on at least one wire, and
    /// treating zero as one keeps every divisor here non-zero without a
    /// caller having to remember.
    #[must_use]
    pub const fn count(self) -> u8 {
        if self.0 == 0 { 1 } else { self.0 }
    }

    /// Whether this is a width a serial memory actually has.
    ///
    /// Not enforced anywhere — a controller may be programmed with nonsense
    /// and the result should be a frame the part does not understand, not a
    /// panic — but a device model that wants to complain has something to
    /// complain about.
    #[must_use]
    pub const fn is_standard(self) -> bool {
        matches!(self.0, 1 | 2 | 4 | 8)
    }

    /// How many clock cycles `bits` bits take at this width.
    ///
    /// The conversion the whole type exists for: a datasheet counts a dummy
    /// phase in *clocks* and a controller's register counts it in clocks too,
    /// while a transactional link moves *bytes*. Rounded up, because a
    /// fractional clock is a clock.
    #[must_use]
    pub const fn cycles(self, bits: u64) -> u64 {
        bits.div_ceil(self.count() as u64)
    }

    /// How many bits `cycles` cycles carry at this width.
    ///
    /// The inverse, and the direction a controller uses: `DCYC = 6` on four
    /// lines is 24 bits, which is three bytes of a transactional frame.
    #[must_use]
    pub const fn bits(self, cycles: u64) -> u64 {
        cycles * self.count() as u64
    }
}

impl Default for Lines {
    fn default() -> Lines {
        Lines::SINGLE
    }
}

impl fmt::Display for Lines {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}-line", self.count())
    }
}

/// Everything a datasheet gets to decide about how bits are framed.
///
/// Carried by value: it is four bytes of configuration and copying it is
/// cheaper than reaching through an `Arc` for it on every word.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Format {
    /// Clock polarity and phase.
    pub mode: Mode,
    /// How many bits are in one word, 1 to 32.
    pub bits: u8,
    /// Which bit leads.
    pub order: BitOrder,
}

impl Format {
    /// Mode 0, eight bits, MSB first — the default nearly every part uses.
    pub const DEFAULT: Format = Format {
        mode: Mode::Mode0,
        bits: 8,
        order: BitOrder::MsbFirst,
    };

    /// A format, with `bits` clamped into [`MIN_WORD_BITS`]..=[`MAX_WORD_BITS`].
    ///
    /// Clamped rather than refused because this is also how a guest's register
    /// write reaches the model, and a nonsense field in a control register is
    /// the guest's bug to see in its own timing, not a reason to fault the
    /// access.
    #[must_use]
    pub const fn new(mode: Mode, bits: u8, order: BitOrder) -> Format {
        let bits = if bits < MIN_WORD_BITS {
            MIN_WORD_BITS
        } else if bits > MAX_WORD_BITS {
            MAX_WORD_BITS
        } else {
            bits
        };
        Format { mode, bits, order }
    }

    /// The mask covering the significant bits of a word in this format.
    #[must_use]
    pub const fn mask(self) -> u32 {
        if self.bits >= 32 {
            u32::MAX
        } else {
            (1u32 << self.bits) - 1
        }
    }

    /// Drop everything above the word width.
    #[must_use]
    pub const fn truncate(self, word: u32) -> u32 {
        word & self.mask()
    }
}

impl Default for Format {
    fn default() -> Format {
        Format::DEFAULT
    }
}

impl fmt::Display for Format {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{} {}-bit {}", self.mode, self.bits, self.order)
    }
}

// ---------------------------------------------------------------------------
// The device seam
// ---------------------------------------------------------------------------

/// A peripheral on an SPI bus, as the bus sees it.
///
/// Word-level on purpose: a datasheet describes a command as a *word* — the
/// ST7272A's is `R/W A6..A0 D7..D0` — and a device model that had to reassemble
/// it from bits would be writing the shifter again, differently, once per
/// device. [`Shifter`] does that once and calls in here.
///
/// `Send + Sync` like every device-facing trait (`ROADMAP.md` §0).
///
/// # The contract
///
/// * [`select`](SpiSlave::select) is called on every change of the chip select,
///   with `true` meaning *asserted* — the logical sense, not the electrical
///   one, since CS is active low on the wire.
/// * [`transfer`](SpiSlave::transfer) is called once per complete word, and
///   only while selected. It is **full duplex**: the returned word is what was
///   already in the slave's shift register when the transfer began.
/// * [`format`](SpiSlave::format) says how the device frames a word. A
///   controller may ignore it and use its own; a mismatch is a machine
///   description bug, and [`SpiBus::check_format`] is how a machine finds out.
pub trait SpiSlave: Send + Sync + fmt::Debug {
    /// How this device frames a word.
    fn format(&self) -> Format;

    /// The chip select changed. `true` is asserted.
    ///
    /// Deassertion is what most parts use to commit a command, so a model that
    /// ignores this is usually wrong. The ST7272A's is explicit — datasheet
    /// §7.1(b): "Command loading operation starts from the falling edge of CS
    /// and is completed at the next rising edge of CS."
    fn select(&self, selected: bool);

    /// Exchange one word. `mosi` goes out, the return value comes in.
    ///
    /// Only called while selected.
    fn transfer(&self, mosi: u32) -> u32;

    /// Exchange one word that the master clocked on `lines` wires.
    ///
    /// The width channel. Everything [`transfer`](SpiSlave::transfer) says
    /// still holds — same word, same full duplex, same one call per word — and
    /// this adds the one thing a quad part cannot do without: *how many wires
    /// the master used for this phase*. A QSPI PSRAM in QPI mode cannot decode
    /// a one-line opcode at all, and a model that never learned the width
    /// would answer a command the silicon would not have understood.
    ///
    /// The default ignores it and forwards, which is right for every part with
    /// one data line: the width of a phase it does not vary is not information
    /// it can use. Override it *instead of* thinking about
    /// [`transfer`](SpiSlave::transfer) — implement `transfer` as this at
    /// [`Lines::SINGLE`], the way [`crate::dev::psram`] does.
    ///
    /// Only [`Link::Transactional`] carries a width; [`SlavePins`] drives one
    /// `mosi` wire and so always says [`Lines::SINGLE`].
    fn transfer_wide(&self, mosi: u32, lines: Lines) -> u32 {
        let _ = lines;
        self.transfer(mosi)
    }

    /// What this slave would put on MISO if a word started now, without
    /// starting one.
    ///
    /// For a debugger and for [`SpiBus::peek`]. Defaults to all-ones, which is
    /// what an undriven pulled-up MISO reads as. **Must have no side effects**
    /// — this is the [`crate::core::space::MemAttrs::debug`] rule applied to a
    /// bus rather than to a register block.
    fn peek(&self) -> u32 {
        u32::MAX
    }

    /// After how many bits this part turns the data line around, if it does.
    ///
    /// Plenty of parts put a command in the first half of a word and answer in
    /// the second half of *the same* word rather than the next one — the
    /// ST7272A's read frame is `R A6..A0 D7..D0` with the master driving the
    /// first eight bits and the panel the last eight (datasheet §7.1, "Read
    /// Mode"). A word-level seam that could not express that would force every
    /// such device to invent its own bit handling, which is exactly what
    /// [`Shifter`] exists to prevent.
    ///
    /// `None`, the default, is an ordinary full-duplex part whose outgoing word
    /// is fixed before the transfer begins.
    ///
    /// **MSB-first only.** A turnaround part numbers its frame from the most
    /// significant bit by construction; [`partial`](SpiSlave::partial) is not
    /// called for an LSB-first format.
    fn turnaround(&self) -> Option<u8> {
        None
    }

    /// The first `bits` of a word have arrived; load the rest of the outgoing
    /// one if this part answers mid-word.
    ///
    /// `received` holds those bits right-aligned. Return the word whose low
    /// `format().bits - bits` bits should be driven from here on, or `None` to
    /// leave the outgoing word alone. Called on every sampling edge, so an
    /// implementation looks at `bits` first and usually says nothing.
    ///
    /// **Must have no side effect a repeat would change**: the transactional
    /// and wired links call it at different moments, and the two must agree.
    fn partial(&self, bits: u8, received: u32) -> Option<u32> {
        let _ = (bits, received);
        None
    }

    /// The array behind this part, if it is a memory and lets a controller
    /// that maps it into the address space read the array directly.
    ///
    /// An execute-in-place controller turns every instruction fetch into a
    /// read frame. Clocking that frame through [`transfer`](SpiSlave::transfer)
    /// is exact and is what [`crate::dev::stm32::octospi`] does; it is also a
    /// dozen calls and locks per fetch. A controller on the fetch path of all
    /// firmware (the RP2350's QMI) takes this door instead: it checks for
    /// itself that the read command it was programmed with is one a serial
    /// memory honours, and then reads the bytes the frame would have
    /// returned. Programming and erasing still go through the frames, so the
    /// part's own rules are untouched and both views are one array.
    ///
    /// `None`, the default, is every part that is not a memory.
    fn memory(&self) -> Option<MemoryArray> {
        None
    }

    /// Whether this part may be clocked a frame at a time on a wired link.
    ///
    /// Saying yes promises three things about what the part does with the
    /// levels its [`SlavePins`] are given. Its state after a run of `SCK`,
    /// `MOSI` and chip-select levels depends on the **order** of those levels
    /// and not the instants they arrived at — it reads no clock and keeps no
    /// event. It drives nothing in response but its MISO, through its
    /// [`SlavePins`]. And every input pin it has besides those three calls
    /// [`SlavePins::catch_up`] before acting on a new level. The module docs'
    /// *Frame-level delivery* says what a master does with the answer.
    ///
    /// `false`, the default, keeps a wired master at one event per edge
    /// whenever this part is on its nets, which is always correct.
    fn frame_level(&self) -> bool {
        false
    }

    /// Whether nothing but its master can see what a frame did to this part,
    /// so a frame's end need not be a scheduler event on its account.
    ///
    /// Meaningful only beside [`frame_level`](SpiSlave::frame_level), whose
    /// three promises it keeps, and it adds the rest of what makes a late
    /// frame invisible. Between one catch-up of its master and the next the
    /// part's state may lag the present by whole frames, and nothing may be
    /// able to tell:
    ///
    /// * **no timed behaviour starts at a frame** — no busy period, latch
    ///   timeout or watchdog — because the fabric gives a part no tick: a
    ///   frame delivered late is delivered undated;
    /// * **no other reader of the state frames move** — no second master on
    ///   a [`SpiBus`], no [`memory`](SpiSlave::memory) door a mapper reads,
    ///   no picture or file the host takes outside a snapshot;
    /// * and **whatever the host does read catches the master up first**: a
    ///   [`Device::flush`](crate::core::device::Device::flush) that writes
    ///   the part back calls [`SlavePins::catch_up`] before it reads.
    ///
    /// A machine snapshot, a machine reset and a machine flush catch every
    /// lazily advanced device up already, and a register read catches the master up before
    /// it answers, so those need nothing from the part. The module docs'
    /// *Frame-level delivery* says what a master does with the answer.
    ///
    /// `false`, the default, keeps every frame end a scheduler event while
    /// this part is on a frame-level link, which is always correct.
    fn seen_only_through_master(&self) -> bool {
        false
    }
}

/// The master a [`SlavePins`] is clocked by, as the pins see it when a frame
/// is delivered late ([`SlavePins::set_upstream`]).
pub trait SpiUpstream: Send + Sync {
    /// Drive every edge that has fallen due by the present, before the caller
    /// acts on a pin the master does not drive.
    ///
    /// Called with no lock of the caller's held, from inside a wire's
    /// delivery. A master already driving its edges further up the stack
    /// answers at once: it is the one moving the levels.
    fn catch_up(&self);
}

/// A serial memory's array, as [`SpiSlave::memory`] hands it out.
#[derive(Debug, Clone)]
pub struct MemoryArray {
    /// The bytes. A part ignores address bits above its size, so a reader
    /// wraps at the store's length.
    pub store: Arc<RamStore>,
    /// Whether a plain write frame changes the array: true for a RAM, false
    /// for a flash, whose array moves only through program and erase.
    pub writable: bool,
}

/// One word through `slave`, honouring a mid-word turnaround.
///
/// The single place [`SpiSlave::turnaround`] is interpreted for a link that
/// does not clock individual bits, so that [`SpiBus::transfer`] and
/// [`SlavePins`] cannot drift apart about what a read frame returns.
pub fn exchange(slave: &dyn SpiSlave, mosi: u32) -> u32 {
    exchange_wide(slave, mosi, Lines::SINGLE)
}

/// One word through `slave` on `lines` wires, honouring a mid-word turnaround.
///
/// [`exchange`] is this at [`Lines::SINGLE`]. The turnaround splice is
/// unaffected by the width — a turnaround is a position in the *word*, and a
/// word is the same word however many wires carried it.
pub fn exchange_wide(slave: &dyn SpiSlave, mosi: u32, lines: Lines) -> u32 {
    let format = slave.format();
    let turn = match (slave.turnaround(), format.order) {
        (Some(n), BitOrder::MsbFirst) if n > 0 && n < format.bits => Some(n),
        _ => None,
    };
    // Before the transfer, because the answer is decoded from the bits that
    // arrived first — which on the wire is exactly when it happens.
    let spliced = turn.and_then(|n| {
        let remaining = format.bits - n;
        slave
            .partial(n, mosi >> remaining)
            .map(|word| (remaining, word))
    });
    let presented = format.truncate(slave.transfer_wide(mosi, lines));
    match spliced {
        Some((remaining, word)) => {
            let mask = if remaining >= 32 {
                u32::MAX
            } else {
                (1u32 << remaining) - 1
            };
            (presented & !mask) | (word & mask)
        }
        None => presented,
    }
}

// ---------------------------------------------------------------------------
// Modelling mode
// ---------------------------------------------------------------------------

/// How a controller carries a word to its slaves.
///
/// **The point of this type is that it is written down.** A machine file that
/// says `link = "transactional"` has made a choice; one that never mentions it
/// has inherited a default, which is exactly the accident
/// `docs/buses/low-speed.md` asks us to avoid.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub enum Link {
    /// One call per word through [`SpiBus`]. No wires move.
    ///
    /// The fast, ordinary model, and the right one when nothing outside the
    /// controller can see the lines. **The transfer still costs its real time**
    /// — the controller charges the scheduler `bits × ticks-per-bit` either way
    /// — so a guest that polls a busy flag sees the same timing under both.
    /// What differs is only whether the individual edges exist.
    #[default]
    Transactional,

    /// SCK, MOSI and CS are driven as real wires, one edge per half bit period,
    /// paced by the scheduler.
    ///
    /// Slower, and necessary when anything else is watching the lines: a logic
    /// analyser model, a second slave sharing MOSI, or — the case this exists
    /// for — guest firmware that also bit-bangs the same pins through GPIO and
    /// would notice a controller that teleported a byte.
    Wired,
}

impl Link {
    /// Parse the spelling a machine description uses.
    #[must_use]
    pub fn from_name(name: &str) -> Option<Link> {
        match name {
            "transactional" => Some(Link::Transactional),
            "wired" => Some(Link::Wired),
            _ => None,
        }
    }

    /// The spelling a machine description uses.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Link::Transactional => "transactional",
            Link::Wired => "wired",
        }
    }

    /// Every spelling, for a validator's enumeration.
    pub const NAMES: &'static [&'static str] = &["transactional", "wired"];
}

impl fmt::Display for Link {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.name())
    }
}

// ---------------------------------------------------------------------------
// The fabric
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Where this module sits in the lock ladder
// ---------------------------------------------------------------------------

/// The rank an [`SpiBus`]'s own routing state takes.
///
/// **Not [`LockRank::BUS`]**, and the reason is worth writing down because the
/// name says otherwise. A CPU core holds its execution state across a guest
/// access — the RISC-V hart's session mutex is itself `LockRank::BUS` — so by
/// the time an MMIO write reaches a device, `BUS` is *already held*. A fabric
/// that also took `BUS` would be a lock-order violation on the first register
/// write, which is exactly what the ladder is for.
///
/// So the SPI fabric sits in the band between [`LockRank::BUS`] and
/// [`LockRank::DEVICE`], which is what [`LockRank::new`] exists for. The order
/// a transfer actually travels is:
///
/// ```text
///   CPU session (BUS 0x4000)
///     → SpiBus routing      (0x4400, here)
///       → SlavePins shifter (0x4800, SHIFTER_RANK)
///         → the slave's own state (DEVICE 0x5000)
///           → its output wires     (WIRE 0x6000)
/// ```
pub const FABRIC_RANK: LockRank = LockRank::new(0x4400);

/// The rank a [`SlavePins`] shift register takes.
///
/// Below the device's own state, because the shifter lock is deliberately held
/// across the call into the slave: reassembling a word and handing it over is
/// one step, and dropping the lock in the middle would let a second edge
/// interleave. See [`FABRIC_RANK`] for the whole ladder.
pub const SHIFTER_RANK: LockRank = LockRank::new(0x4800);

/// How many chip selects one bus routes.
///
/// Eight, because a controller's chip-select register is conventionally a byte
/// and nothing in this tree wants a ninth. A slave that asks for more is a
/// configuration error at construction, not a silent wrap.
pub const MAX_CHIP_SELECTS: usize = 8;

/// One SPI bus: a set of chip selects, each with at most one slave.
///
/// The fabric proper. It holds no timing and no clock — a bus is wires, and
/// *time belongs to the controller*, which is the only thing on the link with a
/// clock domain (`CLAUDE.md`: the scheduler owns time).
pub struct SpiBus {
    slaves: Mutex<[Option<Arc<dyn SpiSlave>>; MAX_CHIP_SELECTS]>,
    /// Which chip select is currently asserted, or [`MAX_CHIP_SELECTS`] for
    /// none. Published lock-free so a debug read never has to take the lock.
    active: AtomicU32,
}

impl fmt::Debug for SpiBus {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("SpiBus");
        s.field("active", &self.active.load(Ordering::Relaxed));
        match self.slaves.try_lock() {
            Some(slaves) => s.field("attached", &slaves.iter().filter(|s| s.is_some()).count()),
            None => s.field("attached", &"<in use>"),
        };
        s.finish()
    }
}

/// The `active` sentinel for "no chip select asserted".
const NO_SELECTION: u32 = MAX_CHIP_SELECTS as u32;

impl SpiBus {
    /// An empty bus.
    #[must_use]
    pub fn new() -> SpiBus {
        SpiBus {
            // `[None; N]` needs Copy, which `Option<Arc<_>>` is not.
            slaves: Mutex::with_rank(FABRIC_RANK, Default::default()),
            active: AtomicU32::new(NO_SELECTION),
        }
    }

    /// Put `slave` on chip select `cs`.
    ///
    /// # Errors
    ///
    /// [`crate::Error::Config`] if `cs` is out of range or already taken. Two
    /// slaves on one chip select is not a wiring style, it is a short.
    pub fn attach(&self, cs: ChipSelect, slave: Arc<dyn SpiSlave>) -> crate::Result<()> {
        let index = usize::from(cs.0);
        if index >= MAX_CHIP_SELECTS {
            return Err(crate::Error::Config {
                at: alloc::format!("{cs}"),
                message: alloc::format!("an SPI bus routes {MAX_CHIP_SELECTS} chip selects"),
            });
        }
        let mut slaves = self.slaves.lock();
        if slaves[index].is_some() {
            return Err(crate::Error::Config {
                at: alloc::format!("{cs}"),
                message: alloc::string::String::from(
                    "two devices on one SPI chip select; give one of them another `cs`",
                ),
            });
        }
        slaves[index] = Some(slave);
        Ok(())
    }

    /// Remove whatever is on `cs`, reporting whether there was anything.
    pub fn detach(&self, cs: ChipSelect) -> bool {
        let index = usize::from(cs.0);
        if index >= MAX_CHIP_SELECTS {
            return false;
        }
        self.slaves.lock()[index].take().is_some()
    }

    /// The slave on `cs`, if any.
    #[must_use]
    pub fn slave(&self, cs: ChipSelect) -> Option<Arc<dyn SpiSlave>> {
        let index = usize::from(cs.0);
        if index >= MAX_CHIP_SELECTS {
            return None;
        }
        self.slaves.lock()[index].clone()
    }

    /// Every occupied chip select, in order.
    #[must_use]
    pub fn attached(&self) -> Vec<ChipSelect> {
        let slaves = self.slaves.lock();
        (0..MAX_CHIP_SELECTS)
            .filter(|i| slaves[*i].is_some())
            .map(|i| ChipSelect(i as u8))
            .collect()
    }

    /// Which chip select is asserted, if any.
    #[must_use]
    pub fn selected(&self) -> Option<ChipSelect> {
        match self.active.load(Ordering::Relaxed) {
            NO_SELECTION => None,
            n => Some(ChipSelect(n as u8)),
        }
    }

    /// Assert `cs`, deasserting whatever was asserted before.
    ///
    /// A bus has one chip select active at a time by construction, which is
    /// what makes "the controller forgot to deassert" a modelled situation
    /// rather than an undetectable one.
    pub fn select(&self, cs: Option<ChipSelect>) {
        let want = cs.map_or(NO_SELECTION, |c| u32::from(c.0));
        let had = self.active.swap(want, Ordering::Relaxed);
        if had == want {
            return;
        }
        // Deassert first, then assert: a slave's `select(false)` is where it
        // commits a command, and it must run before the next one starts.
        //
        // The `Arc`s are cloned out and the lock is released before either
        // call — a slave may reach back into the machine from `select`, which
        // is the re-entrancy contract in `core::device`.
        let (old, new) = {
            let slaves = self.slaves.lock();
            let old = (had != NO_SELECTION)
                .then(|| slaves[had as usize].clone())
                .flatten();
            let new = (want != NO_SELECTION)
                .then(|| slaves[want as usize].clone())
                .flatten();
            (old, new)
        };
        if let Some(slave) = old {
            slave.select(false);
        }
        if let Some(slave) = new {
            slave.select(true);
        }
    }

    /// Put the selection back where a snapshot found it, telling nobody.
    ///
    /// For [`Device::load`](crate::core::device::Device::load) and nothing
    /// else. A chip select is a *line a master drives*, so — like every other
    /// driven level — it is not a chunk of its own: each master saves whether
    /// it holds the line and re-establishes it here while restoring itself.
    /// What the bus must not do is treat that as an edge. [`SpiBus::select`]
    /// only calls into a slave when the line actually moves, and a freshly
    /// built bus has moved to nothing, so a restoring master calling `select`
    /// would deliver a falling edge that never happened — and a slave's
    /// `select` is where it *begins a frame*. That is precisely how the
    /// `spi-flash` board lost a mid-frame flash on every restore: `stm32.spi`
    /// re-drove its `NSS`, the bus thought the part had just been selected,
    /// and `flash.spinor` started a fresh command over the one the snapshot had
    /// carefully preserved.
    ///
    /// A master that does **not** hold the line must not call this with
    /// [`None`]: that is the state a fresh bus is already in, and clearing
    /// would undo a sibling master that restored first. Only a claim is
    /// asserted, never a release. Two masters both claiming the line in one
    /// snapshot is a bus with two drivers on one wire — a short, which no
    /// encoding can resolve — and the last one restored wins.
    pub fn restore_select(&self, cs: Option<ChipSelect>) {
        // An out-of-range chip select is dropped rather than stored: `attach`
        // already refuses one, and `active` is a value `selected` hands back as
        // if it were routable.
        let want = cs
            .filter(|c| usize::from(c.0) < MAX_CHIP_SELECTS)
            .map_or(NO_SELECTION, |c| u32::from(c.0));
        self.active.store(want, Ordering::Relaxed);
    }

    /// Exchange one word with whichever slave is selected.
    ///
    /// Returns what came back on MISO. With nothing selected — or a chip select
    /// nothing answers — the result is all-ones, which is what a pulled-up,
    /// undriven MISO reads as. That is deliberately *not* an error: a
    /// controller clocking a bus with no slave on it is a perfectly ordinary
    /// thing for firmware to do while probing.
    pub fn transfer(&self, word: u32) -> u32 {
        self.transfer_wide(word, Lines::SINGLE)
    }

    /// Exchange one word, clocked on `lines` wires, with whichever slave is
    /// selected.
    ///
    /// [`transfer`](SpiBus::transfer) is this at [`Lines::SINGLE`]. The fabric
    /// does nothing with the width but hand it on: it is the *master's*
    /// statement about how it drove the pins for this phase, and only the part
    /// on the other end can say whether that was a command it understands.
    pub fn transfer_wide(&self, word: u32, lines: Lines) -> u32 {
        let Some(cs) = self.selected() else {
            return u32::MAX;
        };
        let Some(slave) = self.slave(cs) else {
            return u32::MAX;
        };
        // Outside the lock: the slave may remap, drive a wire or reach a
        // sibling from inside `transfer`.
        exchange_wide(&*slave, word, lines)
    }

    /// What the selected slave would return, without transferring anything.
    ///
    /// The debug-access path. Nothing observable changes.
    #[must_use]
    pub fn peek(&self) -> u32 {
        self.selected()
            .and_then(|cs| self.slave(cs))
            .map_or(u32::MAX, |s| s.peek())
    }

    /// Whether every attached slave agrees with `format`.
    ///
    /// Returns the first chip select that does not, so a caller can name it.
    /// A bus does not enforce this — a controller is entitled to clock a slave
    /// in the wrong mode, and the result should be garbage rather than a panic
    /// — but a machine that wants the check can make it at realize time.
    #[must_use]
    pub fn check_format(&self, format: Format) -> Option<ChipSelect> {
        let slaves = self.slaves.lock();
        (0..MAX_CHIP_SELECTS).find_map(|i| {
            let slave = slaves[i].as_ref()?;
            (slave.format() != format).then_some(ChipSelect(i as u8))
        })
    }
}

impl Default for SpiBus {
    fn default() -> SpiBus {
        SpiBus::new()
    }
}

/// The named rendezvous: how a controller and its slaves find each other.
///
/// Modelled on [`crate::host::chardev::ports`], and a seam for the same reason
/// — a machine description can hand two independently constructed devices only
/// a *name*, and `core::bus` (`ROADMAP.md` §4) does not exist yet. When it
/// does, this becomes its registry and nothing else here changes.
///
/// ```
/// # #[cfg(feature = "bus-spi")] {
/// use rsemu::bus::spi::buses;
/// use rsemu::core::HostObjects;
///
/// use std::sync::Arc;
///
/// let hosts = HostObjects::new();
/// let a = buses::open(&hosts, "spi0").unwrap();
/// let b = buses::open(&hosts, "spi0").unwrap();
/// assert!(Arc::ptr_eq(&a, &b), "the same name is the same bus");
///
/// // And a second build's `spi0` is a second bus, not this one.
/// let elsewhere = HostObjects::new();
/// let c = buses::open(&elsewhere, "spi0").unwrap();
/// assert!(!Arc::ptr_eq(&a, &c));
/// # }
/// ```
pub mod buses {
    use super::SpiBus;
    use alloc::string::String;
    use alloc::sync::Arc;
    use alloc::vec::Vec;

    use crate::core::error::Result;
    use crate::core::hosts::{HostKind, HostObjects};
    use crate::core::props::Props;

    /// The kind an SPI bus is filed under in a build's
    /// [`HostObjects`].
    pub const KIND: HostKind = HostKind::rendezvous("spi-bus");

    /// The an SPI bus `name` refers to in `hosts`, creating it on first mention.
    ///
    /// The **host** side of the rendezvous: called before the host starts
    /// driving a transfer, or after the build to pick up what a device opened.
    ///
    /// # Errors
    ///
    /// [`crate::Error::Config`] if another kind of host object is already open
    /// under that name, which is a collision between two host modules rather
    /// than anything a machine file can cause.
    pub fn open(hosts: &HostObjects, name: &str) -> Result<Arc<SpiBus>> {
        hosts.open(KIND, name, SpiBus::new)
    }

    /// The an SPI bus `name` refers to in the build these properties are being read
    /// for, creating it on first mention.
    ///
    /// The **device** side, called from `new(props)` — acquiring a host object
    /// is allocation, and [`core::hosts`](crate::core::hosts) argues why. A
    /// `Props` that belongs to no build gets a private one, so a device a unit
    /// test constructed directly still works and simply meets nobody.
    ///
    /// # Errors
    ///
    /// As [`open`].
    pub fn attach(props: &Props, name: &str) -> Result<Arc<SpiBus>> {
        props.host(KIND, name, SpiBus::new)
    }

    /// The an SPI bus called `name`, if it has been opened.
    ///
    /// # Errors
    ///
    /// As [`open`].
    pub fn get(hosts: &HostObjects, name: &str) -> Result<Option<Arc<SpiBus>>> {
        hosts.get(KIND, name)
    }

    /// Forget `name`, reporting whether there was one.
    ///
    /// Anything still holding the `Arc` keeps working; this only removes the
    /// table's own reference, so a later [`open`] of the same name is a fresh
    /// one.
    pub fn close(hosts: &HostObjects, name: &str) -> bool {
        hosts.close(KIND, name)
    }

    /// Every open name, in order.
    #[must_use]
    pub fn names(hosts: &HostObjects) -> Vec<String> {
        hosts.names(KIND)
    }
}

// ---------------------------------------------------------------------------
// The bit-level front end
// ---------------------------------------------------------------------------

/// What a [`Shifter`] did with an edge.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Shifted {
    /// A bit was captured and the word is still assembling.
    ///
    /// Carried rather than bare so a caller can offer them to
    /// [`SpiSlave::partial`], which is how a part that turns the data line
    /// around mid-word gets to answer in the frame that asked.
    Partial {
        /// How many bits of the word have arrived.
        bits: u8,
        /// Those bits, right-aligned.
        received: u32,
    },
    /// The clock moved, but on the edge this mode changes data rather than
    /// samples it. Nothing was captured.
    Edge,
    /// A whole word came in, and this is what went out in exchange.
    Word {
        /// The word received on MOSI.
        mosi: u32,
        /// The word the slave put on MISO during the same transfer.
        miso: u32,
    },
    /// The edge was ignored — not selected, or the clock did not move.
    Idle,
}

/// A serial-to-parallel shift register: SCK edges in, whole words out.
///
/// This is the piece that makes one device model serve both link styles. It
/// holds no clock and schedules nothing — it is told about edges by whoever is
/// driving them, and *that* is who owns the time.
///
/// # Which edge does what
///
/// With CPHA 0 the bit is *sampled* on the leading edge and *changed* on the
/// trailing one; with CPHA 1 it is the other way round. Only the sampling edge
/// advances the word, so a `Shifter` sees exactly `bits` sampling edges per
/// word regardless of mode.
///
/// # MISO
///
/// Full duplex means the outgoing word must be known *before* the incoming one
/// is complete, so the shifter is **preloaded**: [`Shifter::preload`] is called
/// when the chip select is asserted, and each completed word reloads it from
/// the slave's answer to the word just received. That is what real hardware
/// does — the shift register holds its outgoing word and shifts both ways at
/// once — and it is why [`SpiSlave::transfer`]'s return value is what was
/// *already* there rather than a reply.
///
/// [`Shifter::miso`] is the bit currently presented.
#[derive(Debug)]
pub struct Shifter {
    format: Format,
    /// Bits received so far, left-aligned into the word for MSB-first.
    rx: u32,
    /// Bits still to send, consumed from whichever end `order` says.
    tx: u32,
    /// How many sampling edges have landed in the current word.
    count: u8,
    /// Whether CS is asserted.
    selected: bool,
    /// The last SCK level seen, for edge detection.
    sck: Level,
    /// The level MOSI is being held at between edges.
    mosi: Level,
    /// Whether `tx` holds a real outgoing word. False before the first
    /// [`Shifter::preload`], and MISO reads as the pull-up until it is true.
    loaded: bool,
}

impl Shifter {
    /// A shifter framing words as `format` says, with SCK at its idle level and
    /// nothing selected.
    #[must_use]
    pub fn new(format: Format) -> Shifter {
        Shifter {
            format,
            rx: 0,
            tx: 0,
            count: 0,
            selected: false,
            sck: format.mode.idle_level(),
            mosi: Level::Low,
            loaded: false,
        }
    }

    /// The framing in use.
    #[must_use]
    pub const fn format(&self) -> Format {
        self.format
    }

    /// Change the framing, abandoning any word in progress.
    ///
    /// A controller whose guest rewrites its mode register mid-word does
    /// exactly this, and the half-assembled word is lost on real silicon too.
    pub fn set_format(&mut self, format: Format) {
        self.format = format;
        self.sck = format.mode.idle_level();
        self.abandon();
    }

    /// Whether a word is part-way through.
    #[must_use]
    pub const fn in_word(&self) -> bool {
        self.count > 0
    }

    /// How many bits of the current word have arrived.
    #[must_use]
    pub const fn bit_count(&self) -> u8 {
        self.count
    }

    /// Whether the chip select is asserted.
    #[must_use]
    pub const fn selected(&self) -> bool {
        self.selected
    }

    /// The level the shifter is presenting on MISO.
    ///
    /// All-ones is the idle state, so an unselected shifter presents `High` —
    /// the pull-up. Real parts tri-state instead; a wire with one driver
    /// cannot, and reading the pull-up is what the controller would see.
    #[must_use]
    pub fn miso(&self) -> Level {
        if !self.selected || !self.loaded {
            return Level::High;
        }
        let bit = match self.format.order {
            BitOrder::MsbFirst => {
                let shift = self.format.bits - 1 - self.count.min(self.format.bits - 1);
                (self.tx >> shift) & 1
            }
            BitOrder::LsbFirst => (self.tx >> self.count.min(self.format.bits - 1)) & 1,
        };
        Level::from_bool(bit != 0)
    }

    /// Hold MOSI at `level` until the next sampling edge.
    pub fn set_mosi(&mut self, level: Level) {
        self.mosi = level;
    }

    /// Load the word to be shifted out.
    ///
    /// Called when the chip select is asserted, and again — internally — from
    /// the slave's answer each time a word completes.
    pub fn preload(&mut self, word: u32) {
        self.tx = self.format.truncate(word);
        self.loaded = true;
    }

    /// The chip select changed.
    ///
    /// Returns the word that was in flight if deassertion abandoned one, so a
    /// device can implement the datasheet's own rule about short frames — the
    /// ST7272A's is §7.1(d): "If less than 16 bits of SCL are input while CS is
    /// low, the transferred data is ignored."
    pub fn set_select(&mut self, selected: bool) -> Option<u32> {
        if selected == self.selected {
            return None;
        }
        self.selected = selected;
        let partial = self.in_word().then_some(self.rx);
        self.abandon();
        partial
    }

    /// SCK moved to `level`.
    ///
    /// `exchange` is called when a word completes: it is handed the word just
    /// received and returns the one to shift out next. A closure rather than an
    /// `&dyn SpiSlave` because the shifter is also used *by* a controller,
    /// which has no slave to hand it.
    pub fn set_sck(&mut self, level: Level, mut exchange: impl FnMut(u32) -> u32) -> Shifted {
        if level == self.sck {
            return Shifted::Idle;
        }
        self.sck = level;
        if !self.selected {
            return Shifted::Idle;
        }
        if !self.format.mode.samples_on(level) {
            // The changing edge. Nothing is captured; MISO has already been
            // presented for the bit about to be sampled.
            return Shifted::Edge;
        }
        // Capture MOSI.
        match self.format.order {
            BitOrder::MsbFirst => {
                self.rx = (self.rx << 1) | u32::from(self.mosi.as_bool());
            }
            BitOrder::LsbFirst => {
                self.rx |= u32::from(self.mosi.as_bool()) << self.count;
            }
        }
        self.count += 1;
        if self.count < self.format.bits {
            return Shifted::Partial {
                bits: self.count,
                received: self.rx,
            };
        }
        let mosi = self.format.truncate(self.rx);
        let miso = self.tx;
        self.rx = 0;
        self.count = 0;
        // The next word's outgoing bits come from the slave's response to this
        // one, which is what a preloaded shift register does.
        self.preload(exchange(mosi));
        Shifted::Word { mosi, miso }
    }

    /// Throw away any word in progress and forget the preload.
    pub fn abandon(&mut self) {
        self.rx = 0;
        self.tx = 0;
        self.count = 0;
        self.loaded = false;
    }

    /// Everything a snapshot needs. Paired with [`Shifter::restore`].
    #[must_use]
    pub const fn snapshot(&self) -> (u32, u32, u8, bool, bool, bool, bool) {
        (
            self.rx,
            self.tx,
            self.count,
            self.selected,
            self.sck.is_high(),
            self.mosi.is_high(),
            self.loaded,
        )
    }

    /// Restore what [`Shifter::snapshot`] returned.
    pub fn restore(&mut self, state: (u32, u32, u8, bool, bool, bool, bool)) {
        let (rx, tx, count, selected, sck, mosi, loaded) = state;
        self.rx = rx;
        self.tx = tx;
        self.count = count.min(self.format.bits);
        self.selected = selected;
        self.sck = Level::from_bool(sck);
        self.mosi = Level::from_bool(mosi);
        self.loaded = loaded;
    }
}

// ---------------------------------------------------------------------------
// A slave's pins
// ---------------------------------------------------------------------------

/// Which of a slave's input pins a wire is connected to.
///
/// A device declares one [`crate::core::wire::WireSink`] per pin and tells this
/// module which by `line`, which is what
/// [`crate::core::device::SinkPin::line`] carries.
pub mod pin {
    /// The serial clock, `SCL` on the ST7272A.
    pub const SCK: u32 = 0;
    /// Data from the controller, `SDA` on a 3-wire part.
    pub const MOSI: u32 = 1;
    /// Chip select. **Active low on the wire**, as the pin on the part is.
    pub const CS: u32 = 2;
    /// The name a machine description writes for the clock pin.
    pub const SCK_NAME: &str = "sck";
    /// The name for the data-in pin.
    pub const MOSI_NAME: &str = "mosi";
    /// The name for the chip select.
    pub const CS_NAME: &str = "cs";
    /// The name for the data-out pin the slave drives.
    pub const MISO_NAME: &str = "miso";
}

/// A slave's wire-level pins: the bit-banging front end, ready made.
///
/// Wrap one of these around an `Arc<dyn SpiSlave>` and the device gains `sck`,
/// `mosi` and `cs` inputs and a `miso` output, with no protocol code of its
/// own. **This is what a peripheral needs in order to be driven by a GPIO
/// controller** — or by an SPI controller in [`Link::Wired`] mode, which is
/// electrically the same thing.
///
/// # Locking
///
/// The shifter takes [`SHIFTER_RANK`], which sits between [`LockRank::BUS`] and
/// [`LockRank::DEVICE`]; that constant's docs give the whole ladder and why
/// neither of the two named ranks would do. The lock is held across the call
/// into the slave on purpose — reassembling a word and handing it over is one
/// step — so the slave's own state must rank *below* it, which `DEVICE` does.
///
/// The chip-select path releases the shifter before calling the slave, because
/// `select` is where a part commits a command and may reach further
/// ([`crate::core::device`], the re-entrancy contract).
pub struct SlavePins {
    slave: Arc<dyn SpiSlave>,
    shifter: Mutex<Shifter>,
    /// The MISO output, connected at realize time.
    miso: Mutex<Option<WireSource>>,
    /// The level MISO is being held at. An atomic so a debug read is free.
    miso_level: AtomicBool,
    /// Every input pin handed out by [`SlavePins::sink`].
    ///
    /// **A net holds only a weak reference to its sinks** (`core::device`),
    /// which is what stops an IRQ/ack loop leaking — so a sink nobody else
    /// holds is dropped the instant it is handed over, and the wire silently
    /// delivers to nothing. Keeping them here is the strong half of that
    /// arrangement, and the device owning its own pins is exactly what §4.3
    /// intends.
    pins: Mutex<Vec<Arc<PinSink>>>,
    /// The master delivering this part's frames late, if one is
    /// ([`SlavePins::set_upstream`]). Weak: the master holds these pins
    /// through its nets already, and a strong edge back would be a cycle.
    upstream: Mutex<Option<Weak<dyn SpiUpstream>>>,
}

impl fmt::Debug for SlavePins {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("SlavePins")
            .field("slave", &self.slave)
            .field(
                "miso",
                &Level::from_bool(self.miso_level.load(Ordering::Relaxed)),
            )
            .finish_non_exhaustive()
    }
}

impl SlavePins {
    /// Pins for `slave`, framing words the way it asks.
    #[must_use]
    pub fn new(slave: Arc<dyn SpiSlave>) -> SlavePins {
        let format = slave.format();
        SlavePins {
            slave,
            shifter: Mutex::with_rank(SHIFTER_RANK, Shifter::new(format)),
            miso: Mutex::with_rank(LockRank::WIRE, None),
            miso_level: AtomicBool::new(true),
            pins: Mutex::with_rank(LockRank::WIRE, Vec::new()),
            upstream: Mutex::with_rank(LockRank::WIRE, None),
        }
    }

    /// Name the master whose edges reach these pins late, or `None` for one
    /// that delivers each at its instant.
    ///
    /// What a master does once [`frame_peers`] has passed it; derived state,
    /// never in a snapshot, and set again whenever the master decides again.
    pub fn set_upstream(&self, upstream: Option<Weak<dyn SpiUpstream>>) {
        *self.upstream.lock() = upstream;
    }

    /// Bring the master up to the present before acting on a pin it does not
    /// drive.
    ///
    /// Free when no master is delivering late. A part that declares
    /// [`SpiSlave::frame_level`] calls this from every input pin of its own —
    /// a `D/C̅`, a reset — before it acts on the level; the chip select calls
    /// it here.
    pub fn catch_up(&self) {
        let upstream = self.upstream.lock().as_ref().and_then(Weak::upgrade);
        if let Some(upstream) = upstream {
            upstream.catch_up();
        }
    }

    /// The MISO output, if one is connected.
    fn miso_port(&self) -> Option<WireSource> {
        self.miso.lock().clone()
    }

    /// How many of the pins handed out answer `line`.
    fn handed_out(&self, line: u32) -> usize {
        self.pins.lock().iter().filter(|p| p.line == line).count()
    }

    /// The device these pins belong to.
    #[must_use]
    pub fn slave(&self) -> &Arc<dyn SpiSlave> {
        &self.slave
    }

    /// Connect the MISO output.
    pub fn connect_miso(&self, source: WireSource) {
        *self.miso.lock() = Some(source);
        self.publish_miso();
    }

    /// The level MISO is being driven to.
    #[must_use]
    pub fn miso_level(&self) -> Level {
        Level::from_bool(self.miso_level.load(Ordering::Relaxed))
    }

    /// Re-drive MISO from whatever the shifter is presenting.
    ///
    /// Also the realize-sweep answer for the `miso` pin
    /// ([`crate::core::device::Device::announce`]).
    pub fn publish_miso(&self) {
        let level = self.shifter.lock().miso();
        self.miso_level.store(level.is_high(), Ordering::Relaxed);
        let port = self.miso.lock().clone();
        if let Some(port) = port {
            port.set(level);
        }
    }

    /// Drive one of the input pins.
    ///
    /// `line` is one of [`pin::SCK`], [`pin::MOSI`], [`pin::CS`]. An unknown
    /// line is ignored rather than panicking: a machine description that wires
    /// something odd is a config error the validator reports, not a crash.
    pub fn drive(&self, line: u32, level: Level) {
        match line {
            pin::MOSI => {
                self.shifter.lock().set_mosi(level);
                // MOSI does not move the word on, so MISO cannot change.
                return;
            }
            pin::CS => {
                // A chip select may come from a GPIO rather than the master,
                // and the edges that fell before it moved must land first.
                self.catch_up();
                // CS is active low on the pin: the ST7272A's frame runs from
                // the falling edge to the next rising one (datasheet §7.1(b)).
                let selected = level.is_low();
                let moved = {
                    let mut shifter = self.shifter.lock();
                    let was = shifter.selected();
                    shifter.set_select(selected);
                    (was != shifter.selected()).then(|| shifter.selected())
                };
                let Some(moved) = moved else {
                    // The line did not move. Re-driving a level a wire already
                    // holds must not look like a fresh frame to the part.
                    return;
                };
                // Outside the lock: `select` is where a part commits a command
                // and it may reach back into the machine.
                self.slave.select(moved);
                if moved {
                    // Preload the outgoing word before the first clock edge.
                    // With CPHA 0 the controller samples MISO on the *leading*
                    // edge of bit 0, so a shift register that only loaded on
                    // the first edge would present the pull-up for that bit.
                    let word = self.slave.peek();
                    self.shifter.lock().preload(word);
                }
                self.publish_miso();
                return;
            }
            pin::SCK => {}
            _ => return,
        }

        // SCK. The closure reaches the slave, and the shifter lock is held
        // while it runs — which is why it is the *only* outward call this path
        // makes, and why `SpiSlave` implementors mutate their own state and
        // defer anything else (`core::device`, the re-entrancy contract).
        let shifted = {
            let mut shifter = self.shifter.lock();
            let slave = &self.slave;
            // `transfer` returns the word that just went *out*, which the
            // shifter has already sent; what it needs next is whatever the
            // slave has loaded now. Asking for both is what keeps this path
            // and `SpiBus::transfer` telling the same story.
            shifter.set_sck(level, |word| {
                slave.transfer(word);
                slave.peek()
            })
        };
        if let Shifted::Partial { bits, received } = shifted {
            // Each shifter lock is its own statement, deliberately. A guard
            // taken in an `if` condition lives to the end of the whole `if`, so
            // folding these into one `&&` chain re-enters a `LockRank::BUS`
            // mutex while still holding it — which the ladder catches, and
            // which would be a deadlock on a threaded backend.
            let msb_first = self.shifter.lock().format().order == BitOrder::MsbFirst;
            if msb_first && self.slave.turnaround() == Some(bits) {
                // Outside the shifter lock: a part answering mid-word may reach
                // its own registers, and this is the moment it learns the
                // address.
                if let Some(word) = self.slave.partial(bits, received) {
                    self.shifter.lock().preload(word);
                }
            }
        }
        self.publish_miso();
    }

    /// A sink for one input pin, for [`crate::core::device::Device::sink`].
    ///
    /// The returned pin is **also kept here**, because the net that receives it
    /// holds only a weak reference; see the field's own note.
    #[must_use]
    pub fn sink(self: &Arc<Self>, line: u32) -> Arc<dyn WireSink> {
        let pin = Arc::new(PinSink {
            pins: Arc::downgrade(self),
            line,
        });
        self.pins.lock().push(Arc::clone(&pin));
        pin as Arc<dyn WireSink>
    }

    /// Reset to power-on: nothing selected, SCK idle, no word in flight.
    pub fn reset(&self) {
        let format = self.slave.format();
        {
            let mut shifter = self.shifter.lock();
            shifter.set_format(format);
            shifter.set_select(false);
        }
        self.publish_miso();
    }

    /// Everything a snapshot needs.
    #[must_use]
    pub fn snapshot(&self) -> (u32, u32, u8, bool, bool, bool, bool) {
        self.shifter.lock().snapshot()
    }

    /// Restore what [`SlavePins::snapshot`] returned.
    pub fn restore(&self, state: (u32, u32, u8, bool, bool, bool, bool)) {
        self.shifter.lock().restore(state);
        self.publish_miso();
    }
}

/// One pin of a [`SlavePins`], as the wire graph sees it.
///
/// It holds the pins **weakly**. [`SlavePins`] keeps every sink it hands out
/// (see its `pins` field), so a strong reference back would make a wired
/// slave a cycle of its own that no drop of the device could reach. A sink
/// whose pins are gone is a pad with nothing behind it: the edge is lost.
struct PinSink {
    pins: Weak<SlavePins>,
    line: u32,
}

impl fmt::Debug for PinSink {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("PinSink").field("line", &self.line).finish()
    }
}

impl WireSink for PinSink {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        if let Some(pins) = self.pins.upgrade() {
            pins.drive(self.line, level);
        }
    }

    fn as_any(&self) -> Option<&dyn core::any::Any> {
        Some(self)
    }
}

// ---------------------------------------------------------------------------
// Frame-level delivery
// ---------------------------------------------------------------------------

/// The nets a wired master drives and listens on, as [`frame_peers`] asks
/// about them.
#[derive(Debug, Clone, Copy)]
pub struct MasterNets<'a> {
    /// Every output net the master drives: `SCK`, `MOSI` and each chip
    /// select it has connected.
    pub outputs: &'a [&'a Wire],
    /// The drivers of the master's MISO input, as the realizer named them to
    /// its sink. Empty when nothing is wired there.
    pub miso_sources: &'a [WireId],
}

/// The parts a wired master may clock a frame at a time, or `None` when
/// something on its nets would see the difference.
///
/// The module docs' *Frame-level delivery* gives the rule in prose; this is
/// it in code. `own_miso` recognises the master's own MISO input among the
/// sinks of a part's MISO net, by [`WireSink::as_any`] and the pin's line.
///
/// Only a decision: the caller names itself to each returned part through
/// [`SlavePins::set_upstream`].
#[must_use]
pub fn frame_peers(
    nets: MasterNets<'_>,
    own_miso: &dyn Fn(&dyn WireSink, u32) -> bool,
) -> Option<Vec<Arc<SlavePins>>> {
    let mut peers: Vec<Arc<SlavePins>> = Vec::new();
    // How many of each part's clock and data pins were found on the master's
    // nets, index for index with `peers`.
    let mut found: Vec<(usize, usize)> = Vec::new();
    for wire in nets.outputs {
        if wire.sources().len() != 1 {
            // A second driver: what the part sees is no longer only ours.
            return None;
        }
        let ok = wire.all_sinks(|sink, _line| {
            let Some(pin) = sink.as_any().and_then(|a| a.downcast_ref::<PinSink>()) else {
                return false;
            };
            let Some(pins) = pin.pins.upgrade() else {
                // A pad with nothing behind it observes nothing.
                return true;
            };
            if !pins.slave.frame_level() {
                return false;
            }
            let at = if let Some(at) = peers.iter().position(|p| Arc::ptr_eq(p, &pins)) {
                at
            } else {
                peers.push(pins);
                found.push((0, 0));
                peers.len() - 1
            };
            match pin.line {
                pin::SCK => found[at].0 += 1,
                pin::MOSI => found[at].1 += 1,
                _ => {}
            }
            true
        });
        if !ok {
            return None;
        }
    }
    // Each part's clock and data come from this master and nothing else: a
    // `SCK` pin it handed out to some other net would be clocked at instants.
    for (pins, &(sck, mosi)) in peers.iter().zip(&found) {
        if pins.handed_out(pin::SCK) != sck || pins.handed_out(pin::MOSI) != mosi {
            return None;
        }
    }
    // MISO: driven by these parts and nobody else, and heard by the master
    // alone — anything else listening would hear each bit at the instant the
    // part shifted it, and that instant is late.
    let misos: Vec<WireSource> = peers.iter().filter_map(|p| p.miso_port()).collect();
    let ours = |id: &WireId| misos.iter().any(|port| port.id() == *id);
    for port in &misos {
        let wire = port.wire();
        if !wire.sources().iter().all(ours) || !wire.all_sinks(|sink, line| own_miso(sink, line)) {
            return None;
        }
    }
    if !nets.miso_sources.iter().all(ours) {
        return None;
    }
    Some(peers)
}

/// Whether anything but the master sees a frame's end on a frame-level link
/// to `peers`, as [`frame_peers`] returned them: some part that has not said
/// [`SpiSlave::seen_only_through_master`].
///
/// No parts at all hear nothing. What the master itself raises at a frame's
/// end — an interrupt, a DMA request — is the master's to add.
#[must_use]
pub fn frame_end_heard(peers: &[Arc<SlavePins>]) -> bool {
    peers.iter().any(|p| !p.slave.seen_only_through_master())
}
