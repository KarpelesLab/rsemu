//! The STM32 true random number generator.
//!
//! Three registers — `CR`, `SR`, `DR` — and one determinism problem. Firmware
//! enables the block, polls `SR.DRDY` and reads `DR`; a mbedTLS or a lwIP port
//! does it on its first TLS handshake, and a part without it is a spin that
//! never ends.
//!
//! # Where the numbers come from, and why that is the interesting part
//!
//! Not from the host. `ROADMAP.md` §0 says a machine run twice produces a
//! bit-identical state hash, and reading a host entropy source would be a
//! wall-clock read by another name. So the stream is
//! [`core::rand::Stream`](crate::core::rand::Stream) — a seeded SplitMix64,
//! shared with `virtio-rng` rather than written out twice — started from
//! [`derive_seed`] of the board's `seed` property and **this instance's path**.
//!
//! That derivation is the whole of the seed design and it is worth stating
//! plainly, because the next two crypto peripherals will copy it:
//!
//! * A seed is not an input *arriving* at an instant, so it is not something
//!   [`core::record`](crate::core::record) can log. That module's own table
//!   files guest-visible randomness under *already deterministic*, not under
//!   an unsealed door. A seed is part of the machine's **initial state**, and
//!   initial state is written in the machine description.
//! * The precedent for "a number that would otherwise come from the host is
//!   written in the board file" is already in this directory: `st.rtc`'s
//!   `epoch`, for exactly this reason, in exactly this board.
//! * A board therefore declares **one** number — `param seed = 1` — and hands
//!   it to every device that needs one. That is the machine-level knob, and
//!   `rsemu run … -p seed=7` overrides it for a run without any new grammar,
//!   `RealizeOptions` field or CLI flag.
//! * What a bare property cannot give is *distinctness*: two `st.rng` objects
//!   handed the same number would deal the guest the same words twice, which
//!   looks like working hardware until firmware compares them. That is fixed
//!   here rather than in the machine, by mixing [`RealizeCtx::path`] — the
//!   snapshot chunk key, so it is stable for the life of the machine and a
//!   restored snapshot derives the same number.
//!
//! None of this is a security primitive. A guest that needs unpredictable
//! bytes must not ask an emulator whose purpose is to do the same thing twice.
//!
//! # The registers
//!
//! | Offset | Register | Bits |
//! | --- | --- | --- |
//! | `0x00` | `CR` | `RNGEN` 2, `IE` 3, `CED` 5 — the last only where the part has it |
//! | `0x04` | `SR` | `DRDY` 0, `CECS` 1, `SECS` 2, `CEIS` 5, `SEIS` 6 |
//! | `0x08` | `DR` | `RNDATA[31:0]`, read-only |
//!
//! `CED` (clock error detection **disable**) arrived with the L4 and is on the
//! L4+/G0/G4/H7/WB parts; an F4 has no such bit and this model does not invent
//! one, which is why it is the `ced` property rather than an assumption. The
//! four `SR` error bits are the same on every part.
//!
//! # The `u5` variant
//!
//! The STM32U5's RNG (RM0456, the RNG chapter; `RNG_TypeDef` and the
//! `RNG_CR_*` definitions in ST CMSIS `stm32u585xx.h`, Apache-2.0) is the same
//! three registers grown two more and a `CR` full of conditioning
//! configuration:
//!
//! | Offset | Register | Bits |
//! | --- | --- | --- |
//! | `0x00` | `CR` | as above, plus `ARDIS` 7, `RNG_CONFIG3` 8–11, `NISTC` 12, `RNG_CONFIG2` 13–15, `CLKDIV` 16–19, `RNG_CONFIG1` 20–25, `CONDRST` 30, `CONFIGLOCK` 31 |
//! | `0x0C` | `NSCR` | `EN_OSC1`…`EN_OSC6`, three bits each |
//! | `0x10` | `HTCR` | `HTCFG[31:0]` |
//!
//! What firmware depends on is the **conditioning reset**. `HAL_RNG_Init`
//! writes `CR` with `CONDRST` set and its configuration, writes `HTCR` and
//! `NSCR`, clears `CONDRST`, and then *spins until `CONDRST` reads zero*
//! before setting `RNGEN` and waiting for `DRDY`. Here `CONDRST` reads back
//! what was written, so the spin ends on its first read. While it is set
//! the block generates nothing; setting it discards the pending word and
//! the two current error statuses, and releasing it with `RNGEN` set starts
//! generation again — so it is also the U5's seed-error recovery, alongside
//! the older `RNGEN` toggle.
//!
//! The configuration fields (`CED`, `ARDIS`, `RNG_CONFIG1..3`, `NISTC`,
//! `CLKDIV`) take a write only while `CONDRST` is set, by that write or
//! already, and not at all once `CONFIGLOCK` is; `CONFIGLOCK` sets and stays
//! set until reset. `NSCR` and `HTCR` are likewise frozen by `CONFIGLOCK`.
//! All of it is stored and read back and none of it changes the numbers: the
//! stream is the stream. `ARDIS`'s automatic seed-error recovery is not
//! modelled, and every field resets to zero here except `NSCR`, which comes
//! up with all oscillators enabled (`0x0003_FFFF`); HAL writes all three
//! registers before it uses them.
//!
//! # Timing
//!
//! `DRDY` sets `latency` ticks of the device's own clock domain after `RNGEN`
//! goes high, and `latency` ticks after each `DR` read. The default is **40**,
//! which is the manual's figure: a new random number is available every forty
//! periods of `RNG_CLK`. A board puts the RNG clock on the device
//! (`clock = hse * 6`, the F4's 48 MHz PLL48CLK) and the tick count is then a
//! real duration rather than a number of scheduler rounds.
//!
//! The block is [lazily advanced](crate::core::sched): it registers no event
//! loop, and the scheduler catches it up before the guest's poll of `SR` is
//! answered. Nothing here sleeps and nothing reads the host clock.
//!
//! # When a word's instant is published
//!
//! Only when something has to see the word land *at* its instant (#125). A
//! word changes `SR.DRDY` and `DR`, and nothing else unless `CR.IE` is set:
//! then the interrupt line rises with it, and the scheduler has to come back
//! at that tick to raise it. With `IE` clear, every observer of the word is
//! a read, and a read catches the block up to where its maker stands before
//! it is answered — through the live view of a processor on its own crystal,
//! and at the accessor's position ([`LazyLink::accessor_tick`]) on a crystal
//! it shares, as `st.tim` and `st.iwdg` place theirs. So `DRDY` reads set
//! from exactly the tick it always did, and the word is the stream's next
//! either way. Publishing the instant anyway cost a scheduler round per word,
//! which a firmware drawing a megabyte by polling `DRDY` paid a quarter of a
//! million times.
//!
//! The other observer is [`core::idle`](crate::core::idle). A poll of `SR` is
//! steady ([`MemOps::steady_read`]), and a skip of it is exact only if it
//! stops short of the tick `DRDY` sets. So the word's instant is still
//! published, as the tick a read's answer next changes
//! ([`Device::next_read_change_tick`]): a skip stops short of that, and a
//! round does not end at it. Skipping on or off, the rounds are the same.
//! The seed and clock errors need no event of their own: both set on the
//! `RNGEN` write that starts the block.
//!
//! # The clock
//!
//! Two *inputs* arrive from the reset and clock controller — `enable`, which
//! is `RCC_AHB2ENR.RNGEN`, bit 6 (RM0090 §7.3.11), and `reset`, which is
//! `RCC_AHB2RSTR.RNGRST`, the same bit of the AHB2 peripheral reset register.
//! Those are RCC's bits and not `CR`'s: `CR.RNGEN` is the guest switching the
//! block on, and it cannot even be written while the clock is off. A board
//! draws the two wires or it does not; an undrawn `enable` leaves the block
//! clocked. [`gate`] has the rules.
//!
//! Gating this one stops it **counting**, which is the half a register model
//! would get wrong. `CR`, `SR` and `DR` answer zero and drop writes, and the
//! forty periods of `RNG_CLK` a word takes stop elapsing, because there is no
//! `RNG_CLK` to count: the deadline slides forward with the cursor for as long
//! as the gate is shut, so a word that was ten periods away is still ten
//! periods away when the clock comes back. The block resumes where it stopped
//! rather than dealing every word it "owes" in one go, and the stream does not
//! advance meanwhile — how long a guest left its RNG clock off does not change
//! which numbers it gets.
//!
//! # `DR` and the debugger
//!
//! This is the sharpest instance in the tree of `ROADMAP.md` §15's invariant 5:
//! **a debug read must not pop a FIFO, clear a status bit or advance a
//! pointer.** A memory-window refresh in a debugger that consumed a word would
//! change the numbers the guest gets, and the guest cannot tell.
//!
//! So the word is drawn from the stream *when `DRDY` sets*, not when `DR` is
//! read, and it sits in `dr` until somebody takes it. A debug read returns that
//! held word and touches nothing else — not `DRDY`, not the stream position,
//! not the deadline, and not even the lazy catch-up. A guest read returns the
//! same word, clears `DRDY` and arms the next one. Reading `DR` with `DRDY`
//! clear reads zero either way and consumes nothing.
//!
//! # Errors, and why they are a property
//!
//! `SECS`/`SEIS` and `CECS`/`CEIS` are what a driver's error path is written
//! against, and a model in which they can never set is a model in which that
//! path is never executed. They do not happen spontaneously here — a
//! spontaneous one would be non-determinism by the back door — so `fault`
//! injects one, once per reset, on the `RNGEN` edge that starts the block:
//!
//! * `fault = "seed"` sets `SECS` and `SEIS`, and generation **stops**: no
//!   further `DRDY`. Recovery is the manual's: clear `SEIS` by writing zero to
//!   it, then clear and set `RNGEN` to reinitialize and restart the RNG.
//!   Clearing `SEIS` alone does nothing, which is the part of the sequence
//!   drivers get wrong.
//! * `fault = "clock"` sets `CECS` and `CEIS` and generation **continues** —
//!   the RNG clock being too slow does not stop the block, it means the
//!   numbers should not be trusted. `CEIS` is cleared by writing zero to it and
//!   `CECS` by the condition going away, which here is `RNGEN` going low.
//!   With `CR.CED` set, clock error detection is off and neither bit sets.
//!
//! One injection per reset, deliberately: a permanently faulted block is a
//! board that cannot get past its own entropy check, and what a test needs is
//! to see the error path taken and then recovered from.
//!
//! # Sources
//!
//! ST **RM0090** rev 21 §24 "Random number generator (RNG)" for the F4 block —
//! the register map, the forty-period figure, the two error conditions and the
//! seed-error recovery sequence — and ST **RM0351** rev 9 §26 for the L4's
//! `CED` bit; ST **RM0456** for the U5's, as above. RM0090 **Table 62** gives the interrupt position, which lives in
//! the board file and not here. No emulator source of any licence was
//! consulted (`ROADMAP.md` §1).
//!
//! [`derive_seed`]: crate::core::rand::derive_seed
//! [`RealizeCtx::path`]: crate::core::device::RealizeCtx::path

use alloc::boxed::Box;
use alloc::format;
use alloc::string::String;
use alloc::sync::Arc;
use core::fmt;

use crate::core::device::{
    Device, DeviceClass, Export, ExportId, PropertySpec, RealizeCtx, ResetKind, SinkPin,
};
use crate::core::entropy::EntropyMeter;
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::rand::{Stream, derive_seed};
use crate::core::sched::{LazyHandle, LazyLink};
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicBool, AtomicU64, LockRank, Mutex, Ordering};
use crate::core::value::{Endian, Width};
use crate::core::wire::{Level, WireId, WireSource};
use crate::dev::stm32::gate::{self, ClockGate, Gated};
use crate::machine::Instance;
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};

/// The class name a machine description writes.
const CLASS_NAME: &str = "st.rng";

/// The snapshot chunk version. Bump it with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// The name of the interrupt pin a board wires to its NVIC.
pub const IRQ_PIN: &str = "irq";

/// How many bytes the block decodes: `CR`, `SR`, `DR`. The kilobyte RM0090
/// Table 1 allots it is a hole above that, so a wrong offset faults rather than
/// answering something plausible.
pub const REGISTER_BYTES: u64 = 0x0c;

/// How many bytes the `u5` block decodes: through `HTCR`.
pub const REGISTER_BYTES_U5: u64 = 0x14;

/// `CR.ARDIS`, bit 7 (`u5`).
const CR_ARDIS: u32 = 1 << 7;
/// `CR.RNG_CONFIG3`, `NISTC`, `RNG_CONFIG2`, `CLKDIV`, `RNG_CONFIG1`: bits
/// 8–25 (`u5`).
const CR_CONFIG: u32 = 0x03ff_ff00;
/// `CR.CONDRST`, bit 30 (`u5`): the conditioning soft reset.
const CR_CONDRST: u32 = 1 << 30;
/// `CR.CONFIGLOCK`, bit 31 (`u5`): freeze the configuration until reset.
const CR_CONFIGLOCK: u32 = 1 << 31;
/// The `u5` `CR` fields a write reaches only while `CONDRST` is set.
const CR_PROTECTED: u32 = CR_CED | CR_ARDIS | CR_CONFIG;
/// `NSCR`'s six three-bit oscillator enables.
const NSCR_MASK: u32 = 0x0003_ffff;
/// `NSCR`'s reset value: every oscillator enabled.
const NSCR_RESET: u32 = NSCR_MASK;

/// Which register file the block has.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[non_exhaustive]
pub enum Variant {
    /// `CR`, `SR`, `DR` — the F4, and with `ced` the L4/G4/H7/WB.
    #[default]
    F4,
    /// The STM32U5: `CONDRST`, `CONFIGLOCK` and the conditioning fields in
    /// `CR`, plus `NSCR` and `HTCR`.
    U5,
}

/// `CR.RNGEN`, bit 2.
const CR_RNGEN: u32 = 1 << 2;
/// `CR.IE`, bit 3.
const CR_IE: u32 = 1 << 3;
/// `CR.CED`, bit 5: clock error detection **disable**, on the parts that have
/// it.
const CR_CED: u32 = 1 << 5;

/// `SR.DRDY`, bit 0.
const SR_DRDY: u32 = 1 << 0;
/// `SR.CECS`, bit 1: the clock error's current status, hardware-driven.
const SR_CECS: u32 = 1 << 1;
/// `SR.SECS`, bit 2: the seed error's current status, hardware-driven.
const SR_SECS: u32 = 1 << 2;
/// `SR.CEIS`, bit 5: the latched clock error, cleared by writing zero.
const SR_CEIS: u32 = 1 << 5;
/// `SR.SEIS`, bit 6: the latched seed error, cleared by writing zero.
const SR_SEIS: u32 = 1 << 6;

/// "It takes 40 periods of the RNG_CLK clock signal between two consecutive
/// random numbers" — RM0090 §24.3.
const DEFAULT_LATENCY: u64 = 40;

/// A deadline that is not set.
const NO_DEADLINE: u64 = u64::MAX;

// ---------------------------------------------------------------------------
// Faults
// ---------------------------------------------------------------------------

/// Which error a `fault` property arms, for a driver's error path.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Fault {
    /// The block works. The default, and what a real part does.
    #[default]
    None,
    /// One seed error on the first enable: `SECS`, `SEIS`, and no more data
    /// until `RNGEN` is toggled.
    Seed,
    /// One clock error on the first enable: `CECS`, `CEIS`, and data anyway.
    Clock,
}

impl Fault {
    /// The spelling a machine file writes.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Fault::None => "none",
            Fault::Seed => "seed",
            Fault::Clock => "clock",
        }
    }

    /// Parse one.
    fn parse(text: &str) -> Option<Fault> {
        match text {
            "none" => Some(Fault::None),
            "seed" => Some(Fault::Seed),
            "clock" => Some(Fault::Clock),
            _ => None,
        }
    }
}

// ---------------------------------------------------------------------------
// State
// ---------------------------------------------------------------------------

/// Everything the guest can see or change, plus the stream's position.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    /// `CR`, as written.
    cr: u32,
    /// `SR`, as the hardware and the software between them leave it.
    sr: u32,
    /// The word sitting in `DR`. Drawn when `DRDY` set, so a debug read can see
    /// it without moving anything.
    dr: u32,
    /// When the next word lands, in this device's ticks; [`NO_DEADLINE`] for
    /// "nothing is coming".
    ready_at: u64,
    /// Where the device has advanced to, in its own clock domain.
    tick: u64,
    /// The generator, position included.
    stream: Stream,
    /// Whether the configured `fault` is still waiting for an `RNGEN` edge.
    armed: bool,
    /// `NSCR` (`u5`).
    nscr: u32,
    /// `HTCR` (`u5`).
    htcr: u32,
}

impl State {
    /// The reset state of a block seeded with `stream`.
    fn reset(stream: Stream, fault: Fault) -> State {
        State {
            cr: 0,
            sr: 0,
            dr: 0,
            ready_at: NO_DEADLINE,
            tick: 0,
            stream,
            armed: fault != Fault::None,
            nscr: NSCR_RESET,
            htcr: 0,
        }
    }

    /// Whether the block is switched on — and, on a `u5`, not held in its
    /// conditioning reset. `CONDRST` cannot be set on the other variants.
    const fn enabled(&self) -> bool {
        self.cr & CR_RNGEN != 0 && self.cr & CR_CONDRST == 0
    }

    /// Whether a seed error is standing, which is what stops generation.
    const fn halted(&self) -> bool {
        self.sr & SR_SECS != 0
    }

    /// Whether an enabled interrupt condition is standing.
    ///
    /// "An interrupt is generated when DRDY = 1, SEIS = 1 or CEIS = 1"
    /// (RM0090 §24.3.1, `CR.IE`).
    const fn irq_pending(&self) -> bool {
        self.cr & CR_IE != 0 && self.sr & (SR_DRDY | SR_SEIS | SR_CEIS) != 0
    }
}

// ---------------------------------------------------------------------------
// The register block
// ---------------------------------------------------------------------------

/// The register block, as something an address space can dispatch to.
struct Registers {
    state: Mutex<State>,
    /// How many ticks a word takes.
    latency: u64,
    /// Whether the part has `CR.CED`.
    ced: bool,
    /// Which register file.
    variant: Variant,
    /// Which error the board asked for, if any.
    fault: Fault,
    /// The interrupt output, taken at realize.
    irq: Mutex<Option<WireSource>>,
    /// The catch-up handle the access paths sync through (§4.2).
    lazy: LazyLink,
    /// [`State::tick`], republished on every change: the scheduler asks
    /// [`Device::current_tick`] with its slot held at
    /// [`LockRank::LEAF`](crate::core::sync::LockRank::LEAF), so that call may
    /// not take a lock.
    tick: AtomicU64,
    /// The absolute tick of the next word, or [`u64::MAX`] for none —
    /// whether or not anything needs it at its instant. Same no-lock rule.
    next_word: AtomicU64,
    /// [`Registers::next_word`] when something needs the word at its
    /// instant (`Registers::publish`), and [`u64::MAX`] otherwise: the event
    /// the scheduler is told. Same no-lock rule.
    next_event: AtomicU64,
    /// Publish every word's instant whatever `IE` says: what this block did
    /// before #125, kept so that a test can hold the two to each other
    /// ([`Rng::set_eager_events`]). Not machine state.
    eager: AtomicBool,
    /// `RCC_AHB2ENR.RNGEN` and `RCC_AHB2RSTR.RNGRST`, as a board's wires
    /// deliver them.
    gate: ClockGate,
    /// How many words the guest has popped out of `DR`, published as
    /// [`ExportId::ENTROPY_METER`]. Observation only: never read here, never
    /// saved, untouched by reset.
    meter: Arc<EntropyMeter>,
}

impl fmt::Debug for Registers {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Registers");
        s.field("latency", &self.latency)
            .field("ced", &self.ced)
            .field("fault", &self.fault);
        match self.state.try_lock() {
            Some(state) => s.field("state", &*state),
            None => s.field("state", &"<locked>"),
        };
        s.finish()
    }
}

impl Registers {
    /// Republish what the lock-free lazy surface reads.
    ///
    /// Called from inside every critical section that can move the tick or
    /// change when the next word lands.
    fn publish(&self, state: &State) {
        self.tick.store(state.tick, Ordering::Relaxed);
        // The contract says a reported event is strictly in the future, or
        // catch-up makes no progress and the device stalls where it stands.
        //
        let word = if state.ready_at <= state.tick {
            NO_DEADLINE
        } else {
            state.ready_at
        };
        self.next_word.store(word, Ordering::Relaxed);
        // And an *event* only if something needs the word at its instant
        // (the module's *When a word's instant is published*): the
        // interrupt. A write that sets `IE` with a word pending republishes
        // on its way out, and the access's settle ends the writer's round
        // at the word.
        let needed = state.cr & CR_IE != 0 || self.eager.load(Ordering::Relaxed);
        let event = if needed { word } else { NO_DEADLINE };
        self.next_event.store(event, Ordering::Relaxed);
    }

    /// Arm the next word, if anything should be coming.
    fn arm(&self, state: &mut State) {
        state.ready_at = if state.enabled() && !state.halted() && state.sr & SR_DRDY == 0 {
            state.tick.saturating_add(self.latency.max(1))
        } else {
            NO_DEADLINE
        };
    }

    /// Drive the interrupt pin to whatever the flags now say.
    ///
    /// Called with **no lock of this device held**: a sink is free to call
    /// straight back in, and the re-entrancy contract is that outward calls
    /// happen after the critical section rather than inside it.
    fn refresh_irq(&self) {
        let level = Level::from_bool(self.state.lock().irq_pending());
        let source = self.irq.lock().clone();
        if let Some(source) = source {
            source.set(level);
        }
    }

    /// Advance to `target` of the block's own clock domain.
    fn advance_to(&self, target: u64) {
        {
            let mut state = self.state.lock();
            if target <= state.tick {
                return;
            }
            let elapsed = target - state.tick;
            state.tick = target;
            if !self.gate.live() {
                // No `RCC_AHB2ENR.RNGEN`, or `RNGRST` standing: there are no
                // periods of `RNG_CLK` to count, so the wait for the next word
                // does not get any shorter. The deadline slides with the
                // cursor instead of falling behind it, which is what makes the
                // block resume where it stopped rather than deal every word it
                // owes the moment the clock comes back.
                if state.ready_at != NO_DEADLINE {
                    state.ready_at = state.ready_at.saturating_add(elapsed);
                }
                self.publish(&state);
                return;
            }
            if state.ready_at <= target {
                // The word is drawn *here*, when `DRDY` sets, so that a debug
                // read of `DR` can see the same word the guest will get
                // without drawing one of its own.
                state.dr = state.stream.next_u32();
                state.sr |= SR_DRDY;
                state.ready_at = NO_DEADLINE;
            }
            self.publish(&state);
        }
        self.refresh_irq();
    }

    /// Catch the block up before an access is dispatched to it (§4.2).
    ///
    /// A debug access advances nothing (`ROADMAP.md` §15, invariant 5).
    fn sync(&self, attrs: MemAttrs) {
        if attrs.debug {
            // A debug access advances nothing (`ROADMAP.md` §15, invariant 5).
            return;
        }
        // Asked first, with no lock held: where the accessor stands, when
        // that is not where catch-up puts the block — on a crystal the
        // accessor shares, where catch-up stops at the round's start. Without
        // a published event to end that round at, a word would otherwise
        // show up only when the round did. `None` on a crystal the core has
        // to itself, where catch-up already gets there.
        let at = self.lazy.accessor_tick(attrs.requester.0);
        // A refusal means catch-up for this device is already running further
        // up the stack; the access is answered from where the device stands.
        self.lazy.sync(self.tick.load(Ordering::Relaxed));
        if let Some(at) = at {
            self.advance_to(at);
        }
    }

    /// The other half of [`Registers::sync`], at the end of the access it was for:
    /// whoever made the access ends its round at this device's next event
    /// if that is a new one (`LazyLink::settle`).
    fn settle(&self) {
        self.lazy.settle(self.next_event_tick());
    }

    /// The absolute tick of the next event, as the scheduler is told it.
    fn next_event_tick(&self) -> Option<u64> {
        match self.next_event.load(Ordering::Relaxed) {
            NO_DEADLINE => None,
            at => Some(at),
        }
    }

    /// The absolute tick of the next word, event or not: where a read of
    /// `SR` next answers differently.
    fn next_word_tick(&self) -> Option<u64> {
        match self.next_word.load(Ordering::Relaxed) {
            NO_DEADLINE => None,
            at => Some(at),
        }
    }

    /// What `CR` reads back: the bits this part implements, and zero elsewhere.
    fn cr_mask(&self) -> u32 {
        match self.variant {
            Variant::F4 => CR_RNGEN | CR_IE | if self.ced { CR_CED } else { 0 },
            Variant::U5 => CR_RNGEN | CR_IE | CR_PROTECTED | CR_CONDRST | CR_CONFIGLOCK,
        }
    }

    /// The `CR` a `u5` keeps after `value` is written over `old`.
    fn u5_cr(old: u32, value: u32) -> u32 {
        let mut cr =
            (old & !(CR_RNGEN | CR_IE | CR_CONDRST)) | (value & (CR_RNGEN | CR_IE | CR_CONDRST));
        // The configuration moves only inside a conditioning reset — "by that
        // write or already" — and never once it is locked.
        if (old | value) & CR_CONDRST != 0 && old & CR_CONFIGLOCK == 0 {
            cr = (cr & !CR_PROTECTED) | (value & CR_PROTECTED);
        }
        // `CONFIGLOCK` is set-only until reset.
        cr | ((old | value) & CR_CONFIGLOCK)
    }

    /// How many bytes decode.
    fn register_bytes(&self) -> u64 {
        match self.variant {
            Variant::F4 => REGISTER_BYTES,
            Variant::U5 => REGISTER_BYTES_U5,
        }
    }

    /// Read one register.
    ///
    /// `debug` is honoured here rather than by the caller because `DR` is the
    /// one register in this block whose read is destructive.
    fn read_register(&self, offset: u64, debug: bool) -> core::result::Result<u32, BusError> {
        let mut state = self.state.lock();
        match offset {
            0x00 => Ok(state.cr & self.cr_mask()),
            0x04 => Ok(state.sr),
            0x08 => {
                // "If DRDY = 0, the RNG_DR register contains zero" — and a
                // read of it in that condition consumes nothing either way.
                if state.sr & SR_DRDY == 0 {
                    return Ok(0);
                }
                let word = state.dr;
                if debug {
                    // The whole point of invariant 5: a memory-window refresh
                    // must not take the guest's word away from it.
                    return Ok(word);
                }
                state.sr &= !SR_DRDY;
                self.arm(&mut state);
                self.publish(&state);
                // A popped word is four random bytes the guest now has,
                // whatever width it read them at.
                self.meter.deliver(4);
                Ok(word)
            }
            0x0c if self.variant == Variant::U5 => Ok(state.nscr),
            0x10 if self.variant == Variant::U5 => Ok(state.htcr),
            _ => Err(BusError::BadAccess),
        }
    }

    /// Write one register.
    fn write_register(&self, offset: u64, value: u32) -> MemResult {
        let mut state = self.state.lock();
        match offset {
            0x00 => {
                let was = state.enabled();
                state.cr = match self.variant {
                    Variant::F4 => value & self.cr_mask(),
                    Variant::U5 => Registers::u5_cr(state.cr, value),
                };
                let now = state.enabled();
                if now && !was {
                    self.start(&mut state);
                } else if !now && was {
                    // Switched off, or into a `u5`'s conditioning reset: the
                    // pending word is gone and so are both *current*
                    // statuses, which are conditions rather than latches.
                    // `CEIS` and `SEIS` stay, because only software clears
                    // those.
                    state.sr &= !(SR_DRDY | SR_CECS | SR_SECS);
                    state.dr = 0;
                    state.ready_at = NO_DEADLINE;
                }
            }
            0x04 => {
                // `CEIS` and `SEIS` are `rc_w0`: "cleared by writing it to 0".
                // Everything else in `SR` is hardware's.
                for bit in [SR_CEIS, SR_SEIS] {
                    if value & bit == 0 {
                        state.sr &= !bit;
                    }
                }
            }
            // "RNG_DR … Read-only."
            0x08 => {}
            0x0c if self.variant == Variant::U5 => {
                if state.cr & CR_CONFIGLOCK == 0 {
                    state.nscr = value & NSCR_MASK;
                }
            }
            0x10 if self.variant == Variant::U5 => {
                if state.cr & CR_CONFIGLOCK == 0 {
                    state.htcr = value;
                }
            }
            _ => return Err(BusError::BadAccess),
        }
        self.publish(&state);
        Ok(())
    }

    /// `RNGEN` has just gone high: inject a pending fault, or start counting.
    fn start(&self, state: &mut State) {
        if state.armed {
            state.armed = false;
            match self.fault {
                Fault::Seed => {
                    state.sr |= SR_SECS | SR_SEIS;
                }
                // "CED: Clock error detection … 1: Clock error detection is
                // disabled" — with detection off there is nothing to report,
                // and the block goes on producing numbers regardless.
                Fault::Clock if state.cr & CR_CED == 0 => {
                    state.sr |= SR_CECS | SR_CEIS;
                }
                Fault::Clock | Fault::None => {}
            }
        }
        self.arm(state);
    }
}

impl Gated for Registers {
    fn clock_gate(&self) -> &ClockGate {
        &self.gate
    }

    fn gate_reset(&self) {
        // `RCC_AHB2RSTR.RNGRST`: the register file goes back to its reset
        // values and the stream back to its seed, which is what
        // `Device::reset` does and for the same reason — a reset-and-rerun
        // deals the same numbers. The tick survives, because it is this
        // device's cursor in a clock domain that does not rewind just because
        // a block on it was reset.
        {
            let mut state = self.state.lock();
            let tick = state.tick;
            let mut stream = state.stream;
            stream.rewind();
            *state = State::reset(stream, self.fault);
            state.tick = tick;
            self.publish(&state);
        }
        self.refresh_irq();
    }

    /// The ticks before an edge of either level are counted by the level
    /// they had. With no event published the block can stand well behind
    /// the edge, and caught up after it would count those ticks under the
    /// new level; a reset also drops the word that may be the next event.
    fn gate_edge(&self) {
        self.lazy.sync_marked(self.tick.load(Ordering::Relaxed));
    }
}

impl Registers {
    /// [`MemOps::read`], less the note that ends it.
    fn read_access(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        if offset >= self.register_bytes() {
            return Err(BusError::BadAccess);
        }
        if !self.gate.live() {
            // No `RCC_AHB2ENR.RNGEN`, or `RNGRST` standing: the block is not
            // readable and the value that comes back is zero
            // ([`gate`](super::gate)). A debug read sees the same nothing,
            // because that is what the bus itself returns. Neither kind of
            // read reaches `DR`'s consume path or the lazy catch-up, so a
            // gated block loses no word and counts no tick.
            dst.fill(0);
            return Ok(());
        }
        self.sync(attrs);
        let value = self.read_register(offset, attrs.debug)?;
        let bytes = value.to_le_bytes();
        for (slot, byte) in dst.iter_mut().zip(bytes) {
            *slot = byte;
        }
        if !attrs.debug {
            // Taking the word may have dropped the interrupt.
            self.refresh_irq();
        }
        Ok(())
    }

    /// [`MemOps::write`], less the note that ends it.
    fn write_access(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if offset >= self.register_bytes() {
            return Err(BusError::BadAccess);
        }
        if attrs.debug {
            // A debug write to `CR` would change when the guest is next
            // interrupted and one to `SR` would drop an error flag the guest
            // has not seen. Neither can be made harmless.
            return Err(BusError::BadAccess);
        }
        if !self.gate.live() {
            // Not effective: a write to an unclocked block is lost, so
            // `CR.RNGEN` cannot be set and `SR`'s latched errors cannot be
            // cleared until RCC gives this block its clock.
            return Ok(());
        }
        let mut word = [0u8; 4];
        for (slot, byte) in word.iter_mut().zip(src) {
            *slot = *byte;
        }
        self.sync(attrs);
        self.write_register(offset, u32::from_le_bytes(word))?;
        // Outside the critical section, as the re-entrancy contract requires.
        self.refresh_irq();
        Ok(())
    }
}

impl MemOps for Registers {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        let res = self.read_access(offset, dst, attrs);
        self.settle();
        res
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        let res = self.write_access(offset, src, attrs);
        self.settle();
        res
    }

    fn constraints(&self) -> AccessConstraints {
        // "The peripheral registers can be accessed by words (32-bit) only" —
        // RM0090 §24.4.
        AccessConstraints::word(Width::U32, Endian::Little)
    }

    /// Every register but `DR`: a driver polling `SR.DRDY` is a loop
    /// `core::idle` may skip (#87).
    ///
    /// No read of `CR`, `SR`, `NSCR` or `HTCR` has a side effect, and what
    /// they say moves only through a write on the bus or at this block's own
    /// event — `DRDY` setting at `ready_at`, which is published as
    /// [`Device::next_read_change_tick`] whether or not it is an event the
    /// scheduler stops at (#125), and so bounds any skip. The catch-up a
    /// read makes first only brings the block to the instant of the read,
    /// where the scheduler would have brought it anyway.
    ///
    /// `DR` is not steady even while `DRDY` is clear, when it reads zero and
    /// consumes nothing: this is asked before the read's catch-up, and the
    /// catch-up can be what sets `DRDY` — the read then pops the word.
    fn steady_read(&self, offset: u64, len: u64) -> bool {
        len == 4 && offset.is_multiple_of(4) && offset < self.register_bytes() && offset != 0x08
    }
}

// ---------------------------------------------------------------------------
// The device
// ---------------------------------------------------------------------------

/// An STM32 random number generator.
#[derive(Debug)]
pub struct Rng {
    regs: Arc<Registers>,
    region: RegionRef,
    /// The board's seed, before this instance's path is mixed into it.
    board_seed: u64,
}

impl Rng {
    /// Validate `props` and build the block.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if a property is of the wrong kind or value, or if
    /// one this class does not know was given.
    pub fn new(props: &Props) -> Result<Rng> {
        let mut r = props.reader();
        let seed = r.or("seed", 0u64)?;
        let latency = r.or("latency", DEFAULT_LATENCY)?;
        let ced = r.or("ced", false)?;
        let variant = match r.or_enum("variant", "f4", &["f4", "u5"])? {
            "u5" => Variant::U5,
            _ => Variant::F4,
        };
        let spelling = r.or_str("fault", "none")?;
        let Some(fault) = Fault::parse(spelling) else {
            return Err(Error::Property(format!(
                "`fault` is `none`, `seed` or `clock`, not `{spelling}`"
            )));
        };
        r.touch("clock");
        r.finish()?;
        Ok(match variant {
            Variant::F4 => Rng::build(seed, latency, ced, fault),
            Variant::U5 => Rng::build_variant(seed, latency, Variant::U5, fault),
        })
    }

    /// Build one directly — the route a test takes.
    ///
    /// The stream is seeded from `seed` alone until [`Device::realize`] mixes
    /// the instance path into it, so a test that wants the derivation calls
    /// [`Rng::seed_from_path`].
    #[must_use]
    pub fn build(seed: u64, latency: u64, ced: bool, fault: Fault) -> Rng {
        Rng::assemble(seed, latency, ced, Variant::F4, fault)
    }

    /// Build one of the given register file. A `u5` has `CED` by definition.
    #[must_use]
    pub fn build_variant(seed: u64, latency: u64, variant: Variant, fault: Fault) -> Rng {
        Rng::assemble(seed, latency, variant == Variant::U5, variant, fault)
    }

    fn assemble(seed: u64, latency: u64, ced: bool, variant: Variant, fault: Fault) -> Rng {
        let regs = Arc::new(Registers {
            state: Mutex::with_rank(LockRank::DEVICE, State::reset(Stream::new(seed), fault)),
            latency,
            ced,
            variant,
            fault,
            irq: Mutex::with_rank(LockRank::WIRE, None),
            lazy: LazyLink::new(),
            tick: AtomicU64::new(0),
            next_word: AtomicU64::new(NO_DEADLINE),
            next_event: AtomicU64::new(NO_DEADLINE),
            eager: AtomicBool::new(false),
            gate: ClockGate::new(),
            meter: Arc::new(EntropyMeter::new()),
        });
        let region = Arc::new(Region::io(
            "rng",
            regs.register_bytes(),
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        Rng {
            regs,
            region,
            board_seed: seed,
        }
    }

    /// Re-seed the stream from the board seed and this instance's path.
    ///
    /// What [`Device::realize`] does, and the reason two `st.rng` objects on
    /// one board given one `seed` still deal different words. Called before the
    /// machine has executed an instruction, so nothing observable has happened
    /// yet (`CLAUDE.md`, "Devices": two-phase construction).
    pub fn seed_from_path(&self, path: &str) {
        let mut state = self.regs.state.lock();
        state.stream = Stream::new(derive_seed(self.board_seed, path));
    }

    /// The seed the board handed this instance, before the path is mixed in.
    #[must_use]
    pub fn board_seed(&self) -> u64 {
        self.board_seed
    }

    /// The seed this instance's stream actually runs from.
    #[must_use]
    pub fn stream_seed(&self) -> u64 {
        self.regs.state.lock().stream.seed()
    }

    /// How many ticks a word takes.
    #[must_use]
    pub fn latency(&self) -> u64 {
        self.regs.latency
    }

    /// Which register file this block has.
    #[must_use]
    pub fn variant(&self) -> Variant {
        self.regs.variant
    }

    /// Which error this block is configured to inject.
    #[must_use]
    pub fn fault(&self) -> Fault {
        self.regs.fault
    }

    /// The tick the block has been advanced to, in its own domain.
    #[must_use]
    pub fn tick(&self) -> u64 {
        self.regs.tick.load(Ordering::Relaxed)
    }

    /// Advance to `tick` of the block's own clock domain.
    ///
    /// What [`Device::advance_to`] does; a test that is not running a scheduler
    /// calls it directly.
    pub fn advance_to(&self, tick: u64) {
        self.regs.advance_to(tick);
    }

    /// The level the interrupt pin is being driven to.
    #[must_use]
    pub fn irq_level(&self) -> Level {
        Level::from_bool(self.regs.state.lock().irq_pending())
    }

    /// What this block has handed the guest so far.
    #[must_use]
    pub fn entropy_meter(&self) -> &Arc<EntropyMeter> {
        &self.regs.meter
    }

    /// Publish every word's instant as this block's next event, whether or
    /// not `CR.IE` asks for it — what the block did before #125, and a
    /// scheduler round per word. For a test that holds the two behaviours
    /// to each other; nothing guest-visible differs.
    #[doc(hidden)]
    pub fn set_eager_events(&self, on: bool) {
        self.regs.eager.store(on, Ordering::Relaxed);
        {
            let state = self.regs.state.lock();
            self.regs.publish(&state);
        }
        // The event may have appeared or gone, and nothing reached the block
        // through its link to say so (`Device::quiet_between_events`).
        if let Some(handle) = self.regs.lazy.handle() {
            handle.event_moved();
        }
    }

    /// Take the interrupt output.
    pub fn connect_irq(&self, source: WireSource) {
        *self.regs.irq.lock() = Some(source);
        self.regs.refresh_irq();
    }
}

impl Device for Rng {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // The one outward-facing fact this device needs is its own name, and
        // it is only available here: `new(props)` has no path.
        self.seed_from_path(ctx.path());
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        // Both kinds. Every bit here is APB register state with no battery
        // behind it, and the stream goes back to its seed so that a
        // reset-and-rerun deals the same numbers — which is what makes the
        // reset path reproducible rather than merely deterministic-ish.
        {
            let mut state = self.regs.state.lock();
            // The tick survives, for the reason `st.iwdg`'s reset gives: it is
            // not architectural state but this device's cursor in its own
            // clock domain, and the domain does not rewind because a chip on
            // it was reset.
            let tick = state.tick;
            let mut stream = state.stream;
            stream.rewind();
            *state = State::reset(stream, self.regs.fault);
            state.tick = tick;
            self.regs.publish(&state);
        }
        self.regs.refresh_irq();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let state = *self.regs.state.lock();
        w.write_u32(state.cr)?;
        w.write_u32(state.sr)?;
        w.write_u32(state.dr)?;
        w.write_u64(state.ready_at)?;
        // The cursor in the clock domain: the scheduler restores the domain,
        // and without this the two would disagree and a pending word would
        // land at the wrong instant.
        w.write_u64(state.tick)?;
        w.write_bool(state.armed)?;
        // The generator's **position**, without which a restored snapshot
        // deals the guest numbers it has already had.
        state.stream.save(w)?;
        // A `u5`'s two extra registers, after everything else so the `f4`
        // encoding is unchanged.
        if self.regs.variant == Variant::U5 {
            w.write_u32(state.nscr)?;
            w.write_u32(state.htcr)?;
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let cr = r.read_u32()?;
        let sr = r.read_u32()?;
        let dr = r.read_u32()?;
        let ready_at = r.read_u64()?;
        let tick = r.read_u64()?;
        let armed = r.read_bool()?;
        {
            let mut state = self.regs.state.lock();
            state.cr = cr;
            state.sr = sr;
            state.dr = dr;
            state.ready_at = ready_at;
            state.tick = tick;
            state.armed = armed;
            state.stream.load(r)?;
            if self.regs.variant == Variant::U5 {
                state.nscr = r.read_u32()? & NSCR_MASK;
                state.htcr = r.read_u32()?;
            }
            if state.ready_at != NO_DEADLINE && state.ready_at < state.tick {
                return Err(Error::State(format!(
                    "snapshot has an RNG word due at tick {} on a block already at {}",
                    state.ready_at, state.tick
                )));
            }
            self.regs.publish(&state);
        }
        self.regs.refresh_irq();
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn export(&self, which: ExportId) -> Option<Export> {
        self.regs.meter.answer(which)
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port != IRQ_PIN {
            return Err(Error::Config {
                at: String::from(port),
                message: format!("an RNG drives one pin, `{IRQ_PIN}`"),
            });
        }
        self.connect_irq(source);
        Ok(())
    }

    fn announce(&self, port: &str) {
        if port == IRQ_PIN {
            self.regs.refresh_irq();
        }
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        // `enable` and `reset`; `irq` is an output and the block has no other
        // input, its data path being a stream rather than a wire.
        gate::sink(&self.regs, port, sources)
    }

    fn is_lazy(&self) -> bool {
        // A word lands some number of ticks after the guest asked for one, and
        // the guest's poll of `SR` is what has to see it. The scheduler owns
        // that time; this device never sleeps and never reads the host clock.
        true
    }

    fn current_tick(&self) -> u64 {
        self.regs.tick.load(Ordering::Relaxed)
    }

    fn advance_to(&self, tick: u64) {
        self.regs.advance_to(tick);
    }

    fn next_event_tick(&self) -> Option<u64> {
        self.regs.next_event_tick()
    }

    fn next_read_change_tick(&self) -> Option<u64> {
        // The next word whether or not it is an event: `SR` is steady until
        // then, and a skip of a poll on it has to stop short (#125).
        self.regs.next_word_tick()
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        // So that an access can be placed where its maker stands
        // (`Registers::sync`).
        handle.read_at_readers();
        self.regs.lazy.attach(handle);
    }

    /// Yes (#219). Short of its next event a catch-up moves the tick and, at
    /// most, lands a word nobody needed at its instant — `DRDY` set with the
    /// interrupt off, which only a read sees, and a read catches the block
    /// up first. A word lands on its own tick however the walk is cut, and
    /// a gated stretch slides the deadline by what it crossed, which adds
    /// up. The event moves only through a register access (caught up and
    /// settled through the link), a gate edge or the reset line (both
    /// caught up and noted first), or [`Rng::set_eager_events`], which
    /// says so.
    fn quiet_between_events(&self) -> bool {
        true
    }
}

impl Instance for Rng {}

/// The `st.rng` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "STM32 random number generator: CR, SR and DR, from a stream the machine seeds",
    properties: &[
        PropertySpec {
            name: "seed",
            kind: ValueKind::Uint,
            required: false,
            summary: "the board's seed; mixed with this instance's path, so two blocks differ",
        },
        PropertySpec {
            name: "latency",
            kind: ValueKind::Uint,
            required: false,
            summary: "ticks of the RNG clock per word (RM0090 §24.3 gives 40, the default)",
        },
        PropertySpec {
            name: "ced",
            kind: ValueKind::Bool,
            required: false,
            summary: "whether the part has CR.CED (an F4 has not; an L4/G0/G4/H7/WB has)",
        },
        PropertySpec {
            name: "fault",
            kind: ValueKind::Str,
            required: false,
            summary: "`none` (default), `seed` or `clock`: one injected error, for a driver's \
                      error path",
        },
        PropertySpec {
            name: "variant",
            kind: ValueKind::Str,
            required: false,
            summary: "register file: f4 (default; CR/SR/DR) or u5 (CONDRST, CONFIGLOCK, NSCR, HTCR; implies ced)",
        },
    ],
    construct: |props| Ok(Box::new(Rng::new(props)?)),
};

/// Add [`CLASS`] to a registry.
///
/// # Errors
///
/// If something already claimed the name.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind [`CLASS`] into the machine graph.
///
/// # Errors
///
/// If the class is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Rng::new(props)?)))
}

/// What the validator should know about `st.rng`.
#[must_use]
pub fn schema() -> ClassSchema {
    let schema = ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("seed", ValueKind::Uint))
        .prop(PropSchema::new("latency", ValueKind::Uint))
        .prop(PropSchema::new("ced", ValueKind::Bool))
        .prop(PropSchema::new("fault", ValueKind::Str).values(&["none", "seed", "clock"]))
        .prop(PropSchema::new("variant", ValueKind::Str).values(&["f4", "u5"]))
        .region("")
        .region("regs")
        .port(IRQ_PIN, PortDir::Out);
    // `RCC_AHB2ENR.RNGEN` and `RCC_AHB2RSTR.RNGRST`.
    gate::ports(schema)
}

#[cfg(test)]
mod tests;
