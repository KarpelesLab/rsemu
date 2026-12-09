//! The STM32 **DMAMUX**, the request multiplexer that sits between the
//! peripherals and a channel-based DMA controller.
//!
//! # Sources
//!
//! * ST **RM0432** rev 8 (STM32L4+: L4P5/L4Q5, L4R5/L4S5, L4R7/L4S7, L4R9/L4S9),
//!   **§14 "DMA request multiplexer (DMAMUX)"** — the register map of §14.5,
//!   the channel multiplexer of §14.3.2, the synchronization mode and its
//!   `NBREQ`/`SPOL`/`SYNC_ID` of §14.3.3, the event generation of §14.3.4 and
//!   the request generator of §14.3.5.
//! * ST **RM0440** (STM32G4) §13 and ST **RM0434** (STM32WB) §14 describe the
//!   same block. Where the three differ it is only in *how many* channels and
//!   request lines the part bonds and in which source sits on which line —
//!   both facts about the part, and both therefore in the board file rather
//!   than here.
//!
//! **RM0351 is not one of the sources, and cannot be.** The STM32L4x5/L4x6 of
//! RM0351 — the part [`crate::dev::stm32::dma`]'s channel face is written from
//! — has **no DMAMUX at all**: it routes requests with `DMA_CSELR`, a four-bit
//! selector per channel inside the DMA controller itself. The DMAMUX arrives
//! with the L4**+** (RM0432) and is standard from the G0/G4/WB/H7/L5/U5 on. A
//! model that cited RM0351 here would be citing a manual that does not contain
//! the peripheral.
//!
//! **No emulator source of any licence was consulted** (`CLAUDE.md`,
//! provenance). Every bit position and every rule below is from one of the
//! manuals named above.
//!
//! # What it is for
//!
//! On an F4 the request matrix is fixed in silicon: RM0090 Table 43 says SDIO
//! is on DMA2 stream 3 channel 4 and nothing can move it, which is why
//! [`crate::dev::stm32::dma`]'s stream face gates a request on `CHSEL` and why
//! a board file spells the matrix out in `wire` statements. The DMAMUX replaces
//! that table with a register: **any** of the part's request lines can be
//! steered to **any** DMA channel by writing its number into `DMAMUX_CxCR`.
//!
//! So this device is, at heart, a wire router. Request line *n* comes in on
//! pin `req{n}`; channel *x*'s output goes out on pin `ch{x}` to one of an
//! `st.dma`'s `req` inputs; and `DMAREQ_ID` in `DMAMUX_CxCR` decides which
//! input reaches which output. Everything else in this file is the two
//! elaborations RM0432 adds on top: **synchronization**, which holds requests
//! back until an external event lets a burst of them through, and the
//! **request generator**, which manufactures requests from a trigger with no
//! peripheral involved at all.
//!
//! # Wiring it
//!
//! The DMAMUX belongs in front of a **channel-face** controller, and the
//! channel face numbers its pins from one because RM0351 calls them
//! `DMA1_Channel1`..`DMA1_Channel7`. So a board writes:
//!
//! ```text
//!   object dmamux "st.dmamux" { channels = 7 }
//!   object dma1   "st.dma"    { space = mem, variant = "channel" }
//!
//!   wire dmamux.ch0 -> dma1.req1     # DMAMUX channel 0 drives DMA1 channel 1
//!   wire dmamux.ch1 -> dma1.req2
//!   wire spi1.dma-tx -> dmamux.req17 # whatever the part's table calls it
//! ```
//!
//! The off-by-one between `ch0` and `req1` is not a mistake to iron out: each
//! side is numbered the way *its own* manual numbers it, and a board file that
//! reads like the reference manual is the point.
//!
//! **There is no L4+/G4/WB board in this tree yet**, so the wiring above is
//! what one would look like rather than a description of a machine file that
//! exists. The device is tested against its own registers and pins.
//!
//! A WB55/WB35 is `channels = 14` (DMA1 and DMA2, seven each, fed by
//! `ch0`–`ch6` and `ch7`–`ch13`) and `requests = 64`: RM0434 Table 63 gives
//! fourteen output channels, four generators, twenty trigger and twenty sync
//! inputs and 36 peripheral requests, and `DMAREQ_ID` is six bits there
//! (`DMAMUX_CxCR_DMAREQ_ID_Msk` = `0x3F` in `stm32wb55xx.h`). Its table
//! (RM0434 Table 64) follows RM0432's numbering — 1–4 the generators, 5 the
//! ADC, 6/7 SPI1 RX/TX … 40 AES2_OUT — and a WB35 simply has nothing on 8/9,
//! the SPI2 requests (Table 62).
//!
//! # The request lines, and the four that are not pins
//!
//! `DMAREQ_ID` is seven bits, so there are 128 request line numbers. Three
//! ranges, and a board only ever wires the third:
//!
//! * **0 — no request.** The reset value of `DMAMUX_CxCR`, and the way a guest
//!   parks a channel. The output stays low.
//! * **1 to 4 — the four request generators.** These lines have no pin because
//!   nothing outside the block drives them: generator *g* drives line *g + 1*
//!   from inside this device, which is what makes `DMAREQ_ID = 1` mean "fed by
//!   generator 0". The private `Shared::emit` is the whole of it.
//! * **5 to 127 — the peripherals**, on pins `req5`..`req127`. Which peripheral
//!   is on which number is a table in the part's manual, so it is a `wire`
//!   statement and not a constant in this file.
//!
//! A caveat worth stating rather than burying: the *numbering* of that third
//! range, and whether the generators really sit at 1–4 or at 0–3, is
//! part-specific — RM0440's G4 table starts its peripheral assignments at a
//! different offset from RM0432's L4+ one. This model follows RM0432, where
//! line 0 is the idle encoding. A part that disagrees needs its own board
//! wiring, not a change here.
//!
//! # Levels, edges, and what one request is
//!
//! [`crate::dev::stm32::dma`] accepts a request either way round: a level held
//! high means "serve me continuously", and a pulse means "serve me once". The
//! DMAMUX preserves whichever its input used, because it is a router:
//!
//! * With `SE = 0` a channel's output **is** its input's level, re-driven
//!   whenever that input moves. A FIFO-style peripheral holding its line high
//!   gets exactly the continuous service it would get wired straight to the
//!   controller.
//! * With `SE = 1` the output is a latch: it goes high on a rising input edge
//!   *if* the burst counter has credit, drops on the falling edge, and is
//!   forced low once the credit is spent.
//! * A request generator has no input level to pass on, so it **pulses**
//!   `GNBREQ + 1` times.
//!
//! That last case is the one seam that loses information, and it loses it
//! downstream rather than here: `st.dma` latches a rising edge into one atomic
//! per unit, so several pulses delivered before the controller next runs
//! collapse into a single beat. A generator programmed with `GNBREQ = 3` moves
//! one item, not four, unless the scheduler interleaves. Nothing in this file
//! can fix that — it is the shape of the request latch on the other side — and
//! it is written down here so that the next person to look at a short
//! generator-driven transfer starts in the right place.
//!
//! # Synchronization (`SE`, `SPOL`, `SYNC_ID`, `NBREQ`)
//!
//! RM0432 §14.3.3. A synchronized channel does not forward anything until an
//! edge arrives on one of the thirty-two `sync` inputs — `SYNC_ID` picks it,
//! `SPOL` picks the edge (`00` none, `01` rising, `10` falling, `11` both). On
//! that edge the channel is given credit for `NBREQ + 1` requests, forwards
//! exactly that many, and then goes quiet again until the next sync event.
//!
//! With `EGE = 1` the channel also **pulses its `evt{x}` output** as the last
//! of those requests goes out (§14.3.4). On the part that pulse is routed back
//! into another channel's `sync` input, which is how a driver chains two
//! transfers; here it is an ordinary output pin and a board may do the same.
//!
//! # Overruns (`SOF`, `OF`)
//!
//! Both counters raise a flag when they are asked to start over before they
//! have finished:
//!
//! * **`SOF{x}` in `DMAMUX_CSR`** — a sync event reached channel *x* while it
//!   still had credit left from the previous one (§14.3.3). The credit is
//!   reloaded regardless; the flag records that requests were lost.
//! * **`OF{x}` in `DMAMUX_RGSR`** — a trigger reached generator *x* while it
//!   still had requests it had not managed to emit (§14.3.5). That happens
//!   here when **no channel selects the generator's line**, which is the
//!   configuration error the flag exists to catch: a generator wired to
//!   nothing, triggered twice.
//!
//! Each is cleared by writing a one to the matching bit of `DMAMUX_CFR` /
//! `DMAMUX_RGCFR`, and each raises the single [`pin::IRQ`] output when its
//! enable — `SOIE` in the channel's `CxCR`, `OIE` in the generator's `RGxCR` —
//! is set. One pin rather than one per channel, because the part has one
//! vector: the G4's Table 100 calls it `DMAMUX_OVR`.
//!
//! # Served on demand, through the router
//!
//! A peripheral that announces each rise of its request (`st.dma`'s *Served
//! on demand*) claims its `req` pin here as it would a controller's, and
//! the multiplexer, in turn, claims every controller pin its channels drive
//! on behalf of whatever each channel routes there. A channel counts as
//! served on demand while `SE` is clear and `DMAREQ_ID` selects nothing, a
//! line nothing drives, or a line every driver of which has claimed it; then
//! the unit behind it takes no controller turn, and a rise is served at the
//! instant the peripheral announces it. A request generator's line or a
//! synchronized channel moves inside a wire's delivery, where nothing may
//! be served, so the unit behind such a channel keeps its turn — as does
//! one behind a peripheral that never claims. A `CxCR` write that opens the
//! path to a request already standing serves it at once.
//!
//! On an H7, whose every stream is fed through DMAMUX1, this is what keeps
//! a stream enabled and waiting from making the controller a second
//! runnable on the core's crystal (#203).
//!
//! # The re-entrancy contract
//!
//! The same shape as [`crate::dev::stm32::dma`], for the same reason: driving
//! a request output reaches into a DMA controller, which may reach back.
//!
//! * All the registers are one [`Mutex`] at [`LockRank::DEVICE`]. It is taken
//!   to decide what changed and **released before any wire moves**.
//! * The outputs are at [`LockRank::WIRE`], above `DEVICE`; each handle is
//!   cloned out and the lock dropped before the level is driven.
//! * An inbound `set_level` therefore takes the register lock, computes, drops
//!   it, and only then re-drives — so a peripheral may raise its request from
//!   inside its own register handler, with its own lock held.
//!
//! # What is not modelled
//!
//! * **Nothing is timed.** A request that can be forwarded is forwarded inside
//!   the wire event that brought it. The DMAMUX on the part is combinational
//!   for an unsynchronized channel and adds one clock of latency otherwise,
//!   which no firmware can observe without a scope.
//! * **`DMAMUX2`**, the H7's second instance in front of the BDMA, is this
//!   same class with a different `channels` and a different board table.
//!
//! # The clock gate
//!
//! Two inputs come from the reset and clock controller, as
//! [`gate`] describes them: `enable` is this multiplexer's
//! `RCC_AHB1ENR` clock-enable bit — `DMAMUX1EN`, whose position is
//! part-specific, RM0432 §6.4.16 — and `reset` is `RCC_AHB1RSTR`'s
//! `DMAMUX1RST` at the same place.
//!
//! ```text
//! wire rcc.ahb1en2  -> dmamux.enable     # whatever the part's §6.4.16 says
//! wire rcc.ahb1rst2 -> dmamux.reset
//! ```
//!
//! An `enable` no board drew leaves the multiplexer clocked, so nothing
//! written before the gate changes. While it is drawn and low the register
//! block reads as zero and drops writes, and the routing stops with it: this
//! is a synchronous block, so **an input that moves while the clock is off is
//! not sampled** — no channel output changes, no synchronization credit is
//! granted and no generator runs. `CxCR` and the credit a channel was holding
//! survive, because removing a clock is not a reset.
//!
//! `no_std + alloc`, no `unsafe`, no dependencies.

use alloc::boxed::Box;
use alloc::format;
use alloc::string::ToString;
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
#[cfg(feature = "dev-stm32-dma")]
use crate::core::sync::{AtomicBool, Ordering};
use crate::core::sync::{LockRank, Mutex};
use crate::core::value::{Endian, Width};
use crate::core::wire::{FanIn, Level, Resolve, WireId, WireSink, WireSource};
use crate::dev::stm32::gate::{self, ClockGate, Gated};
use crate::machine::realize::Instance;
use crate::machine::validate::{ClassSchema, PortDir, PropSchema, port_index};

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "st.dmamux";

/// The snapshot chunk version. Bump it with the encoding, never on its own.
const STATE_VERSION: u32 = 2;

/// The pin names this device answers to.
pub mod pin {
    /// The single overrun interrupt — the G4 vector table's `DMAMUX_OVR`.
    pub const IRQ: &str = "irq";
    /// A channel's request output, `ch0`…, wired to an `st.dma` `req` input.
    pub const CHANNEL: &str = "ch";
    /// A channel's event output, `evt0`…, pulsed when `EGE` is set.
    pub const EVENT: &str = "evt";
    /// A peripheral request input, `req5`…`req127`.
    pub const REQUEST: &str = "req";
    /// A synchronization input, `sync0`…`sync7`.
    pub const SYNC: &str = "sync";
    /// A request-generator trigger input, `trg0`…`trg31`.
    pub const TRIGGER: &str = "trg";
}

/// The most channels a DMAMUX serves — sixteen, on the largest parts.
///
/// `channels` narrows what an instance answers to; this is what
/// [`schema`] declares, because the validator cannot see a property's value.
pub const MAX_CHANNELS: usize = 16;

/// How many request generators the block has. Four in every manual that
/// describes it (RM0432 §14.5.5: `DMAMUX_RG0CR`…`DMAMUX_RG3CR`).
pub const GENERATORS: usize = 4;

/// How many request lines `DMAREQ_ID` can name: seven bits, so 128.
const REQUEST_LINES: usize = 1 << 7;

/// How many synchronization inputs `SYNC_ID` can name: five bits
/// (`SYNC_ID[4:0]` in RM0432's `DMAMUX_CxCR`, and RM0434 §14.6.1, where twenty are
/// wired — EXTI0–15, `dmamux_evt0`/`1`, LPTIM1/2).
const SYNC_LINES: usize = 1 << 5;

/// How many trigger inputs `SIG_ID` can name: five bits.
const TRIGGER_LINES: usize = 1 << 5;

/// The request line generator `g` drives: line 1 for generator 0, and so on.
///
/// Lines 1 to 4 have no `req` pin for exactly this reason — see the module
/// documentation on the three ranges of `DMAREQ_ID`.
const fn generator_line(g: usize) -> usize {
    g + 1
}

/// The lowest request line a board may wire a pin to: 0 is the idle encoding
/// and 1 to 4 belong to the generators.
const FIRST_EXTERNAL_LINE: u32 = generator_line(GENERATORS - 1) as u32 + 1;

// ---------------------------------------------------------------------------
// register bits
// ---------------------------------------------------------------------------

// `DMAMUX_CxCR` (RM0432 §14.5.2).
const CCR_DMAREQ_ID: u32 = 0x7f;
const CCR_SOIE: u32 = 1 << 8;
const CCR_EGE: u32 = 1 << 9;
const CCR_SE: u32 = 1 << 16;
const CCR_SPOL_SHIFT: u32 = 17;
const CCR_NBREQ_SHIFT: u32 = 19;
const CCR_NBREQ_MASK: u32 = 0x1f;
const CCR_SYNC_ID_SHIFT: u32 = 24;
const CCR_SYNC_ID_MASK: u32 = 0x1f;
/// Bits 7, 10–15 and 29–31 are reserved and read as zero.
const CCR_MASK: u32 = 0x1fff_037f;

// `DMAMUX_RGxCR` (RM0432 §14.5.5).
const RGCR_SIG_ID: u32 = 0x1f;
const RGCR_OIE: u32 = 1 << 8;
const RGCR_GE: u32 = 1 << 16;
const RGCR_GPOL_SHIFT: u32 = 17;
const RGCR_GNBREQ_SHIFT: u32 = 19;
const RGCR_GNBREQ_MASK: u32 = 0x3;
/// Bits 5–7, 9–15, 21–31 are reserved and read as zero.
const RGCR_MASK: u32 = 0x001f_011f;

// Register offsets.
const OFF_CSR: u64 = 0x80;
const OFF_CFR: u64 = 0x84;
const OFF_RGCR: u64 = 0x100;
const OFF_RGSR: u64 = 0x140;
const OFF_RGCFR: u64 = 0x144;
/// How many bytes the register block decodes: through `DMAMUX_RGCFR`.
const WINDOW: u64 = OFF_RGCFR + 4;

/// Whether polarity code `pol` selects the edge `rising`.
///
/// RM0432 §14.5.2 and §14.5.5 give both fields the same encoding: `00` no
/// event — which disables the channel's synchronization or the generator
/// outright — `01` rising, `10` falling, `11` both.
const fn edge_selected(pol: u32, rising: bool) -> bool {
    match pol & 0x3 {
        0b01 => rising,
        0b10 => !rising,
        0b11 => true,
        // `00`: no event. Nothing triggers.
        _ => false,
    }
}

// ---------------------------------------------------------------------------
// state
// ---------------------------------------------------------------------------

/// Everything the register block owns, plus the latches a running burst walks.
#[derive(Debug, Clone)]
struct State {
    /// `DMAMUX_CxCR`, as written.
    ccr: [u32; MAX_CHANNELS],
    /// `DMAMUX_RGxCR`, as written.
    rgcr: [u32; GENERATORS],
    /// `SOF`, one bit per channel, read through `DMAMUX_CSR`.
    sof: u32,
    /// `OF`, one bit per generator, read through `DMAMUX_RGSR`.
    of: u32,
    /// How many more requests a synchronized channel may still forward.
    /// Meaningless while `SE = 0`.
    credit: [u32; MAX_CHANNELS],
    /// How many requests a triggered generator still owes its line.
    owed: [u32; GENERATORS],
    /// Whether each channel is currently forwarding — the level `ch{x}` drives.
    forwarding: [bool; MAX_CHANNELS],
    /// The level each request line is at. Index is the `DMAREQ_ID` value, so
    /// entry 0 is the idle encoding and is never high; 1 to 4 are driven by
    /// [`Shared::emit`] and the rest by the `req` pins.
    request: [bool; REQUEST_LINES],
    /// The level each `sync` input is at, for edge detection.
    sync: [bool; SYNC_LINES],
    /// The level each `trg` input is at, for edge detection.
    trigger: [bool; TRIGGER_LINES],
}

impl State {
    const fn reset() -> State {
        State {
            ccr: [0; MAX_CHANNELS],
            rgcr: [0; GENERATORS],
            sof: 0,
            of: 0,
            credit: [0; MAX_CHANNELS],
            owed: [0; GENERATORS],
            forwarding: [false; MAX_CHANNELS],
            request: [false; REQUEST_LINES],
            sync: [false; SYNC_LINES],
            trigger: [false; TRIGGER_LINES],
        }
    }

    /// The request line channel `c` is programmed to listen to.
    fn source_line(&self, c: usize) -> usize {
        (self.ccr[c] & CCR_DMAREQ_ID) as usize
    }

    /// Whether channel `c` may forward a request right now.
    ///
    /// An unsynchronized channel always may. A synchronized one may only while
    /// the credit its last sync event granted has not run out — RM0432
    /// §14.3.3.
    fn may_forward(&self, c: usize) -> bool {
        self.ccr[c] & CCR_SE == 0 || self.credit[c] > 0
    }
}

// ---------------------------------------------------------------------------
// what an event changed
// ---------------------------------------------------------------------------

/// The outward work an update owes, collected under the lock and paid without
/// it.
///
/// Nothing here is optional bookkeeping: this struct **is** the re-entrancy
/// contract. A handler mutates [`State`], fills one of these in, drops the
/// lock, and hands it to [`Shared::apply`].
#[derive(Debug, Default, Clone, Copy)]
struct Update {
    /// The channels whose request level is re-driven from `forwarding`, one
    /// bit each.
    levels: u32,
    /// How many extra request pulses each channel owes — a generator's doing.
    pulses: [u32; MAX_CHANNELS],
    /// Channels whose `evt` output should pulse, one bit each.
    events: u32,
    /// The overrun interrupt cannot have moved, so it is not driven again:
    /// a request line's level changes no overrun flag ([`Shared::line_moved`]).
    irq_steady: bool,
}

impl Update {
    /// An update that only re-drives the levels, every channel's.
    const fn levels() -> Update {
        Update {
            levels: u32::MAX,
            pulses: [0; MAX_CHANNELS],
            events: 0,
            irq_steady: false,
        }
    }
}

// ---------------------------------------------------------------------------
// the shared object
// ---------------------------------------------------------------------------

/// The multiplexer's guts, shared between the device and its MMIO region.
struct Shared {
    /// How many channels this instance serves.
    channels: usize,
    /// How many `DMAREQ_ID` values the part decodes: 128 on an L4+
    /// (`DMAREQ_ID[6:0]`), 64 on a WB (`DMAMUX_CxCR_DMAREQ_ID_Msk` = `0x3F`).
    requests: usize,
    /// Every register, at `DEVICE` rank. **Never held across a wire change**
    /// (`CLAUDE.md`, re-entrancy).
    state: Mutex<State>,
    /// Each channel's request output, at `WIRE` rank so it nests under
    /// `DEVICE`.
    ch: [Mutex<Option<WireSource>>; MAX_CHANNELS],
    /// Each channel's event output.
    evt: [Mutex<Option<WireSource>>; MAX_CHANNELS],
    /// The single overrun interrupt.
    irq: Mutex<Option<WireSource>>,
    /// `RCC_AHB1ENR`'s `DMAMUX1EN` and `RCC_AHB1RSTR`'s `DMAMUX1RST`, as a
    /// board's wires deliver them.
    gate: ClockGate,
    /// Each channel's way to the controller units its output reaches, found
    /// on its wire the first time an input served on demand needs it
    /// ([`InputPin::serve_on_demand`]). Wiring, fixed once realized.
    #[cfg(feature = "dev-stm32-dma")]
    prompts: Mutex<Vec<Option<Vec<crate::dev::stm32::dma::Prompt>>>>,
    /// Per request line: its `req` pin has a driver. Wiring, set when the
    /// machine takes the pin, in no snapshot.
    #[cfg(feature = "dev-stm32-dma")]
    line_driven: [AtomicBool; REQUEST_LINES],
    /// Per request line: every driver of its pin announces each rise
    /// ([`InputPin::serve_on_demand`]). Wiring, in no snapshot.
    #[cfg(feature = "dev-stm32-dma")]
    line_on_demand: [AtomicBool; REQUEST_LINES],
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Shared");
        s.field("channels", &self.channels)
            .field("requests", &self.requests);
        match self.state.try_lock() {
            Some(state) => s.field("state", &*state).finish_non_exhaustive(),
            None => s.field("state", &"<in use>").finish_non_exhaustive(),
        }
    }
}

impl Shared {
    fn new(channels: usize, requests: usize) -> Shared {
        Shared {
            channels,
            requests,
            state: Mutex::with_rank(LockRank::DEVICE, State::reset()),
            ch: core::array::from_fn(|_| Mutex::with_rank(LockRank::WIRE, None)),
            evt: core::array::from_fn(|_| Mutex::with_rank(LockRank::WIRE, None)),
            irq: Mutex::with_rank(LockRank::WIRE, None),
            gate: ClockGate::new(),
            #[cfg(feature = "dev-stm32-dma")]
            prompts: Mutex::with_rank(LockRank::WIRE, alloc::vec![None; MAX_CHANNELS]),
            #[cfg(feature = "dev-stm32-dma")]
            line_driven: core::array::from_fn(|_| AtomicBool::new(false)),
            #[cfg(feature = "dev-stm32-dma")]
            line_on_demand: core::array::from_fn(|_| AtomicBool::new(false)),
        }
    }

    // -- the multiplexer ----------------------------------------------------

    /// A request line moved. Recompute every channel that listens to it.
    ///
    /// This is the whole of the routing, and it is deliberately the shortest
    /// function in the file: for each channel, if `DMAREQ_ID` names this line,
    /// the channel's output becomes the line's level — gated, when `SE` is set,
    /// by the credit the last sync event granted.
    fn line_moved(&self, state: &mut State, line: usize) -> Update {
        // Only the channels listening to `line` can forward anything new,
        // and a request moves no overrun flag: every other output is where
        // it was, and driving it again would deliver nothing (`Wire::set`).
        // A peripheral's request moves twice a frame on an H7 SPI's DMA
        // path, and re-driving all sixteen channels each time was a fifth
        // of that path's host time (#219).
        let mut update = Update {
            levels: 0,
            irq_steady: true,
            ..Update::default()
        };
        for c in 0..self.channels {
            if state.source_line(c) != line {
                continue;
            }
            update.levels |= 1 << c;
            if !state.request[line] {
                // The peripheral dropped its line: stop forwarding, whatever
                // mode the channel is in.
                state.forwarding[c] = false;
                continue;
            }
            if state.ccr[c] & CCR_SE == 0 {
                state.forwarding[c] = true;
                continue;
            }
            // Synchronized: a rising edge spends one unit of credit, and the
            // request is forwarded only if there was credit to spend.
            if state.credit[c] > 0 {
                state.forwarding[c] = true;
                self.spend(state, c, &mut update);
            }
        }
        update
    }

    /// Charge channel `c` one request against its sync credit, raising the
    /// event output if that was the last of the burst.
    fn spend(&self, state: &mut State, c: usize, update: &mut Update) {
        state.credit[c] -= 1;
        if state.credit[c] == 0 && state.ccr[c] & CCR_EGE != 0 {
            // RM0432 §14.3.4: the event goes out as the last of the `NBREQ + 1`
            // requests does.
            update.events |= 1 << c;
        }
    }

    /// A `sync` input moved: hand out credit to the channels watching it.
    fn sync_moved(&self, state: &mut State, line: usize, rising: bool) -> Update {
        let mut update = Update::levels();
        for c in 0..self.channels {
            let ccr = state.ccr[c];
            if ccr & CCR_SE == 0 {
                continue;
            }
            if ((ccr >> CCR_SYNC_ID_SHIFT) & CCR_SYNC_ID_MASK) as usize != line {
                continue;
            }
            if !edge_selected(ccr >> CCR_SPOL_SHIFT, rising) {
                continue;
            }
            if state.credit[c] > 0 {
                // RM0432 §14.3.3: a sync event arriving before the previous
                // burst was spent is a synchronization overrun. The new event
                // is taken anyway; the flag records what was lost.
                state.sof |= 1 << c;
            }
            state.credit[c] = ((ccr >> CCR_NBREQ_SHIFT) & CCR_NBREQ_MASK) + 1;
            // A peripheral that has been holding its line high all along is
            // asking right now, so the first of the burst goes out on the sync
            // edge itself rather than waiting for an edge that will never come.
            if state.request[state.source_line(c)] {
                state.forwarding[c] = true;
                self.spend(state, c, &mut update);
            }
        }
        update
    }

    /// A `trg` input moved: arm the generators watching it, then let them emit.
    fn trigger_moved(&self, state: &mut State, line: usize, rising: bool) -> Update {
        let mut update = Update::levels();
        for g in 0..GENERATORS {
            let rgcr = state.rgcr[g];
            if rgcr & RGCR_GE == 0 {
                continue;
            }
            if (rgcr & RGCR_SIG_ID) as usize != line {
                continue;
            }
            if !edge_selected(rgcr >> RGCR_GPOL_SHIFT, rising) {
                continue;
            }
            if state.owed[g] > 0 {
                // RM0432 §14.3.5: a trigger arriving while the generator still
                // owes requests is a trigger overrun. In this model that means
                // nothing is listening to the generator's line — see the module
                // documentation.
                state.of |= 1 << g;
            }
            state.owed[g] = ((rgcr >> RGCR_GNBREQ_SHIFT) & RGCR_GNBREQ_MASK) + 1;
            self.emit(state, g, &mut update);
        }
        update
    }

    /// Pay out generator `g`'s owed requests, as pulses on its request line.
    ///
    /// A generator has no input level to pass on, so each request is a pulse
    /// rather than a level: the line goes high and straight back down, once per
    /// request. If no channel is in a position to take one, the debt stays on
    /// the books and the next trigger is an overrun.
    fn emit(&self, state: &mut State, g: usize, update: &mut Update) {
        let line = generator_line(g);
        while state.owed[g] > 0 {
            let mut taken = false;
            for c in 0..self.channels {
                if state.source_line(c) != line || !state.may_forward(c) {
                    continue;
                }
                update.pulses[c] += 1;
                if state.ccr[c] & CCR_SE != 0 {
                    self.spend(state, c, update);
                }
                taken = true;
            }
            if !taken {
                // Nobody selects this generator. Leave the rest owed.
                return;
            }
            state.owed[g] -= 1;
        }
    }

    /// Recompute every channel's `forwarding` latch from the register image.
    ///
    /// Called after a control-register write and after a snapshot load, where
    /// there is no edge to react to but the routing may have changed entirely.
    /// A synchronized channel starts from no credit: RM0432 §14.3.3 makes the
    /// sync event, not the write, what opens the gate.
    fn resettle(&self, state: &mut State) {
        for c in 0..self.channels {
            state.forwarding[c] = state.request[state.source_line(c)] && state.may_forward(c);
        }
    }

    // -- driving the outputs ------------------------------------------------

    /// The level each channel's request output should be driving.
    fn levels(&self, state: &State) -> [Level; MAX_CHANNELS] {
        core::array::from_fn(|c| Level::from_bool(c < self.channels && state.forwarding[c]))
    }

    /// Whether the overrun interrupt should be asserted.
    ///
    /// One pin for both kinds of overrun, because the part has one vector.
    fn irq_level(&self, state: &State) -> Level {
        for c in 0..self.channels {
            if state.sof & (1 << c) != 0 && state.ccr[c] & CCR_SOIE != 0 {
                return Level::High;
            }
        }
        for g in 0..GENERATORS {
            if state.of & (1 << g) != 0 && state.rgcr[g] & RGCR_OIE != 0 {
                return Level::High;
            }
        }
        Level::Low
    }

    /// Pay out an [`Update`] with **nothing of ours held**.
    ///
    /// The order matters: levels before pulses, so a channel that both settles
    /// to a new level and owes generator pulses does not deliver the pulses
    /// into a stale level and lose them.
    fn apply(&self, update: Update) {
        if update.levels != 0 {
            let levels = {
                let state = self.state.lock();
                self.levels(&state)
            };
            for (c, &level) in levels.iter().enumerate().take(self.channels) {
                if update.levels & (1 << c) != 0 {
                    self.drive(&self.ch[c], level);
                }
            }
        }
        for c in 0..self.channels {
            if update.pulses[c] > 0 {
                // Cloned out and the guard dropped *before* the pulse: an
                // `if let` on the guard itself would hold a `WIRE` lock across
                // the delivery, and a sink that takes a `DEVICE` lock of its
                // own — every device does — would invert the ranking.
                let source = self.ch[c].lock().clone();
                if let Some(source) = source {
                    for _ in 0..update.pulses[c] {
                        source.pulse(Level::High);
                    }
                }
            }
            if update.events & (1 << c) != 0 {
                let source = self.evt[c].lock().clone();
                if let Some(source) = source {
                    source.pulse(Level::High);
                }
            }
        }
        if !update.irq_steady {
            self.refresh_irq();
        }
    }

    /// Drive one output with nothing of ours held.
    fn drive(&self, slot: &Mutex<Option<WireSource>>, level: Level) {
        let source = slot.lock().clone();
        if let Some(source) = source {
            source.set(level);
        }
    }

    /// Recompute and drive the overrun interrupt.
    fn refresh_irq(&self) {
        let level = {
            let state = self.state.lock();
            self.irq_level(&state)
        };
        self.drive(&self.irq, level);
    }

    /// Re-drive every output from the state as it stands.
    fn refresh(&self) {
        self.apply(Update::levels());
    }

    // -- register decode ----------------------------------------------------

    fn read_register(&self, offset: u64) -> u32 {
        let state = self.state.lock();
        match offset {
            OFF_CSR => return state.sof,
            // The clear registers are write-only and read as zero.
            OFF_CFR | OFF_RGCFR => return 0,
            OFF_RGSR => return state.of,
            _ => {}
        }
        if offset < OFF_CSR {
            let c = (offset / 4) as usize;
            return if c < self.channels {
                state.ccr[c] & CCR_MASK
            } else {
                0
            };
        }
        if (OFF_RGCR..OFF_RGCR + 4 * GENERATORS as u64).contains(&offset) {
            let g = ((offset - OFF_RGCR) / 4) as usize;
            return state.rgcr[g] & RGCR_MASK;
        }
        0
    }

    /// Apply a register write, returning the outward work it owes.
    fn write_register(&self, offset: u64, value: u32) -> Update {
        let mut state = self.state.lock();
        match offset {
            // `CSR` and `RGSR` are read-only status.
            OFF_CSR | OFF_RGSR => return Update::default(),
            OFF_CFR => {
                state.sof &= !value;
                return Update::default();
            }
            OFF_RGCFR => {
                state.of &= !value;
                return Update::default();
            }
            _ => {}
        }
        if offset < OFF_CSR {
            let c = (offset / 4) as usize;
            if c < self.channels {
                // `DMAREQ_ID` is as wide as the part's request count.
                let id = (self.requests - 1) as u32;
                state.ccr[c] = value & ((CCR_MASK & !CCR_DMAREQ_ID) | id);
                // Re-pointing a channel at another line, or turning
                // synchronization on, changes what it forwards this instant.
                state.credit[c] = 0;
                self.resettle(&mut state);
            }
            return Update::levels();
        }
        if (OFF_RGCR..OFF_RGCR + 4 * GENERATORS as u64).contains(&offset) {
            let g = ((offset - OFF_RGCR) / 4) as usize;
            state.rgcr[g] = value & RGCR_MASK;
            if state.rgcr[g] & RGCR_GE == 0 {
                // Disabling a generator abandons whatever it still owed, which
                // is also what stops a stale debt from reporting an overrun the
                // guest could not have caused.
                state.owed[g] = 0;
            }
            return Update::levels();
        }
        Update::default()
    }

    // -- the inbound wires --------------------------------------------------

    /// Whether the multiplexer is clocked, and so able to see an input at all.
    ///
    /// This is a synchronous block: `CxCR` decides what reaches which channel
    /// on a clock edge, and with `DMAMUX1EN` clear there is no edge on which
    /// to notice that an input moved ([`gate`](super::gate)). The level is not
    /// recorded either — recording one the routing never acted on would leave
    /// the state saying a line is high while every output says it is low.
    fn sampling(&self) -> bool {
        self.gate.live()
    }

    /// Record a request line's new level and route it.
    fn set_request(&self, line: usize, level: Level) {
        let update = {
            let mut state = self.state.lock();
            let high = level == Level::High;
            if line == 0 || line >= self.requests || state.request[line] == high || !self.sampling()
            {
                return;
            }
            state.request[line] = high;
            self.line_moved(&mut state, line)
        };
        self.apply(update);
    }

    /// Record a synchronization input's new level and hand out credit.
    fn set_sync(&self, line: usize, level: Level) {
        let update = {
            let mut state = self.state.lock();
            let high = level == Level::High;
            if line >= SYNC_LINES || state.sync[line] == high || !self.sampling() {
                return;
            }
            state.sync[line] = high;
            self.sync_moved(&mut state, line, high)
        };
        self.apply(update);
    }

    /// Record a trigger input's new level and run the generators.
    fn set_trigger(&self, line: usize, level: Level) {
        let update = {
            let mut state = self.state.lock();
            let high = level == Level::High;
            if line >= TRIGGER_LINES || state.trigger[line] == high || !self.sampling() {
                return;
            }
            state.trigger[line] = high;
            self.trigger_moved(&mut state, line, high)
        };
        self.apply(update);
    }
}

// ---------------------------------------------------------------------------
// the MMIO face
// ---------------------------------------------------------------------------

impl Gated for Shared {
    fn clock_gate(&self) -> &ClockGate {
        &self.gate
    }

    fn gate_reset(&self) {
        // `RCC_AHB1RSTR.DMAMUX1RST`: the register file, the credits and the
        // remembered input levels go back to where a bus reset puts them,
        // which is the same place.
        *self.state.lock() = State::reset();
        // Outside the critical section: a channel that was forwarding when the
        // reset arrived has a wire still holding high until `refresh` says
        // otherwise out loud.
        self.refresh();
    }
}

/// The register block, as something an address space dispatches to.
#[derive(Debug)]
struct Registers {
    shared: Arc<Shared>,
}

impl MemOps for Registers {
    fn read(&self, offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> MemResult {
        let [a, b, c, d] = dst else {
            return Err(BusError::BadAccess);
        };
        if !self.shared.gate.live() {
            // No `DMAMUX1EN`, or `DMAMUX1RST` standing: the block is not
            // readable and zero is what the bus returns, for a debug read as
            // much as for a guest one ([`gate`](super::gate)).
            (*a, *b, *c, *d) = (0, 0, 0, 0);
            return Ok(());
        }
        // Nothing here has a read side effect — the overrun flags are cleared
        // through `CFR`/`RGCFR` — so a debug read is the same read
        // (`ROADMAP.md` §15, invariant 5).
        let bytes = self.shared.read_register(offset & !3).to_le_bytes();
        (*a, *b, *c, *d) = (bytes[0], bytes[1], bytes[2], bytes[3]);
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        let [a, b, c, d] = src else {
            return Err(BusError::BadAccess);
        };
        if attrs.debug {
            // A debug write to `CFR` would drop an overrun the guest has not
            // seen, and one to `CxCR` would re-route a live request. Neither
            // can be made harmless, so it is refused rather than guessed at.
            return Err(BusError::BadAccess);
        }
        if !self.shared.gate.live() {
            // Not effective: the write is lost, so it re-routes nothing and
            // clears no overrun.
            return Ok(());
        }
        let update = self
            .shared
            .write_register(offset & !3, u32::from_le_bytes([*a, *b, *c, *d]));
        self.shared.apply(update);
        #[cfg(feature = "dev-stm32-dma")]
        if offset & !3 < OFF_CSR {
            self.shared.serve_rerouted(((offset & !3) / 4) as usize);
        }
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        // "The DMAMUX registers have to be accessed by words (32 bits)" —
        // RM0432 §14.5.
        AccessConstraints::word(Width::U32, Endian::Little)
    }
}

// ---------------------------------------------------------------------------
// input pins
// ---------------------------------------------------------------------------

/// Which bank an input pin belongs to.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Bank {
    /// A peripheral request line, `req{n}`.
    Request,
    /// A synchronization input, `sync{n}`.
    Sync,
    /// A request-generator trigger, `trg{n}`.
    Trigger,
}

/// One input pin, as something a wire can drive.
///
/// Keeps a [`FanIn`] because a wire hands each sink the level of the *driver
/// that changed* rather than the resolved level of the net, and two
/// peripherals sharing one request line is a thing a part does.
#[derive(Debug)]
pub(crate) struct InputPin {
    shared: Arc<Shared>,
    bank: Bank,
    line: u32,
    inputs: FanIn,
    /// Every driver the realizer named.
    #[cfg(feature = "dev-stm32-dma")]
    #[cfg_attr(
        not(any(
            feature = "dev-stm32-spi",
            feature = "dev-stm32-spi-h7",
            feature = "dev-stm32-dcmi",
            feature = "dev-stm32"
        )),
        allow(dead_code)
    )]
    sources: Vec<WireId>,
    /// The drivers that announce each rise ([`InputPin::serve_on_demand`]).
    #[cfg(feature = "dev-stm32-dma")]
    #[cfg_attr(
        not(any(
            feature = "dev-stm32-spi",
            feature = "dev-stm32-spi-h7",
            feature = "dev-stm32-dcmi",
            feature = "dev-stm32"
        )),
        allow(dead_code)
    )]
    claimed: Mutex<Vec<WireId>>,
}

#[cfg(feature = "dev-stm32-dma")]
impl InputPin {
    /// A request input's answer to a peripheral that serves its own request
    /// on demand (`st.dma`'s *Served on demand*): a handle that, when the
    /// request rises, moves the beats of every controller unit a channel
    /// forwarding this line reaches — the channel's routing and its
    /// synchronization looked at then, so a `DMAREQ_ID` written later is
    /// followed. Once every driver of the line has asked, a unit fed by a
    /// channel that passes the line straight through takes no turn of the
    /// controller's ([`Shared::channel_on_demand`]); a unit fed another way
    /// keeps its turns. RM0432 §14.3.2: an unsynchronized channel passes its
    /// request straight through, so the controller sees it rise at the same
    /// instant.
    #[cfg_attr(
        not(any(
            feature = "dev-stm32-spi",
            feature = "dev-stm32-spi-h7",
            feature = "dev-stm32-dcmi",
            feature = "dev-stm32"
        )),
        allow(dead_code)
    )]
    pub(crate) fn serve_on_demand(&self, src: WireId) -> Option<crate::dev::stm32::dma::OnDemand> {
        if self.bank != Bank::Request || !self.inputs.contains(src) {
            return None;
        }
        let line = self.line as usize;
        // Once every driver has asked, every rise of the line is announced,
        // and a channel passing it straight through needs no turn of the
        // controller behind it ([`Shared::channel_on_demand`]).
        let all = {
            let mut claimed = self.claimed.lock();
            if !claimed.contains(&src) {
                claimed.push(src);
            }
            self.sources.iter().all(|s| claimed.contains(s))
        };
        self.shared.line_on_demand[line].store(all, Ordering::Relaxed);
        let shared = Arc::downgrade(&self.shared);
        Some(crate::dev::stm32::dma::OnDemand::routed(Arc::new(
            move || {
                if let Some(shared) = shared.upgrade() {
                    shared.serve_line(line);
                }
            },
        )))
    }
}

#[cfg(feature = "dev-stm32-dma")]
impl Shared {
    /// Serve now every controller unit a channel forwarding request line
    /// `line` reaches. With nothing of ours held.
    #[cfg_attr(
        not(any(
            feature = "dev-stm32-spi",
            feature = "dev-stm32-spi-h7",
            feature = "dev-stm32-dcmi",
            feature = "dev-stm32"
        )),
        allow(dead_code)
    )]
    fn serve_line(&self, line: usize) {
        let routed: Vec<usize> = {
            let state = self.state.lock();
            (0..self.channels)
                .filter(|&c| state.source_line(c) == line && state.forwarding[c])
                .collect()
        };
        for c in routed {
            self.serve_channel(c);
        }
    }

    /// Serve now every controller unit channel `c`'s output reaches. With
    /// nothing of ours held.
    fn serve_channel(&self, c: usize) {
        let cached = self.prompts.lock()[c].clone();
        let prompts = match cached {
            Some(prompts) => prompts,
            None => {
                // Found with the cache's lock released: the channel's
                // output slot is a lock of the same rank.
                let found = self.find_prompts(c);
                self.prompts.lock()[c] = Some(found.clone());
                found
            }
        };
        for prompt in &prompts {
            prompt.serve();
        }
    }

    /// Whether every rise channel `c`'s output can make now is announced by
    /// the peripheral that makes it, so that the controller unit behind the
    /// channel is served on demand and needs no turn
    /// ([`crate::dev::stm32::dma::RequestPin::route_on_demand`]).
    ///
    /// * `DMAREQ_ID = 0`: nothing selected, the output never rises.
    /// * A request generator's line (1 to 4): its pulses come from a trigger
    ///   input, inside a wire's delivery, where nothing may be served
    ///   (`st.dma`'s *Served on demand*). Not on demand.
    /// * `SE = 1`: a sync input lets the request through, inside a wire's
    ///   delivery again. Not on demand.
    /// * A peripheral's line with no driver never rises; one whose every
    ///   driver announces its rises ([`InputPin::serve_on_demand`]) is
    ///   served at the rise. Any other driver is a peripheral that raises
    ///   its line and says nothing, and its unit keeps its turn.
    ///
    /// A function of `CxCR` and the wiring, so only a register write here
    /// changes it.
    fn channel_on_demand(&self, c: usize) -> bool {
        let ccr = self.state.lock().ccr[c];
        if ccr & CCR_SE != 0 {
            return false;
        }
        let line = (ccr & CCR_DMAREQ_ID) as usize;
        if line == 0 {
            return true;
        }
        if line < FIRST_EXTERNAL_LINE as usize || line >= REQUEST_LINES {
            return false;
        }
        !self.line_driven[line].load(Ordering::Relaxed)
            || self.line_on_demand[line].load(Ordering::Relaxed)
    }

    /// Claim, on behalf of whatever channel `c` routes there, every
    /// controller pin its output drives ([`Shared::channel_on_demand`]).
    /// From the realize sweep, once the whole graph is built.
    fn claim_channel(self: &Arc<Self>, c: usize) {
        use crate::dev::stm32::dma::RequestPin;
        let source = self.ch[c].lock().clone();
        let Some(source) = source else {
            return;
        };
        let id = source.id();
        let weak = Arc::downgrade(self);
        source.wire().all_sinks(|sink, _| {
            if let Some(pin) = sink.as_any().and_then(|a| a.downcast_ref::<RequestPin>()) {
                let weak = weak.clone();
                pin.route_on_demand(
                    id,
                    Arc::new(move || weak.upgrade().is_some_and(|s| s.channel_on_demand(c))),
                );
            }
            true
        });
    }

    /// A `CxCR` write has re-routed channel `c`: if it now passes through a
    /// line served on demand that is already up, serve it, since the unit
    /// behind it may no longer be taking turns. A request standing when the
    /// path to it opens is arbitrated at once, as for one standing when the
    /// stream is enabled (RM0351 §42.4.9 note 4: "the DMA arbitration
    /// process starts just after the TXDMAEN bit is set").
    fn serve_rerouted(&self, c: usize) {
        if c < self.channels && self.state.lock().forwarding[c] && self.channel_on_demand(c) {
            self.serve_channel(c);
        }
    }

    /// The controller units channel `c`'s output reaches.
    fn find_prompts(&self, c: usize) -> Vec<crate::dev::stm32::dma::Prompt> {
        use crate::dev::stm32::dma::RequestPin;
        let source = self.ch[c].lock().clone();
        let mut out = Vec::new();
        if let Some(source) = source {
            source.wire().all_sinks(|sink, _| {
                if let Some(pin) = sink.as_any().and_then(|a| a.downcast_ref::<RequestPin>()) {
                    out.push(pin.prompt());
                }
                true
            });
        }
        out
    }
}

impl WireSink for InputPin {
    fn as_any(&self) -> Option<&dyn core::any::Any> {
        Some(self)
    }

    fn set_level(&self, src: WireId, _line: u32, level: Level) {
        self.inputs.set(src, level);
        let level = self.inputs.resolve(Resolve::Or);
        let line = self.line as usize;
        match self.bank {
            Bank::Request => self.shared.set_request(line, level),
            Bank::Sync => self.shared.set_sync(line, level),
            Bank::Trigger => self.shared.set_trigger(line, level),
        }
    }
}

// ---------------------------------------------------------------------------
// the device
// ---------------------------------------------------------------------------

/// An STM32 DMA request multiplexer.
#[derive(Debug)]
pub struct Dmamux {
    shared: Arc<Shared>,
    region: RegionRef,
    /// The input pins the machine layer has taken. The device keeps the strong
    /// reference: a net holds its sinks weakly.
    pins: Mutex<Vec<Arc<InputPin>>>,
}

impl Dmamux {
    /// Validate `props` and build the multiplexer.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if a property is of the wrong kind or value, or if
    /// one this class does not know was given.
    pub fn new(props: &Props) -> Result<Dmamux> {
        let mut r = props.reader();
        let channels = r.or_range("channels", 7u64, 1..=MAX_CHANNELS as u64)? as usize;
        let requests = r.or("requests", REQUEST_LINES as u64)?;
        r.finish()?;
        if requests != 64 && requests != REQUEST_LINES as u64 {
            return Err(Error::Property(format!(
                "`requests` is 128 (a seven-bit DMAREQ_ID, RM0432) or 64 (six bits, RM0434), \
                 not {requests}"
            )));
        }
        Ok(Dmamux::build(channels, requests as usize))
    }

    /// Build one with `channels` channels — the route a test takes.
    ///
    /// `channels` is clamped to `1..=`[`MAX_CHANNELS`].
    #[must_use]
    pub fn with_channels(channels: usize) -> Dmamux {
        Dmamux::build(channels, REQUEST_LINES)
    }

    /// Build one with `channels` channels and `requests` request IDs (64 or
    /// 128; anything else is taken as 128).
    #[must_use]
    pub fn build(channels: usize, requests: usize) -> Dmamux {
        let channels = channels.clamp(1, MAX_CHANNELS);
        let requests = if requests == 64 { 64 } else { REQUEST_LINES };
        let shared = Arc::new(Shared::new(channels, requests));
        let region = Arc::new(Region::io(
            "dmamux",
            WINDOW,
            Arc::new(Registers {
                shared: Arc::clone(&shared),
            }) as Arc<dyn MemOps>,
        ));
        Dmamux {
            shared,
            region,
            pins: Mutex::with_rank(LockRank::LEAF, Vec::new()),
        }
    }

    /// How many channels this instance serves.
    #[must_use]
    pub fn channels(&self) -> usize {
        self.shared.channels
    }

    /// Connect channel `c`'s request output.
    pub fn connect_channel(&self, c: usize, source: WireSource) {
        if c < self.shared.channels {
            *self.shared.ch[c].lock() = Some(source);
            self.shared.refresh();
        }
    }

    /// Connect channel `c`'s event output.
    pub fn connect_event(&self, c: usize, source: WireSource) {
        if c < self.shared.channels {
            *self.shared.evt[c].lock() = Some(source);
        }
    }

    /// Connect the overrun interrupt output.
    pub fn connect_irq(&self, source: WireSource) {
        *self.shared.irq.lock() = Some(source);
        self.shared.refresh_irq();
    }

    /// Drive request line `line` directly, as a wired peripheral would.
    ///
    /// Lines 0 to [`GENERATORS`] are not a peripheral's to drive — 0 is the
    /// idle encoding and the rest belong to the request generators — and a
    /// call naming one does nothing.
    pub fn set_request(&self, line: usize, level: Level) {
        if line >= FIRST_EXTERNAL_LINE as usize {
            self.shared.set_request(line, level);
        }
    }

    /// Drive synchronization input `line` directly.
    pub fn set_sync(&self, line: usize, level: Level) {
        self.shared.set_sync(line, level);
    }

    /// Drive trigger input `line` directly.
    pub fn set_trigger(&self, line: usize, level: Level) {
        self.shared.set_trigger(line, level);
    }

    /// The level channel `c`'s request output is currently at.
    #[must_use]
    pub fn forwarding(&self, c: usize) -> bool {
        c < self.shared.channels && self.shared.state.lock().forwarding[c]
    }

    /// The index an input pin name selects, and which bank it is in.
    fn input_index(&self, port: &str) -> Option<(Bank, u32)> {
        if let Some(n) = port_index(port, pin::REQUEST, self.shared.requests as u32) {
            // Lines 0 to 4 have no pin: the module documentation says why.
            return (n >= FIRST_EXTERNAL_LINE).then_some((Bank::Request, n));
        }
        if let Some(n) = port_index(port, pin::SYNC, SYNC_LINES as u32) {
            return Some((Bank::Sync, n));
        }
        port_index(port, pin::TRIGGER, TRIGGER_LINES as u32).map(|n| (Bank::Trigger, n))
    }
}

impl Device for Dmamux {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // Nothing outward: a `map` statement places the register block and
        // `wire` statements place the pins.
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        // A bus reset and `RCC_AHB1RSTR.DMAMUX1RST` put the same block back to
        // the same place, so there is one implementation of it.
        self.shared.gate_reset();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let state = self.shared.state.lock().clone();
        w.write_u8(self.shared.channels as u8)?;
        for c in 0..self.shared.channels {
            w.write_u32(state.ccr[c])?;
            w.write_u32(state.credit[c])?;
            w.write_bool(state.forwarding[c])?;
        }
        for g in 0..GENERATORS {
            w.write_u32(state.rgcr[g])?;
            w.write_u32(state.owed[g])?;
        }
        w.write_u32(state.sof)?;
        w.write_u32(state.of)?;
        // The input levels are guest-visible through their effect: a channel
        // resumes forwarding only if its peripheral is still asking, and an
        // edge detector that forgot where its input was would invent an edge
        // on the next change. So the levels travel with the state.
        for word in 0..REQUEST_LINES / 32 {
            let mut bits = 0u32;
            for bit in 0..32 {
                if state.request[word * 32 + bit] {
                    bits |= 1 << bit;
                }
            }
            w.write_u32(bits)?;
        }
        let mut sync = 0u32;
        for (i, &level) in state.sync.iter().enumerate() {
            if level {
                sync |= 1 << i;
            }
        }
        w.write_u32(sync)?;
        let mut trigger = 0u32;
        for (i, &level) in state.trigger.iter().enumerate() {
            if level {
                trigger |= 1 << i;
            }
        }
        w.write_u32(trigger)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let channels = usize::from(r.read_u8()?);
        if channels != self.shared.channels {
            return Err(Error::State(format!(
                "snapshot has {channels} channels, this multiplexer has {}",
                self.shared.channels
            )));
        }
        let mut state = State::reset();
        for c in 0..channels {
            state.ccr[c] = r.read_u32()?;
            state.credit[c] = r.read_u32()?;
            state.forwarding[c] = r.read_bool()?;
        }
        for g in 0..GENERATORS {
            state.rgcr[g] = r.read_u32()?;
            state.owed[g] = r.read_u32()?;
        }
        state.sof = r.read_u32()?;
        state.of = r.read_u32()?;
        for word in 0..REQUEST_LINES / 32 {
            let bits = r.read_u32()?;
            for bit in 0..32 {
                state.request[word * 32 + bit] = bits & (1 << bit) != 0;
            }
        }
        // Line 0 is the idle encoding and is never high, whatever a snapshot
        // claims: a channel parked on `DMAREQ_ID = 0` must stay parked.
        state.request[0] = false;
        let sync = r.read_u32()?;
        for (i, level) in state.sync.iter_mut().enumerate() {
            *level = sync & (1 << i) != 0;
        }
        let trigger = r.read_u32()?;
        for (i, level) in state.trigger.iter_mut().enumerate() {
            *level = trigger & (1 << i) != 0;
        }
        *self.shared.state.lock() = state;
        self.shared.refresh();
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port == pin::IRQ {
            self.connect_irq(source);
            return Ok(());
        }
        if let Some(c) = port_index(port, pin::CHANNEL, self.shared.channels as u32) {
            self.connect_channel(c as usize, source);
            return Ok(());
        }
        if let Some(c) = port_index(port, pin::EVENT, self.shared.channels as u32) {
            self.connect_event(c as usize, source);
            return Ok(());
        }
        Err(Error::Config {
            at: port.to_string(),
            message: format!(
                "a `{CLASS_NAME}` drives `{}0`…`{}{last}`, `{}0`…`{}{last}` and `{}`",
                pin::CHANNEL,
                pin::CHANNEL,
                pin::EVENT,
                pin::EVENT,
                pin::IRQ,
                last = self.shared.channels - 1
            ),
        })
    }

    fn announce(&self, port: &str) {
        // A machine that wires an output after a snapshot load has to be told
        // about a level that survived it.
        if port == pin::IRQ {
            self.shared.refresh_irq();
        } else if let Some(c) = port_index(port, pin::CHANNEL, self.shared.channels as u32) {
            // The realize sweep runs once the whole graph is built, which is
            // when the controller pins on the channel's wire can be found.
            #[cfg(feature = "dev-stm32-dma")]
            self.shared.claim_channel(c as usize);
            #[cfg(not(feature = "dev-stm32-dma"))]
            let _ = c;
            self.shared.refresh();
        }
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        // `enable` and `reset` first; `req{n}`, `sync{n}` and `trg{n}` are
        // this device's own.
        if let Some(pin) = gate::sink(&self.shared, port, sources) {
            return Some(pin);
        }
        let (bank, line) = self.input_index(port)?;
        #[cfg(feature = "dev-stm32-dma")]
        if bank == Bank::Request && !sources.is_empty() {
            self.shared.line_driven[line as usize].store(true, Ordering::Relaxed);
        }
        let pin = Arc::new(InputPin {
            shared: Arc::clone(&self.shared),
            bank,
            line,
            inputs: FanIn::new(sources),
            #[cfg(feature = "dev-stm32-dma")]
            sources: sources.to_vec(),
            #[cfg(feature = "dev-stm32-dma")]
            claimed: Mutex::with_rank(LockRank::LEAF, Vec::new()),
        });
        self.pins.lock().push(Arc::clone(&pin));
        Some(SinkPin { sink: pin, line })
    }
}

impl Instance for Dmamux {}

/// The `st.dmamux` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "STM32 DMA request multiplexer (RM0432 §14): CxCR routing, synchronization and \
              the four request generators",
    properties: &[
        PropertySpec {
            name: "channels",
            kind: ValueKind::Uint,
            required: false,
            summary: "how many DMA channels this multiplexer feeds (7 by default, up to 16; 14 \
                      on a WB)",
        },
        PropertySpec {
            name: "requests",
            kind: ValueKind::Uint,
            required: false,
            summary: "how many DMAREQ_ID values the part decodes: 128 (default, RM0432) or 64 \
                      (a WB, RM0434)",
        },
    ],
    construct: |props| Ok(Box::new(Dmamux::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Dmamux::new(props)?)))
}

/// What the validator should know about `st.dmamux`.
///
/// The banks are declared at the widest part's size, because `channels`
/// narrows what the *device* accepts and the validator cannot see a property's
/// value — the same argument [`crate::dev::stm32::exti`] makes about its lines.
/// The `req` bank likewise declares all 128 spellings and the device refuses
/// the first five, which is where the knowledge that they belong to the
/// generators lives.
#[must_use]
pub fn schema() -> ClassSchema {
    let schema = ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("channels", ValueKind::Uint).range(1, MAX_CHANNELS as u64))
        .prop(PropSchema::new("requests", ValueKind::Uint).range(64, REQUEST_LINES as u64))
        .region("")
        .region("regs")
        .port_bank(pin::REQUEST, PortDir::In, REQUEST_LINES as u32)
        .port_bank(pin::SYNC, PortDir::In, SYNC_LINES as u32)
        .port_bank(pin::TRIGGER, PortDir::In, TRIGGER_LINES as u32)
        .port_bank(pin::CHANNEL, PortDir::Out, MAX_CHANNELS as u32)
        .port_bank(pin::EVENT, PortDir::Out, MAX_CHANNELS as u32)
        .port(pin::IRQ, PortDir::Out);
    // `RCC_AHB1ENR.DMAMUX1EN` and `RCC_AHB1RSTR.DMAMUX1RST`.
    gate::ports(schema)
}

#[cfg(test)]
mod tests;
