//! The peripheral clock gate: what `RCC_xxENR` and `RCC_xxRSTR` do to a
//! peripheral.
//!
//! `st.rcc` has exported every `xxENR` and `xxRSTR` bit as an output pin since
//! it was written. This is the other end of that wire — the two input pins a
//! peripheral grows so that the bits mean something, and the one piece of
//! shared state that decides what an access to a gated block does.
//!
//! # What a gated peripheral does
//!
//! ST says the same thing under every peripheral clock enable register: while
//! a peripheral's clock is not active its registers are **not readable** — the
//! value that comes back is zero — and accesses to them are **not effective**,
//! so a write is lost (RM0090 §7.3.10–§7.3.15 for the F4's `AHB1ENR` …
//! `APB2ENR`, RM0351 §6.4.16 ff. for the L4's). It is not a bus fault: an
//! STM32's AHB/APB bridge answers, it simply answers with nothing, which is
//! why a firmware that forgets one `RCC_AHB1ENR` write finds a GPIO port whose
//! `MODER` reads back as zero however often it is written rather than a
//! HardFault that would have told it what it did.
//!
//! So, while the gate is shut:
//!
//! | | |
//! | --- | --- |
//! | a read | returns zero, for every register of the block |
//! | a write | is dropped |
//! | the state behind the registers | **keeps its values** — gating removes the clock, it does not reset anything; `xxRSTR` is what resets |
//! | anything the peripheral counts | stops where it is, and goes on from there when the clock comes back |
//!
//! That last row is the half a register model alone would get wrong. A timer
//! whose `TIMxEN` is clear does not count: there is no clock edge to count.
//! [`ClockGate::clocked`] is therefore asked in two places — at the register
//! block, and wherever the device's own advance decides whether to run —
//! rather than only at the first.
//!
//! **A byte in flight is not modelled.** Removing the clock from a USART
//! mid-character would corrupt that character on the die; here a character
//! crosses the [`chardev`](crate::host::chardev) seam in one indivisible step
//! at the `TDR`/`DR` write, so there is never a frame half-shifted for the
//! gate to interrupt. Nothing is lost by the simplification and a guest cannot
//! tell: the byte either left before the gate shut or was never written.
//!
//! # The pins
//!
//! | Pin | Driven by | High means |
//! | --- | --- | --- |
//! | `enable` | `RCC_xxENR` bit *n* | the peripheral clock is running |
//! | `reset` | `RCC_xxRSTR` bit *n* | the peripheral reset line is pulled |
//!
//! ```text
//! # RM0090 §7.3.13: APB1ENR bit 17 is USART2EN, APB1RSTR bit 17 is USART2RST.
//! wire rcc.apb1en17  -> usart2.enable
//! wire rcc.apb1rst17 -> usart2.reset
//! ```
//!
//! `reset` is a level, not a pulse: its rising edge puts the block back to its
//! reset values through [`Gated::gate_reset`], and the block stays deaf while
//! it is high, which is what a peripheral held in reset does. RCC drives
//! either pin *after* its own critical section, so a sink may take its device
//! lock here.
//!
//! # An unwired pin is a clocked peripheral
//!
//! The rule comes from [`st.firewall`](super::firewall), which grew a `clken`
//! sink before this module existed: a board that drew the wire has said the
//! clock is the RCC's to give, and a board that drew none is not a board whose
//! peripherals are all switched off — it is a board that does not model the
//! gate. So [`ClockGate::clocked`] answers *true* until something drives the
//! pin, and every machine file written before this module keeps working
//! unchanged.
//!
//! `st.firewall` keeps its own `clken` pin rather than using this module:
//! `RCC_APB2ENR.FWEN` is write-once ("Set by software, reset by hardware",
//! RM0351 §6.4.16) and its level is inside that device's snapshot for a
//! reason of its own. The design is the same one; only the spelling differs.
//!
//! # What is not settled: a gated peripheral's level outputs
//!
//! An `irq` line or a DMA request is a level the peripheral drives, and no
//! manual says what becomes of one when the clock stops. A block with no clock
//! cannot change a flip-flop, which argues for the line holding what it had; a
//! request line stuck high at a controller that *is* clocked drains a stream
//! into a peripheral that is switched off, which argues for dropping it.
//!
//! Today most devices hold, and [`sdio`](super::sdio), [`sdmmc`](super::sdmmc)
//! and [`hash`](super::hash) drop `irq`/`dma` on their first gated access.
//! Making that uniform wants a device to act on the `enable` pin's edge,
//! which [`Gated::gate_enable`] now offers: [`tim`](super::tim) takes it,
//! because a counter has to be brought to the edge before the level
//! changes what its ticks mean. [`sdio`](super::sdio),
//! [`sdmmc`](super::sdmmc) and [`dcmi`](super::dcmi) re-drive theirs there,
//! low without the clock and from the flags with it, because a device a
//! round's close may pass by (`Device::quiet_between_events`) is otherwise
//! not looked at again until something reaches it.
//!
//! Every lazily advanced device that asks the gate how to advance is also
//! caught up *before* either level moves ([`Gated::gate_edge`]): the ticks
//! before the edge go by the level they had. [`tim`](super::tim) does it in
//! [`Gated::gate_enable`] and [`Gated::gate_reset_level`] instead, which say
//! which level moved and to what: in a dispatched round it records the edge
//! for its catch-up to reach rather than moving to the writer, and so reads
//! the levels at its own tick from what it holds, while the gate's pins hold
//! the latest.
//!
//! # Why the level is not serialized
//!
//! A [`ClockGate`] holds a level a *sibling* drives, and the usual rule for
//! such a level is to save it — chunk load order is nobody's to depend on. It
//! is not saved here, because the RCC closes the hole from its own end:
//! `Rcc::load` restores `xxENR`/`xxRSTR` and then republishes every connected
//! gate pin, and no peripheral's `load` touches this state, so the two cannot
//! disagree whichever order they load in. Keeping it out of the chunks also
//! means adopting the gate moves no device's snapshot encoding.

use alloc::sync::{Arc, Weak};
use alloc::vec::Vec;

use crate::core::device::SinkPin;
use crate::core::sync::{AtomicBool, LockRank, Mutex, Ordering};
use crate::core::wire::{FanIn, Level, Resolve, WireId, WireSink};

/// The name of the clock-enable input: `RCC_xxENR`'s bit for this peripheral.
pub const ENABLE_PIN: &str = "enable";

/// The name of the peripheral-reset input: `RCC_xxRSTR`'s bit.
pub const RESET_PIN: &str = "reset";

/// A peripheral's clock gate: the two levels RCC drives and what they mean.
///
/// Lives in whatever struct the device's `MemOps` is implemented on, beside
/// the register state rather than inside it — it is wiring, not chip state.
#[derive(Debug)]
pub struct ClockGate {
    /// Whether a board drew an `enable` wire at all.
    ///
    /// Topology, not state: it answers the question a bare pin level cannot,
    /// which is whether the low it sits at means "RCC has not enabled this" or
    /// "nobody models an RCC here".
    wired: AtomicBool,
    /// `RCC_xxENR`'s bit, as the wire last delivered it.
    clocked: AtomicBool,
    /// `RCC_xxRSTR`'s bit, as the wire last delivered it.
    in_reset: AtomicBool,
    /// The pins built for this gate. A net holds a sink weakly, so the strong
    /// reference has to live somewhere; here is the one place every device
    /// that adopts the gate already has.
    pins: Mutex<Vec<Arc<GatePin>>>,
}

impl Default for ClockGate {
    fn default() -> ClockGate {
        ClockGate::new()
    }
}

impl ClockGate {
    /// A gate nothing drives: clocked, not in reset.
    #[must_use]
    pub fn new() -> ClockGate {
        ClockGate {
            wired: AtomicBool::new(false),
            clocked: AtomicBool::new(false),
            in_reset: AtomicBool::new(false),
            pins: Mutex::with_rank(LockRank::WIRE, Vec::new()),
        }
    }

    /// Whether the peripheral has a clock.
    ///
    /// True for an unwired gate, which is what keeps a board that models no
    /// RCC working (see the module documentation).
    #[must_use]
    #[inline]
    pub fn clocked(&self) -> bool {
        !self.wired.load(Ordering::Relaxed) || self.clocked.load(Ordering::Relaxed)
    }

    /// Whether `RCC_xxRSTR`'s bit is standing.
    #[must_use]
    #[inline]
    pub fn in_reset(&self) -> bool {
        self.in_reset.load(Ordering::Relaxed)
    }

    /// Whether the register block answers at all: clocked and not held in
    /// reset.
    ///
    /// The one question a `MemOps` implementation asks.
    #[must_use]
    #[inline]
    pub fn live(&self) -> bool {
        self.clocked() && !self.in_reset()
    }

    /// Drive `enable` directly — the route a test with no RCC takes.
    ///
    /// Driving the pin at all is what makes it load-bearing, exactly as a
    /// board's `wire` is.
    pub fn set_enable(&self, high: bool) {
        self.wired.store(true, Ordering::Relaxed);
        self.clocked.store(high, Ordering::Relaxed);
    }

    /// Record `reset`'s level, and say whether this was its rising edge.
    ///
    /// The caller does the resetting: only the device knows what its reset
    /// values are.
    fn take_reset(&self, high: bool) -> bool {
        !self.in_reset.swap(high, Ordering::Relaxed) && high
    }

    /// Record `reset`'s level and nothing else — for a device that overrides
    /// [`Gated::gate_reset_level`] and resets itself when it reaches the
    /// edge.
    pub fn set_reset(&self, high: bool) {
        self.in_reset.store(high, Ordering::Relaxed);
    }
}

/// A device whose register block is gated by [`ClockGate`].
///
/// Implemented on the shared inner struct — the one behind the `Arc` the
/// device's regions and pins hold — because that is what outlives both.
pub trait Gated: Send + Sync {
    /// The gate this device keeps.
    fn clock_gate(&self) -> &ClockGate;

    /// Put the block back to its reset values: `RCC_xxRSTR`'s bit went high.
    ///
    /// Called with no lock held. The default does nothing, for a peripheral
    /// that takes the clock gate but whose reset line no board drives —
    /// adopting the two pins one at a time is the point of the seam.
    fn gate_reset(&self) {}

    /// `RCC_xxENR`'s bit was driven to `high`: record it
    /// ([`ClockGate::set_enable`]).
    ///
    /// Called with no lock held, for every level the wire delivers, edge or
    /// not. The default records the level and nothing else, which is all a
    /// register block needs. A device that *counts* its clock overrides it
    /// to take itself to the edge first, so that the ticks before it are
    /// counted or not by the level they had, and to say afterwards that its
    /// next event moved.
    fn gate_enable(&self, high: bool) {
        self.clock_gate().set_enable(high);
    }

    /// `RCC_xxRSTR`'s bit was driven to `high`: record it, and on its rising
    /// edge reset the block ([`gate_reset`](Gated::gate_reset)).
    ///
    /// Called with no lock held, for every level the wire delivers. The
    /// default is all a register block needs. A device that places the edge
    /// itself — `st.tim` records one that arrives ahead of it and resets
    /// when its catch-up reaches the tick — overrides it, records the level
    /// with [`ClockGate::set_reset`], and sees the falling edge too.
    fn gate_reset_level(&self, high: bool) {
        if self.clock_gate().take_reset(high) {
            self.gate_reset();
        }
    }

    /// One of the two levels is about to change — `enable` either way, or
    /// `reset` either way — and [`gate_enable`](Gated::gate_enable) or
    /// [`gate_reset`](Gated::gate_reset), if either, comes next.
    ///
    /// Called with no lock held, before the level is recorded, and not for a
    /// delivery that changes neither level (a board's first drive, `st.rcc`
    /// republishing every gate after a load). The default does nothing. A
    /// lazily advanced device that asks the gate how to advance catches
    /// itself up here and notes itself reached (`LazyLink::sync_marked`):
    /// the ticks before the edge go by the level they had, and its next
    /// event may move with the level — through a write to `st.rcc`, which
    /// no access of the device's own notes. Left to its next catch-up, the
    /// whole span since it was last caught up would go by the new level, and
    /// a device a round's close may pass by
    /// (`Device::quiet_between_events`) is caught up any number of rounds
    /// later.
    fn gate_edge(&self) {}
}

/// Which of the two gate inputs a pin is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Input {
    /// `RCC_xxENR`'s bit.
    Enable,
    /// `RCC_xxRSTR`'s bit.
    Reset,
}

/// One gate input, as something a wire can drive.
///
/// Holds its device **weakly**: the device owns the pin through its own
/// [`ClockGate`], so a strong reference back would be a cycle nothing could
/// drop. The upgrade cannot fail while the device is alive, and a level
/// arriving at a device that is gone has nothing to do anyway.
#[derive(Debug)]
pub struct GatePin {
    owner: Weak<dyn Gated>,
    which: Input,
    inputs: FanIn,
}

impl GatePin {
    /// The per-source levels currently seen.
    #[must_use]
    pub fn inputs(&self) -> &FanIn {
        &self.inputs
    }
}

impl WireSink for GatePin {
    fn set_level(&self, src: WireId, _line: u32, level: Level) {
        self.inputs.set(src, level);
        let high = self.inputs.resolve(Resolve::Or).is_high();
        let Some(owner) = self.owner.upgrade() else {
            return;
        };
        let gate = owner.clock_gate();
        let moves = match self.which {
            Input::Enable => gate.clocked() != high,
            Input::Reset => gate.in_reset() != high,
        };
        if moves {
            owner.gate_edge();
        }
        match self.which {
            Input::Enable => owner.gate_enable(high),
            Input::Reset => owner.gate_reset_level(high),
        }
    }
}

/// The sink for `enable` or `reset`, or `None` for any other port name.
///
/// A device's [`Device::sink`](crate::core::device::Device::sink) offers this
/// first and falls through to its own pins:
///
/// ```ignore
/// fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
///     if let Some(pin) = gate::sink(&self.regs, port, sources) {
///         return Some(pin);
///     }
///     // … the device's own inputs …
/// }
/// ```
#[must_use]
pub fn sink<T>(owner: &Arc<T>, port: &str, sources: &[WireId]) -> Option<SinkPin>
where
    T: Gated + 'static,
{
    let which = match port {
        ENABLE_PIN => Input::Enable,
        RESET_PIN => Input::Reset,
        _ => return None,
    };
    if which == Input::Enable {
        // Drawing the wire is the assertion that RCC owns this clock, and an
        // `xxENR` bit resets low.
        owner.clock_gate().wired.store(true, Ordering::Relaxed);
    }
    let pin = Arc::new(GatePin {
        owner: Arc::downgrade(owner) as Weak<dyn Gated>,
        which,
        inputs: FanIn::new(sources),
    });
    owner.clock_gate().pins.lock().push(Arc::clone(&pin));
    Some(SinkPin { sink: pin, line: 0 })
}

/// Declare both gate pins on a class schema.
///
/// One call, so that a class cannot declare the enable and forget the reset —
/// and so that the two names are spelled in exactly one place.
#[must_use]
pub fn ports(
    schema: crate::machine::validate::ClassSchema,
) -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::PortDir;
    schema
        .port(ENABLE_PIN, PortDir::In)
        .port(RESET_PIN, PortDir::In)
}

#[cfg(test)]
mod tests;
