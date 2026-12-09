//! The two inputs a reset-and-clock controller drives: `enable` and `reset`.
//!
//! On an STM32 these are `RCC_AHB2ENR.OTGFSEN` and `RCC_AHB2RSTR.OTGFSRST` —
//! bit 12 of each on an STM32L476 (`RCC_AHB2ENR_OTGFSEN_Pos`,
//! `RCC_AHB2RSTR_OTGFSRST_Pos` in ST's `stm32l476xx.h`; RM0351 §6.4.17: "Bit 12
//! OTGFSEN: OTG full speed clock enable", §6.4.11: "Bit 12 OTGFSRST: USB OTG FS
//! reset").
//!
//! # The rules, and where they come from
//!
//! They are `dev::stm32::gate`'s, restated rather than imported: that module
//! is compiled only with the `dev-stm32-*` features, and this controller is a
//! Synopsys core that an ST part happens to instantiate. The behaviour is the
//! one ST documents under every peripheral clock enable register and that
//! module cites:
//!
//! | | |
//! | --- | --- |
//! | an undrawn `enable` | the block is clocked — a board that models no clock controller is not a board whose peripherals are all off |
//! | `enable` low | a read returns zero, a write is dropped, and nothing is reset |
//! | | anything the block counts stops where it is: no frames in host mode |
//! | `reset` rising | the register file returns to its reset values, which soft-disconnects the device half |
//! | `reset` high | the block stays deaf until it is let go |
//!
//! # The bus side of a gated core: this model's choice
//!
//! The manuals say what a gated peripheral's *registers* do. What the USB
//! side of this core does with its clock stopped is not in RM0351's OTG
//! chapter, so this is a decision and not a citation: **a core with no clock
//! answers no token and latches no bus event.** A `SETUP`, `IN` or `OUT` gets
//! silence, which a host sees as a transaction error; a bus reset or a
//! start-of-frame changes nothing. The pull-up is the transceiver's and is
//! not touched, so the device stays *connected* — the gate removes a clock,
//! it does not unplug a cable — and the registers are as they were when the
//! clock comes back. The same reasoning as the frame timer: a block with no
//! clock cannot change a flip-flop.
//!
//! It matters for more than fidelity. A board that never enables the block
//! must not pay for it: an ungated host-mode core runs a frame every
//! `HFIR.FRIVL` clocks from reset, which is an event every 1.25 ms in a
//! machine whose firmware never asked for USB.
//!
//! # Why the level is not serialized
//!
//! For the reason the STM32 gate gives: the level belongs to the controller
//! that drives it, which republishes every gate pin after its own `load`.

use alloc::sync::{Arc, Weak};
use alloc::vec::Vec;

use crate::core::device::{ResetKind, SinkPin};
use crate::core::sync::{AtomicBool, LockRank, Mutex, Ordering};
use crate::core::wire::{FanIn, Level, Resolve, WireId, WireSink};

use super::Dwc2;

/// The name of the clock-enable input.
pub const ENABLE_PIN: &str = "enable";

/// The name of the block-reset input.
pub const RESET_PIN: &str = "reset";

/// The two levels a clock controller drives, and what they mean.
#[derive(Debug)]
pub struct ClockGate {
    /// Whether a board drew an `enable` wire at all. Topology, not state.
    wired: AtomicBool,
    /// The clock-enable bit, as the wire last delivered it.
    clocked: AtomicBool,
    /// The reset bit, as the wire last delivered it.
    in_reset: AtomicBool,
    /// The pins built for this gate. A net holds a sink weakly, so the strong
    /// reference has to live somewhere.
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

    /// Whether the block has a bus clock. True for an unwired gate.
    #[must_use]
    pub fn clocked(&self) -> bool {
        !self.wired.load(Ordering::Relaxed) || self.clocked.load(Ordering::Relaxed)
    }

    /// Whether the reset line is being held.
    #[must_use]
    pub fn in_reset(&self) -> bool {
        self.in_reset.load(Ordering::Relaxed)
    }

    /// Whether the register block answers at all: clocked and not held in
    /// reset.
    #[must_use]
    pub fn live(&self) -> bool {
        self.clocked() && !self.in_reset()
    }

    /// Drive `enable` directly — the route a test with no clock controller
    /// takes. Driving the pin at all is what makes it load-bearing.
    pub fn set_enable(&self, high: bool) {
        self.wired.store(true, Ordering::Relaxed);
        self.clocked.store(high, Ordering::Relaxed);
    }

    /// Record `reset`'s level, and say whether this was its rising edge.
    fn take_reset(&self, high: bool) -> bool {
        !self.in_reset.swap(high, Ordering::Relaxed) && high
    }

    /// Record `reset`'s level and nothing else: for the core, which resets
    /// itself when it reaches the edge (`Dwc2::gate_edge`).
    pub(super) fn set_reset(&self, high: bool) {
        self.in_reset.store(high, Ordering::Relaxed);
    }
}

/// Which of the two inputs a pin is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Input {
    Enable,
    Reset,
}

/// One gate input, as something a wire can drive.
///
/// Holds its core **weakly**: the core owns the pin through its
/// [`ClockGate`], so a strong reference back would be a cycle.
#[derive(Debug)]
pub struct GatePin {
    owner: Weak<Dwc2>,
    which: Input,
    inputs: FanIn,
}

impl WireSink for GatePin {
    fn set_level(&self, src: WireId, _line: u32, level: Level) {
        self.inputs.set(src, level);
        let high = self.inputs.resolve(Resolve::Or).is_high();
        let Some(owner) = self.owner.upgrade() else {
            return;
        };
        // The clock controller drives these after its own critical section,
        // so taking the register lock here is in order.
        let gate = owner.clock_gate();
        let edge = match self.which {
            Input::Enable => gate.clocked() != high,
            Input::Reset => gate.in_reset() != high,
        };
        if edge {
            // The core places the edge, and records the level itself
            // (`Dwc2::gate_edge`). Not for a level that changes nothing — a
            // board's first drive of a pin it drew, the clock controller
            // republishing every gate after a load.
            owner.gate_edge(self.which == Input::Reset, high);
            return;
        }
        match self.which {
            Input::Enable => owner.clock_gate().set_enable(high),
            Input::Reset => {
                if owner.clock_gate().take_reset(high) {
                    owner.reset(ResetKind::Warm);
                }
            }
        }
        // Whether there is a frame to wait for depends on the gate.
        owner.regate();
    }
}

/// The sink for `enable` or `reset`, or `None` for any other port name.
#[must_use]
pub fn sink(owner: &Arc<Dwc2>, port: &str, sources: &[WireId]) -> Option<SinkPin> {
    let which = match port {
        ENABLE_PIN => Input::Enable,
        RESET_PIN => Input::Reset,
        _ => return None,
    };
    if which == Input::Enable {
        // Drawing the wire is the assertion that a clock controller owns this
        // clock, and an enable bit resets low.
        owner.clock_gate().wired.store(true, Ordering::Relaxed);
    }
    let pin = Arc::new(GatePin {
        owner: Arc::downgrade(owner),
        which,
        inputs: FanIn::new(sources),
    });
    owner.clock_gate().pins.lock().push(Arc::clone(&pin));
    Some(SinkPin { sink: pin, line: 0 })
}
