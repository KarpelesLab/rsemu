//! An Intel 8259A programmable interrupt controller.
//!
//! # Sources
//!
//! * *Intel 8259A/8259A-2/8259A-8 Programmable Interrupt Controller* data
//!   sheet. The initialization sequence (ICW1-ICW4), the operation command
//!   words (OCW1-OCW3), the priority resolver, the end-of-interrupt commands,
//!   special mask mode, poll mode, the automatic-rotation modes and the
//!   spurious `IR7` are all from it.
//! * *IBM Personal Computer AT Technical Reference* (1984) for the wiring: two
//!   of these chips, the slave's `INT` on the master's `IR2`, and the vector
//!   bases the BIOS programs (0x08 and 0x70).
//! * The OSDev wiki's *8259 PIC* page, for the same facts restated by people
//!   who have tested them against hardware.
//!
//! No emulator source was consulted (`CLAUDE.md`, provenance).
//!
//! # The register block
//!
//! Two bytes, because the chip decodes one address line:
//!
//! ```text
//!   0  write  ICW1 when bit 4 is set;
//!             OCW2 when bits 4 and 3 are clear;
//!             OCW3 when bit 4 is clear and bit 3 is set
//!      read   IRR or ISR, whichever the last OCW3 selected, or the poll byte
//!   1  write  ICW2/ICW3/ICW4 while initialization is in progress, else OCW1
//!      read   IMR
//! ```
//!
//! One write port carrying three different words, told apart by two bits of
//! the data, is the part that surprises people. It is also why a driver that
//! writes OCW2 with bit 4 accidentally set silently re-initializes the chip.
//!
//! # The acknowledge cycle, which is the point of the chip
//!
//! `INT` is a level: it says "something is pending". The vector is *not* on
//! that wire. When the CPU takes the interrupt it runs two `INTA` pulses, and
//! the controller answers with `vector_base | level` — that is
//! [`IntAck::acknowledge`], and it is where a request moves from *requested*
//! (IRR) to *in service* (ISR).
//!
//! If nothing is pending when the acknowledge arrives, the chip answers with
//! the **spurious** vector `base | 7` and sets no ISR bit. That is not a
//! defensive default: a request can genuinely disappear between the CPU
//! sampling `INT` and acknowledging it — a short noise pulse on an
//! edge-triggered input, or a device that withdrew a level — and the data
//! sheet defines the answer. It is why every PC interrupt handler checks
//! whether IRQ7 is really in service before sending an EOI.
//!
//! # Cascading
//!
//! A slave's `INT` output drives one of the master's `IR` inputs, so the two
//! pins are one net. On the second `INTA` pulse the master, seeing that the
//! winning level is one of the cascade levels in its ICW3, puts the slave's ID
//! on the cascade bus and *the slave* drives the vector. Here that is a
//! delegation: [`Device::attach_int_ack`] gives the master a weak handle on the
//! slave's handler, and [`IntAck::acknowledge`] forwards to it while still
//! setting the master's own ISR bit for the cascade level. Which is exactly
//! why a handler for a slave interrupt must send an EOI to *both* chips.
//!
//! # The ELCR, which is not part of the chip
//!
//! A second one-byte region, [`region("elcr")`](Device::region), carries the
//! chipset's edge/level control register — 0x4d0 for the master, 0x4d1 for the
//! slave. It is a per-line override of ICW1's LTIM, and it exists because LTIM
//! is one bit for all eight inputs while a machine with PCI needs the timer
//! edge-triggered and a shared PCI line level-triggered at the same time. See
//! `Elcr`. Firmware that configures PCI interrupts programs it, and a chip
//! that ignored it would mis-trigger every shared interrupt afterwards.

use alloc::boxed::Box;
use alloc::format;
use alloc::string::{String, ToString};
use alloc::sync::{Arc, Weak};
use alloc::vec::Vec;

use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::value::{Endian, Width};
use crate::core::wire::{
    FanIn, IntAck, IntAckCycle, IntAckResponse, Level, Resolve, WireId, WireSink, WireSource,
};
use crate::machine::realize::Instance;
use crate::machine::validate::ClassSchema;

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "pc.pic";

/// The snapshot chunk version. Bump with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// How much address space the register block answers.
///
/// One address line, two ports. The PC/AT decodes the master at 0x20-0x21 and
/// the slave at 0xa0-0xa1, but that is the board's business, not the chip's.
pub const REGISTER_WINDOW_LEN: u64 = 2;

/// How much address space the edge/level control register answers.
///
/// One byte, mapped at 0x4d0 for the master and 0x4d1 for the slave.
pub const ELCR_WINDOW_LEN: u64 = 1;

/// How many interrupt request inputs the part has.
pub const INPUTS: u8 = 8;

/// The level a chip with nothing pending reports on an acknowledge.
///
/// The lowest priority input, so a spurious interrupt costs the least: the
/// handler that gets it is the one least likely to be doing something urgent.
const SPURIOUS_LEVEL: u8 = 7;

// -- ICW1 (port 0, bit 4 set) -----------------------------------------------

/// The bit that makes a write to port 0 an ICW1 rather than an OCW2 or OCW3.
const ICW1_INIT: u8 = 0x10;
/// IC4: an ICW4 will follow. Clear means every ICW4 option reads as zero.
const ICW1_IC4: u8 = 0x01;
/// SNGL: one chip in the system, so no ICW3 is sent.
const ICW1_SNGL: u8 = 0x02;
/// LTIM: the IR inputs are level-triggered rather than edge-triggered.
const ICW1_LTIM: u8 = 0x08;

// -- ICW4 -------------------------------------------------------------------

/// AEOI: the in-service bit is reset at the end of the acknowledge cycle.
const ICW4_AEOI: u8 = 0x02;
/// SFNM: special fully nested mode, for a master with cascaded slaves.
const ICW4_SFNM: u8 = 0x10;

// -- OCW3 (port 0, bit 4 clear, bit 3 set) ----------------------------------

/// The bit that makes a write to port 0 an OCW3 rather than an OCW2.
const OCW3_SELECT: u8 = 0x08;
/// RIS: with RR set, read ISR instead of IRR.
const OCW3_RIS: u8 = 0x01;
/// RR: this word carries a read-register command.
const OCW3_RR: u8 = 0x02;
/// P: the next read of port 0 is a poll.
const OCW3_POLL: u8 = 0x04;
/// SMM: the special mask mode bit, meaningful only with ESMM set.
const OCW3_SMM: u8 = 0x20;
/// ESMM: this word carries a special-mask-mode command.
const OCW3_ESMM: u8 = 0x40;

// -- OCW2 command codes, from its top three bits ----------------------------

/// Clear the rotate-in-automatic-EOI flag.
const OCW2_CLEAR_ROTATE_AEOI: u8 = 0b000;
/// Non-specific EOI: clear the highest-priority in-service bit.
const OCW2_EOI: u8 = 0b001;
/// No operation.
const OCW2_NOP: u8 = 0b010;
/// Specific EOI: clear the in-service bit named in bits 0-2.
const OCW2_SPECIFIC_EOI: u8 = 0b011;
/// Set the rotate-in-automatic-EOI flag.
const OCW2_SET_ROTATE_AEOI: u8 = 0b100;
/// Non-specific EOI, then make the level just cleared the lowest priority.
const OCW2_ROTATE_EOI: u8 = 0b101;
/// Make the level named in bits 0-2 the lowest priority. No EOI.
const OCW2_SET_PRIORITY: u8 = 0b110;
/// Specific EOI, then make that level the lowest priority.
const OCW2_ROTATE_SPECIFIC_EOI: u8 = 0b111;

/// The poll byte's "an interrupt is pending" bit.
const POLL_PENDING: u8 = 0x80;

/// Which chip of a cascade this one is.
///
/// On real silicon the `SP/EN` pin decides — held high for a master, low for a
/// slave — and in buffered mode the same pin becomes an output, at which point
/// ICW4's M/S bit decides instead. Neither is a thing a machine description
/// can wire, so it is a property. It selects the meaning of ICW3 and nothing
/// else.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Mode {
    /// ICW3 is a bitmap of the inputs a slave is cascaded onto.
    Master,
    /// ICW3 is this chip's own three-bit cascade ID.
    Slave,
    /// The only chip in the system: no ICW3 is sent at all.
    Single,
}

impl Mode {
    /// Parse the `mode` property.
    fn parse(text: &str) -> Mode {
        match text {
            "slave" => Mode::Slave,
            "single" => Mode::Single,
            _ => Mode::Master,
        }
    }

    /// The property spelling, for `Debug` and diagnostics.
    fn as_str(self) -> &'static str {
        match self {
            Mode::Master => "master",
            Mode::Slave => "slave",
            Mode::Single => "single",
        }
    }
}

/// Everything the guest can see or change.
///
/// The default is all zeros, which is *not* a documented power-on state: the
/// data sheet says nothing about the chip before ICW1, because in a real
/// machine nothing reads it before the BIOS initializes it. Zero is the
/// reproducible choice, and determinism is a first-class mode.
#[derive(Debug, Default, Clone, PartialEq, Eq)]
struct State {
    /// Interrupt request register: what has been requested.
    irr: u8,
    /// In-service register: what a handler is currently running for.
    isr: u8,
    /// Interrupt mask register, from OCW1. A set bit inhibits that level.
    imr: u8,
    /// ICW2, with the low three bits forced clear: the vector is `base | level`.
    vector_base: u8,
    /// ICW3. A cascade bitmap on a master, this chip's ID on a slave.
    icw3: u8,
    /// Where the initialization sequence has got to: 0 = not initializing,
    /// 1 = ICW2 expected, 2 = ICW3 expected, 3 = ICW4 expected.
    init_step: u8,
    /// ICW1's IC4: whether an ICW4 closes the sequence.
    expect_icw4: bool,
    /// ICW1's SNGL: no ICW3 is sent.
    single: bool,
    /// ICW1's LTIM: the inputs are level-triggered.
    level_triggered: bool,
    /// ICW4's AEOI: the acknowledge cycle sets no in-service bit.
    auto_eoi: bool,
    /// ICW4's SFNM: a request at a level already in service is let through, so
    /// a higher-priority interrupt inside a cascaded slave still gets out.
    sfnm: bool,
    /// The level that currently has the highest priority. Rotation moves it.
    priority_base: u8,
    /// OCW3's RIS: a read of port 0 returns ISR rather than IRR.
    read_isr: bool,
    /// OCW3's special mask mode: an in-service bit no longer inhibits lower
    /// levels, so a handler can unmask below itself by masking its own level.
    special_mask: bool,
    /// An OCW3 poll command is armed and the next read of port 0 answers it.
    poll_armed: bool,
    /// OCW2's rotate-in-automatic-EOI flag.
    rotate_on_aeoi: bool,
    /// What each IR pin is doing, which is not the same as IRR: an
    /// edge-triggered input latches into IRR and stays there, while the pin
    /// may already have gone away. Kept so a rising edge can be recognized as
    /// one, and saved for the same reason.
    pin_level: u8,
    /// The edge/level control register: a set bit makes that line
    /// level-triggered. **Not part of the 8259A** — see `Elcr`.
    elcr: u8,
    /// Whether the ELCR has ever been written.
    ///
    /// A board with no ELCR at all leaves the trigger mode to ICW1's LTIM, and
    /// a chip that came up on such a board must keep behaving that way rather
    /// than silently reading an all-zero latch as "every line edge-triggered".
    /// So the latch only takes over once firmware has actually programmed it.
    elcr_written: bool,
}

impl State {
    /// Whether `line` is level-triggered.
    ///
    /// The ELCR overrides LTIM per line once it has been programmed, which is
    /// the whole reason the chipset has one: an AT wants IRQ0 and IRQ1 edge
    /// triggered and a shared PCI line level triggered, and LTIM is one bit
    /// for the whole chip.
    fn line_is_level(&self, line: u8) -> bool {
        if self.elcr_written {
            self.elcr & (1 << line) != 0
        } else {
            self.level_triggered
        }
    }

    /// The level at priority position `index`.
    fn level_at(&self, index: u8) -> u8 {
        self.priority_base.wrapping_add(index) & 7
    }

    /// The priority position of the highest-priority in-service level, or 8
    /// when nothing is in service.
    fn in_service_priority(&self) -> u8 {
        (0..INPUTS)
            .find(|i| self.isr & (1 << self.level_at(*i)) != 0)
            .unwrap_or(INPUTS)
    }

    /// The level the priority resolver would offer the CPU, if any.
    ///
    /// The highest-priority unmasked request that outranks everything already
    /// in service. Two modes bend that:
    ///
    /// * special mask mode drops the in-service test entirely — the mask is
    ///   then the *only* thing that inhibits a level, which is what lets a
    ///   handler enable interrupts below its own;
    /// * SFNM lets a request at the level already in service through, because
    ///   on a master that level is a whole slave and a higher-priority request
    ///   inside it must not be held up by the one being serviced.
    fn resolve(&self) -> Option<u8> {
        let candidates = self.irr & !self.imr;
        if candidates == 0 {
            return None;
        }
        let blocked_at = if self.special_mask {
            INPUTS
        } else {
            self.in_service_priority()
        };
        for i in 0..INPUTS {
            let level = self.level_at(i);
            if candidates & (1 << level) == 0 {
                continue;
            }
            // The first candidate found is the highest priority one. If it is
            // blocked, so is everything below it, so there is no point looking
            // further.
            return if i < blocked_at || (i == blocked_at && self.sfnm) {
                Some(level)
            } else {
                None
            };
        }
        None
    }

    /// Clear the highest-priority in-service bit, and say which it was.
    ///
    /// This is the non-specific EOI: the chip resolves "the interrupt that was
    /// just being handled" from priority alone, which is correct precisely
    /// because a handler cannot be interrupted by anything of lower priority.
    fn nonspecific_eoi(&mut self) -> Option<u8> {
        let index = self.in_service_priority();
        if index >= INPUTS {
            return None;
        }
        let level = self.level_at(index);
        self.isr &= !(1 << level);
        Some(level)
    }

    /// Make `level` the lowest priority, so the one after it becomes highest.
    fn rotate_to(&mut self, level: u8) {
        self.priority_base = level.wrapping_add(1) & 7;
    }

    /// Apply ICW1: the chip's own reset.
    fn begin_init(&mut self, icw1: u8) {
        self.expect_icw4 = icw1 & ICW1_IC4 != 0;
        self.single = icw1 & ICW1_SNGL != 0;
        self.level_triggered = icw1 & ICW1_LTIM != 0;
        self.imr = 0;
        self.isr = 0;
        self.read_isr = false;
        self.special_mask = false;
        self.poll_armed = false;
        self.priority_base = 0;
        self.rotate_on_aeoi = false;
        // ICW1 clears every ICW4 option; if IC4 is set they are programmed
        // again in a moment, and if it is clear the data sheet says they read
        // as zero (non-buffered, no auto-EOI).
        self.auto_eoi = false;
        self.sfnm = false;
        // "The edge sense circuit is reset, meaning that following
        // initialization an interrupt request input must make a low-to-high
        // transition to generate an interrupt" — so the latched requests go,
        // but the *remembered pin levels* stay: a line that is already high
        // and stays high produces no new edge. In level mode there is no edge
        // to speak of and IRR simply follows the pins.
        //
        // The ELCR is left alone on purpose: it belongs to the chipset, not to
        // the 8259A, and an ICW1 does not reach across the board to clear it.
        self.irr = self.pin_level & self.level_mask();
        self.init_step = 1;
    }

    /// Which lines are currently level-triggered, as a bitmap.
    fn level_mask(&self) -> u8 {
        let mut mask = 0u8;
        for line in 0..INPUTS {
            if self.line_is_level(line) {
                mask |= 1 << line;
            }
        }
        mask
    }

    /// Program the ELCR and re-derive IRR for the lines that changed sense.
    ///
    /// A line that has just become level-triggered stops having a latch, so its
    /// request is whatever the pin is doing right now — which may mean dropping
    /// a request latched while it was an edge input.
    fn write_elcr(&mut self, value: u8) {
        self.elcr = value;
        self.elcr_written = true;
        let level = self.level_mask();
        self.irr = (self.irr & !level) | (self.pin_level & level);
    }

    /// Advance the initialization sequence by one control word.
    fn init_word(&mut self, value: u8) {
        match self.init_step {
            1 => {
                // ICW2. The low three bits are supplied by the level, so a
                // base of 0x08 and IR3 is vector 0x0b.
                self.vector_base = value & 0xf8;
                self.init_step = if !self.single {
                    2
                } else if self.expect_icw4 {
                    3
                } else {
                    0
                };
            }
            2 => {
                self.icw3 = value;
                self.init_step = if self.expect_icw4 { 3 } else { 0 };
            }
            _ => {
                // ICW4. The buffered-mode bits (BUF, M/S) are accepted and
                // ignored: they configure `SP/EN` as an output that enables a
                // bus transceiver, and this model has no transceiver — the
                // master/slave role is the `mode` property. µPM (bit 0) is
                // likewise ignored, because 8080/8085 mode changes how the
                // vector is formed and no PC ever selects it.
                self.auto_eoi = value & ICW4_AEOI != 0;
                self.sfnm = value & ICW4_SFNM != 0;
                self.init_step = 0;
            }
        }
    }
}

/// The register block, as something an address space can dispatch to, plus the
/// pins that hang off it.
///
/// The device owns this `Arc` and hands out weak references, which is what both
/// [`Device::sink`] and [`Device::int_ack`] require.
#[derive(Debug)]
struct Registers {
    state: Mutex<State>,
    /// The `INT` output, at [`LockRank::LEAF`] so the line can be driven with
    /// nothing else held. Driving it re-enters whatever is listening — a CPU,
    /// or another 8259A — so holding the state lock across it would be the
    /// re-entrancy bug this chip exists to demonstrate.
    out: Mutex<Option<WireSource>>,
    /// Per input line, what answers an acknowledge that lands on it: a slave's
    /// handler, weakly held because the machine owns both devices.
    acks: Mutex<[Option<Weak<dyn IntAck>>; INPUTS as usize]>,
    mode: Mode,
}

/// The edge/level control register, as a region of its own.
///
/// The ELCR is **not** part of the 8259A. It is a chipset latch that sits
/// between the board's interrupt lines and the controller's IR pins, one byte
/// per chip, and each bit overrides ICW1's LTIM for one line. It exists because
/// LTIM is a single bit for the whole chip and a PCI machine needs IRQ0 and
/// IRQ1 edge-triggered while the shared PCI lines are level-triggered.
///
/// It lives on this device rather than on a chipset device of its own because
/// it is per-controller state that only the controller can act on, and a
/// separate device would have to reach into this one's IRR to do it. A machine
/// file maps it at 0x4d0 for the master and 0x4d1 for the slave.
#[derive(Debug)]
struct Elcr {
    regs: Arc<Registers>,
}

impl MemOps for Elcr {
    fn read(&self, _offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> MemResult {
        let [byte] = dst else {
            return Err(BusError::BadAccess);
        };
        // A pure latch read: no side effect, so a debug read needs no special
        // case and gets the same answer the guest would.
        *byte = self.regs.state.lock().elcr;
        Ok(())
    }

    fn write(&self, _offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        let [value] = src else {
            return Err(BusError::BadAccess);
        };
        if attrs.debug {
            // Changing a line's trigger mode changes whether a still-asserted
            // device re-interrupts, which is not a harmless thing for a
            // debugger to do behind the guest's back.
            return Err(BusError::BadAccess);
        }
        self.regs.write_elcr(*value);
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U8, Endian::Little)
    }
}

/// One IR input pin.
///
/// The [`FanIn`] is why this is a separate object per line: several devices may
/// wire-OR onto one IR line — on a PC/AT, IRQ5 is a whole ISA slot's worth of
/// cards — and a pin told "low" must know whether some *other* driver is still
/// asserting before it withdraws the request.
#[derive(Debug)]
struct InputPin {
    regs: Arc<Registers>,
    line: u8,
    inputs: FanIn,
}

impl WireSink for InputPin {
    fn set_level(&self, src: WireId, _line: u32, level: Level) {
        self.inputs.set(src, level);
        let high = self.inputs.resolve(Resolve::Or).is_high();
        self.regs.set_pin(self.line, high);
        self.regs.refresh();
    }
}

/// An Intel 8259A programmable interrupt controller.
#[derive(Debug)]
pub struct Pic8259 {
    regs: Arc<Registers>,
    region: RegionRef,
    /// The chipset's edge/level latch, thirty-odd addresses away from the chip
    /// itself, so a separate region.
    elcr: RegionRef,
    /// The device's own references to its input pins. A net holds only weak
    /// ones, so something has to keep them alive.
    pins: Mutex<Vec<Arc<InputPin>>>,
}

impl Registers {
    /// Record a pin's level and turn it into a request.
    ///
    /// The whole edge/level distinction lives here. Edge-triggered inputs latch
    /// on the rising edge and are cleared by the acknowledge, so a line that
    /// stays high requests exactly once. Level-triggered inputs make IRR a
    /// mirror of the pins, so a device still asserting after its EOI is
    /// serviced again immediately — which is what shared PCI-style interrupts
    /// need and what an edge-triggered line famously loses.
    fn set_pin(&self, line: u8, high: bool) {
        let mask = 1u8 << line;
        let mut state = self.state.lock();
        let was_high = state.pin_level & mask != 0;
        if high {
            state.pin_level |= mask;
        } else {
            state.pin_level &= !mask;
        }
        if state.line_is_level(line) {
            if high {
                state.irr |= mask;
            } else {
                state.irr &= !mask;
            }
        } else if high && !was_high {
            state.irr |= mask;
        }
    }

    /// Which ELCR bits this chip's board lets software change.
    ///
    /// A board fact, not a chip one: the AT hardwires the lines whose timing
    /// the machine itself depends on. On the master those are IR0 (the 8254
    /// tick), IR1 (the keyboard) and IR2 (the cascade, which is the slave's
    /// `INT` and edge-triggered by construction); on the slave they are IR0 —
    /// IRQ8, the RTC — and IR5 — IRQ13, the coprocessor error. Those bits read
    /// back zero however they are written. A single chip belongs to no such
    /// board, so nothing is fixed.
    fn elcr_mask(&self) -> u8 {
        match self.mode {
            Mode::Master => !0b0000_0111,
            Mode::Slave => !0b0010_0001,
            Mode::Single => 0xff,
        }
    }

    /// Program the ELCR, then re-evaluate `INT`.
    fn write_elcr(&self, value: u8) {
        {
            let mut state = self.state.lock();
            let masked = value & self.elcr_mask();
            state.write_elcr(masked);
        }
        self.refresh();
    }

    /// Drive the `INT` output. Never called with the state lock held.
    fn drive(&self, asserted: bool) {
        let out = self.out.lock().clone();
        if let Some(out) = out {
            out.set(Level::from_bool(asserted));
        }
    }

    /// Recompute `INT` from the current state and drive it.
    fn refresh(&self) {
        let asserted = self.state.lock().resolve().is_some();
        self.drive(asserted);
    }

    /// Whether a winning level should be answered by a cascaded slave.
    ///
    /// Only a master interprets ICW3 as a bitmap; on a slave the same register
    /// is its own ID, and reading it as a cascade mask would make a slave try
    /// to delegate to itself.
    fn cascades(&self, state: &State, level: u8) -> bool {
        self.mode == Mode::Master && state.icw3 & (1 << level) != 0
    }

    /// Move the winning level from requested to in service, and report it.
    ///
    /// `None` means nothing was pending: the caller answers spuriously.
    fn take_request(&self, state: &mut State) -> Option<u8> {
        let level = state.resolve()?;
        if !state.line_is_level(level) {
            // The edge latch is what is being consumed. In level mode there is
            // no latch, so IRR keeps following the pin and the ISR bit is the
            // only thing holding the request off.
            state.irr &= !(1 << level);
        }
        if state.auto_eoi {
            // AEOI resets the in-service bit at the end of the second INTA
            // pulse, so it is never observably set. The mode exists for systems
            // that never nest; the rotation option makes it round-robin.
            if state.rotate_on_aeoi {
                state.rotate_to(level);
            }
        } else {
            state.isr |= 1 << level;
        }
        Some(level)
    }

    /// The read a poll command answers.
    fn poll_byte(&self, state: &mut State) -> u8 {
        state.poll_armed = false;
        match self.take_request(state) {
            // Bit 7 says there is something, bits 2-0 say what. Delegation is
            // deliberately not done here: a poll is software asking this chip
            // what it has, and software that polls a cascade polls both chips.
            Some(level) => POLL_PENDING | level,
            None => 0,
        }
    }

    /// Read one of the two ports. `debug` suppresses every side effect.
    fn read_port(&self, port: u8, debug: bool) -> u8 {
        let mut state = self.state.lock();
        match port {
            0 if state.poll_armed && !debug => self.poll_byte(&mut state),
            // A debugger reading port 0 with a poll armed gets the selected
            // register and leaves the poll for the guest, because answering it
            // would set an in-service bit nobody will ever EOI.
            0 if state.read_isr => state.isr,
            0 => state.irr,
            _ => state.imr,
        }
    }

    /// Write port 0: ICW1, OCW2 or OCW3, told apart by bits 4 and 3.
    fn write_command(&self, state: &mut State, value: u8) {
        if value & ICW1_INIT != 0 {
            state.begin_init(value);
            return;
        }
        if value & OCW3_SELECT != 0 {
            // OCW3.
            if value & OCW3_ESMM != 0 {
                state.special_mask = value & OCW3_SMM != 0;
            }
            if value & OCW3_RR != 0 {
                state.read_isr = value & OCW3_RIS != 0;
            }
            if value & OCW3_POLL != 0 {
                state.poll_armed = true;
            }
            return;
        }
        // OCW2.
        let level = value & 7;
        match value >> 5 {
            OCW2_EOI => {
                state.nonspecific_eoi();
            }
            OCW2_SPECIFIC_EOI => state.isr &= !(1 << level),
            OCW2_ROTATE_EOI => {
                if let Some(cleared) = state.nonspecific_eoi() {
                    state.rotate_to(cleared);
                }
            }
            OCW2_ROTATE_SPECIFIC_EOI => {
                state.isr &= !(1 << level);
                state.rotate_to(level);
            }
            OCW2_SET_PRIORITY => state.rotate_to(level),
            OCW2_SET_ROTATE_AEOI => state.rotate_on_aeoi = true,
            OCW2_CLEAR_ROTATE_AEOI => state.rotate_on_aeoi = false,
            // 010 is the data sheet's no-op, and everything else is one of the
            // codes above; `value >> 5` has no other values.
            _ => debug_assert_eq!(value >> 5, OCW2_NOP),
        }
    }

    /// Write one of the two ports.
    fn write_port(&self, port: u8, value: u8) {
        {
            let mut state = self.state.lock();
            if port == 0 {
                self.write_command(&mut state, value);
            } else if state.init_step != 0 {
                state.init_word(value);
            } else {
                // OCW1: the mask. Unmasking a level whose request is still
                // latched in IRR raises `INT` on the spot, which the refresh
                // below takes care of.
                state.imr = value;
            }
        }
        self.refresh();
    }
}

impl IntAck for Registers {
    /// An 8259A answers any acknowledge cycle that reaches it: the part has no
    /// notion of the priority level a 68000 would present, and on the bus it
    /// was designed for nothing is presented at all. So `cycle` is not
    /// inspected — it is only handed on to a slave, because the second `INTA`
    /// pulse is the same cycle.
    fn acknowledge(&self, cycle: IntAckCycle) -> IntAckResponse {
        let (vector, delegate) = {
            let mut state = self.state.lock();
            match self.take_request(&mut state) {
                Some(level) => {
                    let slave = self
                        .cascades(&state, level)
                        .then(|| self.acks.lock()[level as usize].clone())
                        .flatten();
                    (u32::from(state.vector_base | level), slave)
                }
                // Nothing pending. A request can go away between the CPU
                // sampling `INT` and acknowledging it, and the data sheet's
                // answer is IR7's vector with no in-service bit set — which is
                // exactly how a handler tells a spurious IRQ7 from a real one.
                None => (u32::from(state.vector_base | SPURIOUS_LEVEL), None),
            }
        };
        // Outside the lock, because the slave's acknowledge drops its own `INT`
        // and that lands straight back on this chip's IR pin. The second `INTA`
        // pulse is this same cycle: whatever the slave drives is the answer,
        // passed back unchanged.
        //
        // The master answers for itself when there is no slave to ask, or when
        // whatever is wired where a slave belongs declines — an 8259A never
        // does. A cascade level with nothing behind it is a machine wired with
        // an ICW3 bit the board does not have, not something to panic over.
        let response = delegate
            .as_ref()
            .and_then(Weak::upgrade)
            .map(|slave| slave.acknowledge(cycle))
            .filter(|response| response.answered())
            .unwrap_or(IntAckResponse::Vector(vector));
        self.refresh();
        response
    }
}

impl MemOps for Registers {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        let [byte] = dst else {
            return Err(BusError::BadAccess);
        };
        *byte = self.read_port((offset & 1) as u8, attrs.debug);
        if !attrs.debug {
            // A poll consumes a request, so `INT` may have to fall.
            self.refresh();
        }
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        let [value] = src else {
            return Err(BusError::BadAccess);
        };
        if attrs.debug {
            // There is no harmless write. Every value on either port either
            // re-initializes the chip, acknowledges an interrupt or changes
            // which levels reach the CPU (`ROADMAP.md` §15, invariant 5).
            return Err(BusError::BadAccess);
        }
        self.write_port((offset & 1) as u8, *value);
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        // An 8-bit part on an 8-bit bus, and the two ports are unrelated
        // registers: a 16-bit access would invent an order between an ICW1 and
        // the ICW2 that must follow it.
        AccessConstraints::word(Width::U8, Endian::Little)
    }
}

impl Pic8259 {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if `mode` is not one
    /// of `master`, `slave` or `single`, or if a property this class does not
    /// know was given.
    pub fn new(props: &Props) -> Result<Pic8259> {
        let mut r = props.reader();
        let mode = Mode::parse(r.or_enum("mode", "master", &["master", "slave", "single"])?);
        r.finish()?;
        Ok(Pic8259::with_mode(mode))
    }

    /// One in the default configuration: a master, uninitialized.
    #[must_use]
    pub fn default_device() -> Pic8259 {
        Pic8259::with_mode(Mode::Master)
    }

    fn with_mode(mode: Mode) -> Pic8259 {
        let regs = Arc::new(Registers {
            state: Mutex::with_rank(LockRank::DEVICE, State::default()),
            out: Mutex::with_rank(LockRank::LEAF, None),
            acks: Mutex::with_rank(LockRank::LEAF, [const { None }; INPUTS as usize]),
            mode,
        });
        let region: RegionRef = Arc::new(Region::io(
            CLASS_NAME,
            REGISTER_WINDOW_LEN,
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        let elcr: RegionRef = Arc::new(Region::io(
            "pc.pic.elcr",
            ELCR_WINDOW_LEN,
            Arc::new(Elcr {
                regs: Arc::clone(&regs),
            }) as Arc<dyn MemOps>,
        ));
        Pic8259 {
            regs,
            region,
            elcr,
            pins: Mutex::with_rank(LockRank::LEAF, Vec::new()),
        }
    }

    /// Which chip of a cascade this is, as the property spells it.
    #[must_use]
    pub fn mode(&self) -> &'static str {
        self.regs.mode.as_str()
    }

    /// Whether `INT` is currently asserted.
    #[must_use]
    pub fn int_asserted(&self) -> bool {
        self.regs.state.lock().resolve().is_some()
    }

    /// The in-service register, for tests and the monitor.
    #[must_use]
    pub fn in_service(&self) -> u8 {
        self.regs.state.lock().isr
    }

    /// The interrupt request register, for tests and the monitor.
    #[must_use]
    pub fn requested(&self) -> u8 {
        self.regs.state.lock().irr
    }

    /// The input pin number `port` names, if it names one.
    fn pin_number(port: &str) -> Option<u8> {
        let level: u8 = port.strip_prefix("ir")?.parse().ok()?;
        (level < INPUTS).then_some(level)
    }
}

/// The `pc.pic` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "Intel 8259A programmable interrupt controller",
    properties: &[PropertySpec {
        name: "mode",
        kind: ValueKind::Str,
        required: false,
        summary: "which chip of a cascade this is: master, slave or single (default master)",
    }],
    construct: |props| Ok(Box::new(Pic8259::new(props)?)),
};

impl Device for Pic8259 {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        {
            let mut state = self.regs.state.lock();
            // The IR pin levels survive, for the reason [`State::begin_init`]
            // already gives about the same event on the ICW1 path: the edge
            // sense circuit is reset, so nothing latches, but a line the board
            // is *still holding high* has not moved and the chip has no way to
            // learn that it did. Nothing re-announces it either — `announce`
            // here is the `int` output, and a driver whose level did not change
            // delivers nothing. Forgetting the level costs a level-triggered
            // request outright, and turns the next re-announcement of that
            // unchanged high into a fabricated rising edge — which is exactly
            // what `Wire::refresh` does on every snapshot load.
            let pins = state.pin_level;
            *state = State::default();
            state.pin_level = pins;
            state.irr = state.pin_level & state.level_mask();
        }
        self.regs.drive(false);
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        match name {
            "" | "regs" => Some(Arc::clone(&self.region)),
            "elcr" => Some(Arc::clone(&self.elcr)),
            _ => None,
        }
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        let line = Pic8259::pin_number(port)?;
        // The fan-in can only be built now: it is told its sources at
        // construction and no `WireId` existed when this chip was made.
        //
        // Nothing seeds `pin_level` from it, and nothing needs to: an IR line
        // idles low, a fresh `FanIn` holds every source low, and
        // `State::default` agrees with both. The 8254's `gate2` needed the
        // opposite treatment only because an undriven GATE is pulled *up*. If
        // either default ever moves, this is where the level has to be adopted
        // — a driver idling at its own default announces no change, so the wire
        // will never say it.
        let pin = Arc::new(InputPin {
            regs: Arc::clone(&self.regs),
            line,
            inputs: FanIn::new(sources),
        });
        self.pins.lock().push(Arc::clone(&pin));
        Some(SinkPin {
            sink: pin,
            line: u32::from(line),
        })
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port != "int" {
            return Err(Error::Config {
                at: port.to_string(),
                message: String::from("an 8259A drives one pin, `int`"),
            });
        }
        *self.regs.out.lock() = Some(source);
        Ok(())
    }

    fn attach_int_ack(&self, port: &str, ack: Weak<dyn IntAck>) {
        // Kept per line, because which pin a slave hangs off is exactly what
        // ICW3 names. Anything that is not an IR pin has nothing to answer.
        if let Some(line) = Pic8259::pin_number(port) {
            self.regs.acks.lock()[line as usize] = Some(ack);
        }
    }

    fn int_ack(&self, port: &str) -> Option<Arc<dyn IntAck>> {
        // The device owns this `Arc`; the net gets a `Weak`, so building one
        // here would hand out a reference that is already dead.
        (port == "int").then(|| Arc::clone(&self.regs) as Arc<dyn IntAck>)
    }

    fn announce(&self, port: &str) {
        if port == "int" {
            self.regs.refresh();
        }
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let state = self.regs.state.lock();
        for byte in [
            state.irr,
            state.isr,
            state.imr,
            state.vector_base,
            state.icw3,
            state.init_step,
            state.priority_base,
            state.pin_level,
            state.elcr,
        ] {
            w.write_u8(byte)?;
        }
        for flag in [
            state.expect_icw4,
            state.single,
            state.level_triggered,
            state.auto_eoi,
            state.sfnm,
            state.read_isr,
            state.special_mask,
            state.poll_armed,
            state.rotate_on_aeoi,
            state.elcr_written,
        ] {
            w.write_bool(flag)?;
        }
        Ok(())
        // The attached acknowledge handlers and the `INT` source are wiring,
        // not state: the machine rebuilds them (`ROADMAP.md` §4.5).
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        // A struct literal rather than a default and a run of assignments, so
        // the field order and the wire order are the same list and a field
        // added to one without the other does not compile.
        let state = State {
            irr: r.read_u8()?,
            isr: r.read_u8()?,
            imr: r.read_u8()?,
            vector_base: r.read_u8()?,
            icw3: r.read_u8()?,
            init_step: r.read_u8()?,
            priority_base: r.read_u8()?,
            pin_level: r.read_u8()?,
            elcr: r.read_u8()?,
            expect_icw4: r.read_bool()?,
            single: r.read_bool()?,
            level_triggered: r.read_bool()?,
            auto_eoi: r.read_bool()?,
            sfnm: r.read_bool()?,
            read_isr: r.read_bool()?,
            special_mask: r.read_bool()?,
            poll_armed: r.read_bool()?,
            rotate_on_aeoi: r.read_bool()?,
            elcr_written: r.read_bool()?,
        };
        // Both are indices into an eight-entry order; out of range they would
        // make the priority resolver nonsense rather than merely wrong.
        if state.init_step > 3 {
            return Err(Error::State(format!(
                "snapshot has the 8259A at initialization step {}, of at most 3",
                state.init_step
            )));
        }
        if state.priority_base >= INPUTS {
            return Err(Error::State(format!(
                "snapshot makes level {} the highest priority, of {INPUTS} inputs",
                state.priority_base
            )));
        }
        *self.regs.state.lock() = state;
        self.regs.refresh();
        Ok(())
    }
}

impl Instance for Pic8259 {}

/// Add [`CLASS`] to a registry.
///
/// # Errors
///
/// [`Error::Config`] if the name is claimed.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind [`CLASS`] into the machine graph.
///
/// # Errors
///
/// [`Error::Config`] if the class is bound twice.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Pic8259::new(props)?)))
}

/// What the validator should know about `pc.pic`.
#[must_use]
pub fn schema() -> ClassSchema {
    use crate::machine::validate::{PortDir, PropSchema};
    let mut schema = ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("mode", ValueKind::Str).values(&["master", "slave", "single"]))
        .region("")
        .region("regs")
        .region("elcr")
        .port("int", PortDir::Out);
    for line in 0..INPUTS {
        schema = schema.port(format!("ir{line}"), PortDir::In);
    }
    schema
}

#[cfg(test)]
mod tests;
