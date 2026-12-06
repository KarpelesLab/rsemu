//! An Intel 8254 programmable interval timer.
//!
//! # Sources
//!
//! * *Intel 8254 Programmable Interval Timer* data sheet (order 231164). The
//!   register block, the control word, the six mode definitions with their
//!   waveform diagrams, the gate table, the counter-latch command and the
//!   read-back command all come from it. Every non-obvious rule below cites the
//!   part of it that says so.
//! * *IBM Personal Computer AT Technical Reference* (1984) for the wiring: the
//!   chip answers ports `0x40`-`0x43`, its input clock is the system
//!   `OSC/12` = 1.193181… MHz, counter 0 drives IRQ0, counter 1 drove the DRAM
//!   refresh request, and counter 2 goes to the speaker with its gate on port
//!   `0x61` bit 0 and its output readable in bit 5 of the same port.
//!
//! **No emulator source was consulted** (`CLAUDE.md`, provenance).
//!
//! # The register block
//!
//! ```text
//!   0  counter 0   read the count, write the reload value
//!   1  counter 1   ditto
//!   2  counter 2   ditto
//!   3  control     write only; a read is not driven by the chip
//! ```
//!
//! Everything goes through the same three data ports, so *which* of a counter's
//! bytes a read or a write means is a property of the counter, not of the
//! address: the access mode in the control word says one byte, the other byte,
//! or low-then-high, and in the last case each counter keeps its own read and
//! write toggle. That is the single most common source of confusion in PIT
//! code, and it is why those toggles are architectural state that snapshots.
//!
//! # Time
//!
//! The chip is a **lazily advanced** device (`ROADMAP.md` §4.2). It counts in
//! its own clock domain — the PIT input clock, which a PC machine file declares
//! as the exact rational 105000000/88 Hz — and nothing here ever converts a
//! tick to a second, or reads a host clock, or touches a float.
//!
//! Two halves, both needed:
//!
//! * **Sampled**: a guest latches and reads a counter at an arbitrary instant
//!   and must see the value at that instant. So [`MemOps::read`] and
//!   [`MemOps::write`] catch the chip up through the [`LazyHandle`] first.
//! * **Scheduled**: [`Device::next_event_tick`] reports the tick an output pin
//!   next changes, so IRQ0 is raised on the tick counter 0 actually expires on
//!   rather than at the end of whatever quantum contained it.
//!
//! [`Device::current_tick`] and [`Device::next_event_tick`] are asked with the
//! scheduler's slot held at [`LockRank::LEAF`], the rank nothing nests under,
//! so **neither may take a lock**: both are published into atomics by every
//! critical section that can move the chip.
//!
//! Catch-up walks from output edge to output edge rather than jumping to the
//! target, and drives the wires between the steps. A single `advance_to`
//! spanning several counter-0 periods therefore raises every one of them; the
//! alternative — settling on the final level — would silently swallow timer
//! interrupts whenever a quantum happened to be long.
//!
//! # Pins
//!
//! Three outputs, `out0`, `out1` and `out2`, and one input, `gate2`. Counters 0
//! and 1 have their gates tied high on an AT, so they have no input pin; a
//! counter whose gate is not driven idles high here, which is what an
//! unconnected, pulled-up input does. Counter 2's output also reaches the
//! board's system-control port, over the `out2` wire like any other level.
//!
//! A driven GATE is a different thing from an undriven one, and the difference
//! is not something the wire can announce: a driver that idles low announces a
//! level the net already holds, and [`Wire::set`](crate::core::wire::Wire::set)
//! delivers changes rather than levels. So the moment a `gate2` pin is handed
//! out, the counter is told what level it sits at, and nothing after that —
//! `reset` included — may invent one for it. The level belongs to whatever
//! drives the pin; a reset of this chip does not reach across the pin and
//! change what the board is doing with it. (The 8254 has no RESET pin at all.)

use alloc::boxed::Box;
use alloc::format;
use alloc::string::ToString;
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use crate::core::device::{Device, DeviceClass, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::Props;
use crate::core::sched::{AccessKind, LazyHandle};
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU64, LockRank, Mutex, Ordering};
use crate::core::value::{Endian, Width};
use crate::core::wire::{FanIn, Level, Resolve, WireId, WireSink, WireSource};
use crate::machine::realize::Instance;
use crate::machine::validate::ClassSchema;

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "pc.pit";

/// The snapshot chunk version. Bump with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// How much address space the register block answers.
///
/// Two address lines: three counters and the control word.
pub const REGISTER_WINDOW_LEN: u64 = 4;

/// How many counters an 8254 has.
pub const COUNTERS: usize = 3;

/// The value a read of the write-only control port returns.
///
/// The chip does not drive the bus for it, so what the CPU latches is whatever
/// the bus floats to — ones, on a PC.
const OPEN_BUS: u8 = 0xff;

// ---------------------------------------------------------------------------
// One counter
// ---------------------------------------------------------------------------

/// One of the three counters, and the whole of the chip's behaviour.
///
/// The counting element is held as a plain integer in `1..=modulus` rather than
/// as the 16 bits the guest sees, so that a reload value of zero is the honest
/// 65536 (10000 in BCD) instead of a special case in every expression. The two
/// agree bit for bit on read-back, because 65536 truncated to 16 bits is the
/// zero real hardware shows in the same instant.
#[derive(Debug, Clone, PartialEq, Eq)]
struct Counter {
    /// The count register: what the guest last wrote, in its own
    /// representation (packed BCD when the counter is in BCD mode).
    reload: u16,
    /// The counting element.
    count: u32,
    /// The mode, 0-5. Control-word modes 6 and 7 alias 2 and 3 and are stored
    /// as the mode they alias.
    mode: u8,
    /// The access mode: 1 = low byte only, 2 = high byte only, 3 = low then
    /// high. Zero is the counter-latch command and is never stored.
    access: u8,
    /// Whether the counter counts in BCD.
    bcd: bool,
    /// The OUT pin's level.
    output: bool,
    /// The GATE pin's level.
    ///
    /// The level belongs to whatever drives the pin — on an AT, counter 2's
    /// comes from port 0x61 bit 0 — and this is the chip's latched view of it.
    /// Only [`Counter::set_gate`], through the pin, and the moment the pin is
    /// first connected may write it; a reset must not, because a reset of the
    /// chip does not change what the board is driving.
    ///
    /// It is nevertheless saved. GATE is edge-sensitive as well as
    /// level-sensitive — modes 1 and 5 trigger on a rise and modes 2 and 3
    /// reload on one — so it cannot be rebuilt on load by replaying the wire's
    /// level through [`Counter::set_gate`]: an input the restored chip had been
    /// sitting at for a million ticks would arrive as a fresh edge and reload a
    /// counter that was mid-count. Saving the latched view instead makes the
    /// wire re-announce that `Machine::load_with` performs a confirming no-op,
    /// which is the only way the two agree without one of them inventing an
    /// event.
    gate: bool,
    /// Whether the counting element holds a count and follows the clock.
    ///
    /// Distinct from [`Counter::armed`]: a mode-0 counter that has reached its
    /// terminal count keeps counting — and keeps showing the guest a wrapping
    /// value — long after its output has finished moving.
    loaded: bool,
    /// The count register has been written but not yet transferred into the
    /// counting element. This is the status byte's null-count bit.
    null_count: bool,
    /// The next clock pulse loads the counting element.
    pending_load: bool,
    /// How many clocks go by before that pulse is the *next* one: nonzero
    /// only when the count was written by a processor standing that far past
    /// this chip's own tick (`LazyHandle::writer_tick`).
    ///
    /// The data sheet loads a written count "on the next CLK pulse" after the
    /// write, and on a crystal two processors share the chip stands where the
    /// round began while the writer may be most of a round on. Loading at the
    /// chip's own tick started the count up to a round before the `OUT`
    /// instruction that wrote it — a mode-0 alarm of 597 clocks interrupted
    /// 3 565 cycles after that instruction on `pc-apic`, against 12 508.
    /// Delaying the pulse puts the load where the writer was without
    /// carrying the chip there, which the other processor may not have
    /// reached. Until the pulse the counter is between a write and its load,
    /// exactly as it is for the one clock of an ordinary write.
    load_delay: u64,
    /// An output transition is still to come.
    armed: bool,
    /// A count frozen by the counter-latch or read-back command.
    latched_count: Option<u16>,
    /// A status byte frozen by the read-back command.
    latched_status: Option<u8>,
    /// Access mode 3: the next byte read is the high one.
    read_high: bool,
    /// Access mode 3: the next byte written is the high one.
    write_high: bool,
    /// The low byte of a two-byte write, held until the high byte arrives.
    write_low: u8,
}

impl Default for Counter {
    fn default() -> Counter {
        Counter {
            reload: 0,
            count: 0,
            mode: 0,
            // The data sheet leaves the power-up state undefined — the counters
            // are "in an undefined state" until programmed — but an emulator
            // has to pick one and pick it deterministically. This is the state
            // a `mode 0, low-then-high, binary` control word leaves behind,
            // which is the least surprising thing for a guest that reads before
            // it writes, and it idles every output low so that a fresh net and
            // a fresh chip already agree.
            access: 3,
            bcd: false,
            output: false,
            // Counters 0 and 1 have their gates tied high on an AT, and an
            // undriven input here is pulled up rather than floating: a PIT with
            // nothing wired to it counts.
            gate: true,
            loaded: false,
            null_count: true,
            pending_load: false,
            load_delay: 0,
            armed: false,
            latched_count: None,
            latched_status: None,
            read_high: false,
            write_high: false,
            write_low: 0,
        }
    }
}

impl Counter {
    /// The modulus of the counting element: 65536 binary, 10000 in BCD.
    fn modulus(&self) -> u32 {
        if self.bcd { 10_000 } else { 65_536 }
    }

    /// The value a load transfers into the counting element.
    ///
    /// Zero means the modulus — 65536, or 10000 in BCD — because the counting
    /// element wraps once on the way down and so takes a whole modulus of
    /// clocks to reach zero. That is the reason `outb(0, 0x40)` gives the PC
    /// its 18.2 Hz tick rather than no tick at all.
    fn initial(&self) -> u32 {
        let m = self.modulus();
        // A BCD count with a nibble above 9 is not legal input and the data
        // sheet does not define it; folding it into the modulus keeps every
        // expression below in range at no cost.
        let raw = if self.bcd {
            bcd_to_bin(self.reload)
        } else {
            u32::from(self.reload)
        };
        match raw % m {
            0 => m,
            n => n,
        }
    }

    /// The counting element as the guest reads it back.
    fn element(&self) -> u16 {
        let v = self.count % self.modulus();
        if self.bcd { bin_to_bcd(v) } else { v as u16 }
    }

    /// The read-back status byte.
    fn status(&self) -> u8 {
        (u8::from(self.output) << 7)
            | (u8::from(self.null_count) << 6)
            | (self.access << 4)
            | (self.mode << 1)
            | u8::from(self.bcd)
    }

    /// Whether the gate currently lets this counter count.
    ///
    /// In modes 1 and 5 the gate is a trigger and does not inhibit counting at
    /// all (data sheet, the GATE table); everywhere else it is a level enable.
    fn counting(&self) -> bool {
        match self.mode {
            1 | 5 => true,
            _ => self.gate,
        }
    }

    /// Clocks until the counting element reaches zero.
    fn ticks_to_zero(&self) -> u64 {
        match self.count {
            0 => u64::from(self.modulus()),
            c => u64::from(c),
        }
    }

    /// Clocks until a mode-3 counter's output toggles.
    ///
    /// The square wave decrements by two per clock, so half the count is spent
    /// in each phase. An odd count cannot split evenly, and the data sheet
    /// resolves it by decrementing by one on the first clock of the high half
    /// and by three on the first clock of the low half: the extra clock lands
    /// in the high half, giving `(N+1)/2` high and `(N-1)/2` low.
    fn ticks_to_toggle(&self) -> u64 {
        let c = self.count;
        if c.is_multiple_of(2) {
            return u64::from(c / 2).max(1);
        }
        let first = if self.output { 1 } else { 3 };
        if c <= first {
            // A count of one is illegal in mode 3. Rather than divide by zero,
            // give it a one-clock phase, which is what the shortest phase this
            // model can express looks like.
            return 1;
        }
        u64::from(1 + (c - first) / 2)
    }

    /// Clocks until this counter's next internal event: the pulse that loads
    /// the counting element, an output edge, or a reload.
    ///
    /// `None` when nothing more will happen until the guest or the gate
    /// intervenes. Never `Some(0)` — catch-up that cannot move is a stall.
    fn next_event(&self) -> Option<u64> {
        if self.pending_load {
            return Some(self.load_delay.saturating_add(1));
        }
        if !self.loaded || !self.counting() {
            return None;
        }
        match self.mode {
            // Interrupt on terminal count, and the one-shot: one edge, at zero,
            // and then nothing until the guest writes another count.
            0 | 1 => self.armed.then(|| self.ticks_to_zero()),
            // Rate generator: OUT falls when the count reaches one and rises
            // one clock later, as the counting element reloads.
            2 => Some(if self.output {
                u64::from(self.count).saturating_sub(1).max(1)
            } else {
                1
            }),
            // Square wave: always periodic while it is counting.
            3 => Some(self.ticks_to_toggle()),
            // The two strobes: one clock low at terminal count, then done.
            4 | 5 => {
                if !self.output {
                    Some(1)
                } else if self.armed {
                    Some(self.ticks_to_zero())
                } else {
                    None
                }
            }
            _ => None,
        }
    }

    /// Transfer the count register into the counting element.
    ///
    /// This is the clock pulse the data sheet puts between a write and the
    /// start of counting, and it is what the status byte's null-count bit
    /// reports the absence of.
    fn load(&mut self) {
        self.pending_load = false;
        self.load_delay = 0;
        self.count = self.initial();
        self.null_count = false;
        self.loaded = true;
        self.armed = true;
        match self.mode {
            // The one-shot's output falls on the clock that loads the counter,
            // not on the gate edge that triggered it.
            1 => self.output = false,
            // A rate-generator or square-wave period always begins high.
            2 | 3 => self.output = true,
            _ => {}
        }
    }

    /// Decrement the counting element by `ticks` clocks.
    ///
    /// Never called with more clocks than [`Counter::next_event`] allows, so a
    /// counter that is going to do something does not run past it. A counter
    /// with no event left free-runs, which is a plain modular decrement — the
    /// wrapping is the guest-visible behaviour of a mode-0 counter read after
    /// its terminal count.
    fn run(&mut self, ticks: u64) {
        if ticks == 0 {
            return;
        }
        if self.mode == 3 {
            let mut n = ticks;
            if !self.count.is_multiple_of(2) {
                let first = if self.output { 1 } else { 3 };
                self.count = self.count.saturating_sub(first);
                n -= 1;
            }
            self.count = self.count.saturating_sub((2 * n) as u32);
            return;
        }
        if self.mode == 2 && !self.output {
            // The clock that reloads a rate generator does not also decrement
            // it; the reload is the whole of that clock's business.
            return;
        }
        let m = u64::from(self.modulus());
        let c = u64::from(self.count);
        let d = ticks % m;
        self.count = if c >= d {
            (c - d) as u32
        } else {
            (c + m - d) as u32
        };
    }

    /// Apply the event [`Counter::next_event`] counted down to.
    fn fire(&mut self) {
        match self.mode {
            // Terminal count: OUT goes high and stays high. The counter keeps
            // counting, but its output is finished.
            0 | 1 => {
                self.output = true;
                self.armed = false;
            }
            2 => {
                if self.output {
                    self.output = false;
                } else {
                    self.count = self.initial();
                    self.output = true;
                    // The reload is a load, so it clears the null-count bit and
                    // is where a count written mid-period takes effect.
                    self.null_count = false;
                }
            }
            3 => {
                self.output = !self.output;
                self.count = self.initial();
                self.null_count = false;
            }
            4 | 5 => {
                if self.output {
                    self.output = false;
                } else {
                    self.output = true;
                    self.armed = false;
                }
            }
            _ => {}
        }
    }

    /// Advance this counter by `ticks` clocks.
    ///
    /// The caller never passes more than [`Counter::next_event`] reported, so
    /// at most one event lands, and it lands on the last clock.
    fn advance(&mut self, ticks: u64) {
        if ticks == 0 {
            return;
        }
        if self.pending_load {
            // The clocks before a delayed load go by with the counter between
            // a write and its load, as the one clock of an ordinary write does.
            if ticks <= self.load_delay {
                self.load_delay -= ticks;
                return;
            }
            // A load takes the whole clock pulse. The caller gave us no more
            // than the ticks `next_event` asked for, so this is that pulse.
            self.load();
            return;
        }
        if !self.loaded || !self.counting() {
            return;
        }
        let fires = self.next_event() == Some(ticks);
        self.run(ticks);
        if fires {
            self.fire();
        }
    }

    /// Drive the gate pin.
    fn set_gate(&mut self, level: bool) {
        if level == self.gate {
            return;
        }
        self.gate = level;
        match self.mode {
            // Hardware retriggerable: a rising edge starts, or restarts, the
            // count. A low gate does not stop it.
            1 | 5 => {
                if level {
                    self.pending_load = true;
                    self.load_delay = 0;
                }
            }
            2 | 3 => {
                if level {
                    // A rising edge restarts the period, so the first pulse
                    // after the speaker is enabled is a whole period long.
                    if self.loaded {
                        self.pending_load = true;
                        self.load_delay = 0;
                    }
                } else {
                    // A low gate stops the count *and* forces OUT high, which
                    // is what silences the speaker when port 0x61 bit 0 is
                    // cleared rather than leaving the cone pushed out.
                    self.output = true;
                }
            }
            // Modes 0 and 4: a level enable and nothing more.
            _ => {}
        }
    }

    /// Apply a control word that programs this counter.
    fn program(&mut self, word: u8) {
        self.access = (word >> 4) & 3;
        // Modes 6 and 7 are not separate modes: the mode field's top bit is a
        // don't-care, so 110 is mode 2 and 111 is mode 3.
        self.mode = match (word >> 1) & 7 {
            6 => 2,
            7 => 3,
            m => m,
        };
        self.bcd = word & 1 != 0;
        self.loaded = false;
        self.armed = false;
        self.pending_load = false;
        self.load_delay = 0;
        // The data sheet: writing a control word sets the null-count bit, and
        // only the clock pulse that loads the counting element clears it.
        self.null_count = true;
        self.read_high = false;
        self.write_high = false;
        // A latched value belongs to the programming that latched it, and the
        // read sequence starts over with the new control word.
        self.latched_count = None;
        self.latched_status = None;
        // OUT is low in mode 0 and high in every other mode from the moment the
        // control word is written — no clock pulse required.
        self.output = self.mode != 0;
    }

    /// This counter as it would stand `delta` clocks on, **without moving it**
    /// — a copy, stepped by exactly the arithmetic catch-up uses
    /// ([`Counter::advance`], one event at a time), so the two cannot
    /// disagree.
    ///
    /// What a processor that stands `delta` clocks past this chip's own tick
    /// reads: the counting element and the status byte are pure functions of
    /// the clock between two guest writes (82C54 data sheet, the mode
    /// descriptions and "Read Operations"). Nothing is driven — the copy has
    /// no pins — so no output edge happens here. The scheduler never lets a
    /// reader stand past this chip's next event before that event is
    /// delivered (`core::sched::TickCursor::tick_in`), so in a running machine
    /// the loop turns once and reaches an edge only on the tick it is
    /// delivered on.
    fn at(&self, mut delta: u64) -> Counter {
        let mut probe = self.clone();
        while delta > 0 {
            // `next_event` is never `Some(0)`, so every turn makes progress.
            let step = probe.next_event().map_or(delta, |event| event.min(delta));
            probe.advance(step);
            delta -= step;
        }
        probe
    }

    /// Freeze the counting element, as `live` shows it, for a later read.
    ///
    /// `live` is this counter at the instant the command was written
    /// ([`Counter::at`]). A second latch command before the first latched value
    /// has been read is ignored, so a guest gets the value it asked for rather
    /// than a fresher one (data sheet, counter-latch command).
    fn latch_count(&mut self, live: &Counter) {
        if self.latched_count.is_none() {
            self.latched_count = Some(live.element());
        }
    }

    /// Freeze the status byte, as `live` shows it, on the same terms.
    fn latch_status(&mut self, live: &Counter) {
        if self.latched_status.is_none() {
            self.latched_status = Some(live.status());
        }
    }

    /// Read one byte through this counter's port, with `live` the counter at
    /// the instant of the read ([`Counter::at`]).
    ///
    /// `debug` suppresses every side effect: a monitor must not consume the
    /// latch or step the byte toggle out from under the guest.
    fn read(&mut self, debug: bool, live: &Counter) -> u8 {
        if let Some(status) = self.latched_status {
            // A latched status is returned before any latched count, so a
            // read-back that asked for both is unpacked in that order.
            if !debug {
                self.latched_status = None;
            }
            return status;
        }
        let value = self.latched_count.unwrap_or_else(|| live.element());
        match self.access {
            1 => {
                if !debug {
                    self.latched_count = None;
                }
                value as u8
            }
            2 => {
                if !debug {
                    self.latched_count = None;
                }
                (value >> 8) as u8
            }
            _ => {
                if self.read_high {
                    if !debug {
                        self.read_high = false;
                        self.latched_count = None;
                    }
                    (value >> 8) as u8
                } else {
                    if !debug {
                        self.read_high = true;
                    }
                    value as u8
                }
            }
        }
    }

    /// Write one byte through this counter's port, made `delta` clocks past
    /// this chip's own tick.
    ///
    /// `delta` is where a count written by a processor ahead of the chip
    /// really starts ([`Counter::load_delay`]); it is zero for every write on
    /// a board whose processor has its crystal to itself, which catch-up has
    /// already brought the chip to.
    fn write(&mut self, value: u8, delta: u64) {
        let complete = match self.access {
            1 => Some(u16::from(value)),
            2 => Some(u16::from(value) << 8),
            _ => {
                if self.write_high {
                    self.write_high = false;
                    Some(u16::from_le_bytes([self.write_low, value]))
                } else {
                    self.write_low = value;
                    self.write_high = true;
                    if self.mode == 0 {
                        // Mode 0 only: writing the first byte disables counting
                        // and takes OUT low immediately, with no clock pulse.
                        self.output = false;
                        self.loaded = false;
                        self.armed = false;
                        self.pending_load = false;
                        self.load_delay = 0;
                    }
                    None
                }
            }
        };
        let Some(reload) = complete else {
            return;
        };
        self.reload = reload;
        self.null_count = true;
        match self.mode {
            // Software triggered: the write itself starts the count, on the
            // next clock pulse. In mode 0 that also takes OUT low again, which
            // is how a one-shot is re-armed without rewriting the control word.
            0 => {
                self.output = false;
                self.pending_load = true;
                self.load_delay = delta;
            }
            4 => {
                self.pending_load = true;
                self.load_delay = delta;
            }
            // The periodic modes, first count after a control word: it starts
            // the counter on the next clock pulse, like the software-triggered
            // modes above.
            2 | 3 if !self.loaded => {
                self.pending_load = true;
                self.load_delay = delta;
            }
            // Everything else waits. A count written to a mode-2 or mode-3
            // counter that is already running does not disturb the current
            // period — the reload at the end of it picks the new value up,
            // which is why reprogramming the PC's timer produces no short tick.
            // Modes 1 and 5 wait for a gate edge instead.
            _ => {}
        }
    }
}

/// Decode a packed-BCD count.
///
/// Nibbles above nine are not legal input and the data sheet does not define
/// them; each is taken at face value, which is cheap and stays in range once
/// the caller folds the result into the modulus.
fn bcd_to_bin(value: u16) -> u32 {
    let mut out = 0;
    let mut place = 1;
    for shift in [0, 4, 8, 12] {
        out += u32::from((value >> shift) & 0xf) * place;
        place *= 10;
    }
    out
}

/// Encode a count of `0..10000` as packed BCD.
fn bin_to_bcd(value: u32) -> u16 {
    let mut out = 0u16;
    let mut v = value % 10_000;
    for shift in [0, 4, 8, 12] {
        out |= ((v % 10) as u16) << shift;
        v /= 10;
    }
    out
}

// ---------------------------------------------------------------------------
// The chip
// ---------------------------------------------------------------------------

/// Everything the guest can see or change.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
struct State {
    counters: [Counter; COUNTERS],
    /// The tick, in the chip's own clock domain, that it has been advanced to.
    tick: u64,
}

impl State {
    /// Clocks until the soonest event on any counter.
    fn next_event(&self) -> Option<u64> {
        self.counters.iter().filter_map(Counter::next_event).min()
    }

    /// Advance every counter by `ticks`, which must not pass an event.
    fn step(&mut self, ticks: u64) {
        for counter in &mut self.counters {
            counter.advance(ticks);
        }
        self.tick += ticks;
    }

    /// The three output levels, for driving once the lock is released.
    fn levels(&self) -> [bool; COUNTERS] {
        [
            self.counters[0].output,
            self.counters[1].output,
            self.counters[2].output,
        ]
    }

    /// Apply a write to the control port, made `delta` clocks past this chip's
    /// own tick.
    ///
    /// Only the two commands that *sample* the chip — the counter-latch and
    /// the read-back — look at `delta`: they freeze what the counter shows at
    /// the instant they are written, which is the writer's. A control word that
    /// programs a counter changes when the chip next does something, so it
    /// lands at the chip's own tick, as every write always has.
    fn control(&mut self, word: u8, delta: u64) {
        let select = (word >> 6) as usize;
        if select == COUNTERS {
            self.read_back(word, delta);
            return;
        }
        let counter = &mut self.counters[select];
        if (word >> 4) & 3 == 0 {
            let live = counter.at(delta);
            counter.latch_count(&live);
        } else {
            counter.program(word);
        }
    }

    /// Apply the 8254's read-back command.
    ///
    /// Bits 1-3 select counters 0-2. Bit 5 clear latches their counts and bit 4
    /// clear latches their status bytes — both are active low, which catches
    /// every reader out once.
    fn read_back(&mut self, word: u8, delta: u64) {
        let want_count = word & 0x20 == 0;
        let want_status = word & 0x10 == 0;
        for (i, counter) in self.counters.iter_mut().enumerate() {
            if word & (2 << i) == 0 {
                continue;
            }
            let live = counter.at(delta);
            if want_status {
                counter.latch_status(&live);
            }
            if want_count {
                counter.latch_count(&live);
            }
        }
    }
}

/// The register block, as something an address space can dispatch to.
struct Registers {
    state: Mutex<State>,
    /// The three output pins, at [`LockRank::LEAF`] so a line can be driven
    /// with nothing else held.
    outs: Mutex<[Option<WireSource>; COUNTERS]>,
    /// The catch-up handle the read and write paths sync through (§4.2).
    lazy: Mutex<Option<LazyHandle>>,
    /// [`State::tick`], published on every change: the scheduler asks
    /// [`Device::current_tick`] with its slot held at [`LockRank::LEAF`], so
    /// that call may not take a lock.
    tick: AtomicU64,
    /// The absolute tick of the next event, or [`u64::MAX`] for none. Same
    /// no-lock rule.
    next_event: AtomicU64,
}

impl fmt::Debug for Registers {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Registers");
        s.field("tick", &self.tick.load(Ordering::Relaxed));
        match self.state.try_lock() {
            Some(state) => s.field("counters", &state.counters).finish(),
            None => s.field("counters", &"<in use>").finish(),
        }
    }
}

impl Registers {
    /// Republish what the lock-free lazy surface reads.
    ///
    /// Called from inside every critical section that can move the chip or
    /// change what its next event is.
    fn publish(&self, state: &State) {
        self.tick.store(state.tick, Ordering::Relaxed);
        let at = match state.next_event() {
            Some(d) => state.tick.saturating_add(d),
            None => u64::MAX,
        };
        self.next_event.store(at, Ordering::Relaxed);
    }

    /// Drive the output pins. Never called with the state lock held.
    fn drive(&self, levels: [bool; COUNTERS]) {
        let sources = self.outs.lock().clone();
        for (source, level) in sources.iter().zip(levels) {
            if let Some(source) = source {
                source.set(Level::from_bool(level));
            }
        }
    }

    /// Advance to `target` of the chip's own clock domain, delivering every
    /// output edge on the way.
    ///
    /// One iteration per edge rather than one jump to the target: a catch-up
    /// spanning several counter-0 periods has to raise IRQ0 once per period,
    /// and settling on the final level would swallow all but the last. The
    /// scheduler bounds a quantum by [`Device::next_event_tick`], so in a
    /// running machine the loop turns once.
    fn advance_to(&self, target: u64) {
        loop {
            let (reached, levels) = {
                let mut state = self.state.lock();
                if target <= state.tick {
                    return;
                }
                let span = target - state.tick;
                // At least one tick, so catch-up always makes progress: a step
                // of zero would spin here forever.
                let step = state.next_event().unwrap_or(span).clamp(1, span);
                state.step(step);
                self.publish(&state);
                (state.tick >= target, state.levels())
            };
            self.drive(levels);
            if reached {
                return;
            }
        }
    }

    /// Catch the chip up before an access is dispatched to it (§4.2).
    ///
    /// A debug access advances nothing (`ROADMAP.md` §15, invariant 5).
    fn sync(&self, attrs: MemAttrs) {
        let handle = self.lazy.lock().clone();
        let Some(handle) = handle else {
            return;
        };
        let kind = if attrs.debug {
            AccessKind::Debug
        } else {
            AccessKind::Guest
        };
        // A refusal means catch-up for this chip is already running further up
        // the stack. The access still has to be answered, and answering it from
        // where the chip stands is the only defined thing to do.
        let _ = handle.sync(kind);
    }

    /// Where the processor making this access stands in this chip's domain,
    /// or zero where there is no such answer — a debug access, or no handle.
    ///
    /// A counter read, and the latch and read-back commands that freeze one,
    /// are answered at `max(own tick, this)` ([`Counter::at`]). On a board
    /// whose processors share a crystal neither is given a live view, so
    /// catch-up stops where the round began, and a guest latching counter 0 in
    /// a loop read the same count twice and then a jump of up to 1 193 — the
    /// millisecond a round lasts, at 105/88 MHz. A read at the reader's own
    /// position moves nothing: no count, no output, no IRQ 0. Taken before the
    /// state lock, and holding none, because it takes leaf locks of its own.
    fn reader_tick(&self, attrs: MemAttrs) -> u64 {
        if attrs.debug {
            return 0;
        }
        let handle = self.lazy.lock().clone();
        handle.map_or(0, |h| h.reader_tick(attrs.requester.0))
    }

    /// Where the processor writing a count stands in this chip's domain, when
    /// catch-up could not put the chip there — see `LazyHandle::writer_tick`
    /// and [`Counter::load_delay`] — or `None` when the write lands at the
    /// chip's own tick. Same locking rule as [`Registers::reader_tick`].
    fn writer_tick(&self, attrs: MemAttrs) -> Option<u64> {
        let handle = self.lazy.lock().clone();
        handle?.writer_tick(attrs.requester.0)
    }

    /// Drive one counter's gate, catching the chip up first so the edge lands
    /// on the tick it happened on.
    fn set_gate(&self, counter: usize, level: bool) {
        self.sync(MemAttrs::DEFAULT);
        let levels = {
            let mut state = self.state.lock();
            state.counters[counter].set_gate(level);
            self.publish(&state);
            state.levels()
        };
        self.drive(levels);
    }
}

impl MemOps for Registers {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        let [byte] = dst else {
            return Err(BusError::BadAccess);
        };
        if !attrs.debug {
            self.sync(attrs);
        }
        let index = (offset & 3) as usize;
        if index == COUNTERS {
            *byte = OPEN_BUS;
            return Ok(());
        }
        let reader = self.reader_tick(attrs);
        // A read latches at most; no output can move, so nothing is driven.
        let mut state = self.state.lock();
        let delta = reader.saturating_sub(state.tick);
        let counter = &mut state.counters[index];
        let live = counter.at(delta);
        *byte = counter.read(attrs.debug, &live);
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        let [value] = src else {
            return Err(BusError::BadAccess);
        };
        if attrs.debug {
            // A debug write to the control port would take a counter's output
            // low and change when the guest is next interrupted. There is no
            // harmless version of it (`ROADMAP.md` §15, invariant 5).
            return Err(BusError::BadAccess);
        }
        self.sync(attrs);
        let index = (offset & 3) as usize;
        // The control port has commands that sample the chip, at the
        // writer's position as a read is; a data port write may start a
        // count, which starts where the writer stands.
        let (reader, writer) = if index == COUNTERS {
            (self.reader_tick(attrs), None)
        } else {
            (0, self.writer_tick(attrs))
        };
        let levels = {
            let mut state = self.state.lock();
            if index == COUNTERS {
                let delta = reader.saturating_sub(state.tick);
                state.control(*value, delta);
            } else {
                let delta = writer.map_or(0, |at| at.saturating_sub(state.tick));
                state.counters[index].write(*value, delta);
            }
            self.publish(&state);
            state.levels()
        };
        self.drive(levels);
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        // An 8-bit part on an 8-bit bus. A word access to the register file is
        // not a thing that happens, and accepting one would invent an order for
        // two writes whose order is the entire protocol.
        AccessConstraints::word(Width::U8, Endian::Little)
    }
}

/// Counter 2's gate input, as something a wire can drive.
///
/// Keeps a [`FanIn`] and wire-ORs its sources, because a wire hands each sink
/// the level of the driver that changed rather than the resolved level of the
/// net (§4.3).
#[derive(Debug)]
pub struct GatePin {
    regs: Arc<Registers>,
    counter: usize,
    inputs: FanIn,
}

impl WireSink for GatePin {
    fn set_level(&self, src: WireId, _line: u32, level: Level) {
        self.inputs.set(src, level);
        self.regs
            .set_gate(self.counter, self.inputs.resolve(Resolve::Or).is_high());
    }
}

/// An Intel 8254 programmable interval timer.
#[derive(Debug)]
pub struct Pit8254 {
    regs: Arc<Registers>,
    region: RegionRef,
    /// The sinks handed out by [`Device::sink`], kept alive here — a net holds
    /// only a weak reference to a sink, so the device owns the strong one.
    pins: Mutex<Vec<Arc<GatePin>>>,
}

impl Pit8254 {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if a property this
    /// class does not know was given.
    pub fn new(props: &Props) -> Result<Pit8254> {
        props.reader().finish()?;
        Ok(Pit8254::default_device())
    }

    /// One with no properties set.
    #[must_use]
    pub fn default_device() -> Pit8254 {
        let regs = Arc::new(Registers {
            state: Mutex::with_rank(LockRank::DEVICE, State::default()),
            outs: Mutex::with_rank(LockRank::LEAF, [None, None, None]),
            lazy: Mutex::with_rank(LockRank::LEAF, None),
            tick: AtomicU64::new(0),
            next_event: AtomicU64::new(u64::MAX),
        });
        let region: RegionRef = Arc::new(Region::io(
            CLASS_NAME,
            REGISTER_WINDOW_LEN,
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        Pit8254 {
            regs,
            region,
            pins: Mutex::with_rank(LockRank::LEAF, Vec::new()),
        }
    }

    /// The level counter `counter`'s OUT pin is driving.
    ///
    /// The board's system-control port reports counter 2's output in bit 5 of
    /// port `0x61` — how the BIOS times a delay loop without an interrupt and
    /// how a program watches the speaker's own waveform — but it does so from
    /// the `out2` wire, not from here: a level that reaches a sibling over a
    /// pin has one owner and one path. This is the direct question, for a test
    /// or a monitor that has the chip rather than the net.
    ///
    /// **The chip is caught up first**, so the answer is the level at this
    /// instant rather than at the last quantum boundary — which also means this
    /// is not a debug accessor: it advances time, and nothing on a
    /// [`MemAttrs::debug`] path may call it.
    ///
    /// Out-of-range counter numbers read low.
    #[must_use]
    pub fn out(&self, counter: usize) -> bool {
        if counter >= COUNTERS {
            return false;
        }
        self.regs.sync(MemAttrs::DEFAULT);
        self.regs.state.lock().counters[counter].output
    }

    /// Advance to `tick` of the chip's own clock domain.
    ///
    /// What [`Device::advance_to`] does; a test that is not running a scheduler
    /// calls it directly.
    pub fn advance_to(&self, tick: u64) {
        self.regs.advance_to(tick);
    }

    /// The tick the chip has been advanced to.
    #[must_use]
    pub fn tick(&self) -> u64 {
        self.regs.tick.load(Ordering::Relaxed)
    }
}

/// The `pc.pit` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "Intel 8254 programmable interval timer",
    properties: &[],
    construct: |props| Ok(Box::new(Pit8254::new(props)?)),
};

impl Device for Pit8254 {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // Nothing outward: a `map` statement places the region and the wire
        // graph brings the pins.
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        // Both kinds. There is no battery behind a PIT, and a counter that
        // survived a reset would keep interrupting a kernel that had not
        // programmed it.
        //
        // Every GATE level survives, though, because it is not the chip's to
        // invent: the 8254 has no RESET pin at all (data sheet — the part has
        // CLK, GATE, OUT, D0-7, /RD, /WR, A0-A1 and /CS and nothing else), and
        // what a board reset does to GATE2 arrives through whatever drives it.
        // On an AT that is port 0x61 bit 0, which resets to zero and re-drives
        // low — an unchanged level, so the wire delivers nothing, so a chip
        // that had helped itself to the power-on default here would be left
        // believing its gate was high while the board held it low. That
        // disagreement is guest-visible (counter 2 counts when it must not) and
        // it is what a snapshot then faithfully records.
        //
        // The tick survives too, and for the reason `pc.apic`'s `reset` gives about
        // the same counter: it is not architectural state at all but this
        // device's cursor in its own clock domain, and the domain does not go
        // back to zero because a chip on it was reset. A reset that zeroed it
        // would leave the two disagreeing by however long the machine had been
        // running — a warm reset from a guest is exactly that case — and the
        // next catch-up would then advance this part by all of it at once.
        let levels = {
            let mut state = self.regs.state.lock();
            let gates = state.counters.each_ref().map(|c| c.gate);
            let tick = state.tick;
            *state = State::default();
            state.tick = tick;
            for (counter, gate) in state.counters.iter_mut().zip(gates) {
                counter.gate = gate;
            }
            self.regs.publish(&state);
            state.levels()
        };
        self.regs.drive(levels);
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        let index = out_pin(port).ok_or_else(|| unknown_pin(port))?;
        self.regs.outs.lock()[index] = Some(source);
        Ok(())
    }

    fn announce(&self, port: &str) {
        let Some(index) = out_pin(port) else {
            return;
        };
        // Mode 0 idles OUT low and every other mode idles it high, so this is
        // not a pin that can be left to a fresh net's default.
        let level = self.regs.state.lock().counters[index].output;
        let source = self.regs.outs.lock()[index].clone();
        if let Some(source) = source {
            source.set(Level::from_bool(level));
        }
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        // Counters 0 and 1 have their gates tied high on an AT, so only
        // counter 2's is a pin. Adding the other two is a line each the day a
        // board needs them.
        if port != "gate2" {
            return None;
        }
        let pin = Arc::new(GatePin {
            regs: Arc::clone(&self.regs),
            counter: 2,
            inputs: FanIn::new(sources),
        });
        // A gate that is now driven is no longer the pulled-up input
        // `Counter::default` assumes. A fresh [`FanIn`] holds every source low,
        // and a driver that idles low announces a level the wire already has —
        // which `Wire::set` does not deliver, because it is not a change. So
        // nothing would ever tell this counter its gate had stopped being high,
        // and it would count through a low GATE2 for as long as the board ran.
        //
        // Adopted rather than delivered: there is no edge here. The pin was at
        // this level from power-on and the counter is only now being told which
        // pin it has, so an edge's side effects (a mode 1 trigger, a mode 2
        // reload) would be inventions of the wiring order.
        {
            let level = pin.inputs.resolve(Resolve::Or).is_high();
            let mut state = self.regs.state.lock();
            state.counters[pin.counter].gate = level;
        }
        self.pins.lock().push(Arc::clone(&pin));
        Some(SinkPin { sink: pin, line: 2 })
    }

    fn is_lazy(&self) -> bool {
        true
    }

    fn current_tick(&self) -> u64 {
        self.regs.tick.load(Ordering::Relaxed)
    }

    fn advance_to(&self, tick: u64) {
        self.regs.advance_to(tick);
    }

    fn next_event_tick(&self) -> Option<u64> {
        match self.regs.next_event.load(Ordering::Relaxed) {
            u64::MAX => None,
            at => Some(at),
        }
    }

    /// Also asks for this chip's domain in every processor's read view: a
    /// counter's value is a pure function of the clock between two writes —
    /// see `Registers::reader_tick`.
    fn attach_lazy(&self, handle: LazyHandle) {
        handle.read_at_readers();
        *self.regs.lazy.lock() = Some(handle);
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let state = self.regs.state.lock();
        w.write_seq_len(COUNTERS as u64)?;
        for c in &state.counters {
            w.write_u16(c.reload)?;
            w.write_u32(c.count)?;
            w.write_u8(c.mode)?;
            w.write_u8(c.access)?;
            for flag in [
                c.bcd,
                c.output,
                c.gate,
                c.loaded,
                c.null_count,
                c.pending_load,
                c.armed,
            ] {
                w.write_bool(flag)?;
            }
            match c.latched_count {
                None => w.write_bool(false)?,
                Some(v) => {
                    w.write_bool(true)?;
                    w.write_u16(v)?;
                }
            }
            match c.latched_status {
                None => w.write_bool(false)?,
                Some(v) => {
                    w.write_bool(true)?;
                    w.write_u8(v)?;
                }
            }
            // The byte toggles are as architectural as the counts: a snapshot
            // taken between the two halves of a low-then-high write has to come
            // back expecting the same half.
            w.write_bool(c.read_high)?;
            w.write_bool(c.write_high)?;
            w.write_u8(c.write_low)?;
        }
        // The chip's own position in its domain. The scheduler restores the
        // domain; without this the two would disagree and the chip would stand
        // still until the domain caught up with it.
        w.write_u64(state.tick)?;
        // A delayed load, only while one is pending: between two rounds of a
        // board whose chip is on a crystal of its own there never is one, and
        // the bytes are exactly what they always were.
        if state.counters.iter().any(|c| c.load_delay != 0) {
            for c in &state.counters {
                w.write_u64(c.load_delay)?;
            }
        }
        // The wire handles are the machine's wiring, not the chip's state.
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let count = r.read_seq_len(12)? as usize;
        if count != COUNTERS {
            return Err(Error::State(format!(
                "snapshot has {count} counter(s) of 8254 state, this chip has {COUNTERS}"
            )));
        }
        let mut state = State::default();
        for c in &mut state.counters {
            c.reload = r.read_u16()?;
            c.count = r.read_u32()?;
            c.mode = r.read_u8()?;
            c.access = r.read_u8()?;
            c.bcd = r.read_bool()?;
            c.output = r.read_bool()?;
            c.gate = r.read_bool()?;
            c.loaded = r.read_bool()?;
            c.null_count = r.read_bool()?;
            c.pending_load = r.read_bool()?;
            c.armed = r.read_bool()?;
            c.latched_count = if r.read_bool()? {
                Some(r.read_u16()?)
            } else {
                None
            };
            c.latched_status = if r.read_bool()? {
                Some(r.read_u8()?)
            } else {
                None
            };
            c.read_high = r.read_bool()?;
            c.write_high = r.read_bool()?;
            c.write_low = r.read_u8()?;
            if c.mode > 5 || c.access == 0 || c.access > 3 {
                return Err(Error::State(format!(
                    "snapshot has an 8254 counter in mode {} with access mode {}",
                    c.mode, c.access
                )));
            }
            if c.count > c.modulus() {
                return Err(Error::State(format!(
                    "snapshot has an 8254 counting element of {} past its modulus",
                    c.count
                )));
            }
        }
        state.tick = r.read_u64()?;
        if r.remaining() > 0 {
            for c in &mut state.counters {
                c.load_delay = r.read_u64()?;
                if c.load_delay != 0 && !c.pending_load {
                    return Err(Error::State(
                        "snapshot has an 8254 load delay with no load pending".to_string(),
                    ));
                }
            }
        }
        let levels = {
            let mut live = self.regs.state.lock();
            *live = state;
            self.regs.publish(&live);
            live.levels()
        };
        self.regs.drive(levels);
        Ok(())
    }
}

impl Instance for Pit8254 {}

/// Which counter's output pin `port` names.
fn out_pin(port: &str) -> Option<usize> {
    match port {
        "out0" => Some(0),
        "out1" => Some(1),
        "out2" => Some(2),
        _ => None,
    }
}

/// The error for a pin this chip does not drive.
fn unknown_pin(port: &str) -> Error {
    Error::Config {
        at: port.to_string(),
        message: format!("an 8254 drives `out0`, `out1` and `out2`; `{port}` is none of them"),
    }
}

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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Pit8254::new(props)?)))
}

/// What the validator should know about `pc.pit`.
#[must_use]
pub fn schema() -> ClassSchema {
    use crate::machine::validate::PortDir;
    ClassSchema::new(CLASS_NAME)
        .region("")
        .region("regs")
        .port("out0", PortDir::Out)
        .port("out1", PortDir::Out)
        .port("out2", PortDir::Out)
        .port("gate2", PortDir::In)
}

#[cfg(test)]
mod tests;
