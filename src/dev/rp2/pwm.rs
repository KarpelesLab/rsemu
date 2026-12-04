//! The RP2350 PWM block (`PWM`, datasheet §12.5).
//!
//! Twelve slices, each a 16-bit counter behind an 8.4 fractional divider with
//! two compare outputs. All twelve register sets exist on an RP2350A; only
//! slices 0–7 reach its pins, and §12.5.2 recommends the other four as
//! repeating timers, which is the use this model serves completely.
//!
//! | Offset | Register | |
//! | --- | --- | --- |
//! | `0x14 × n + 0x00` | `CHn_CSR` | `EN`, `PH_CORRECT`, `A_INV`, `B_INV`, `DIVMODE`, `PH_RET`/`PH_ADV` (self-clearing) |
//! | `… + 0x04` | `CHn_DIV` | `INT` (8 bits, 0 means 256) and `FRAC` (4 bits). Resets to 1.0 |
//! | `… + 0x08` | `CHn_CTR` | the counter, readable and writable while it runs |
//! | `… + 0x0c` | `CHn_CC` | compare values, `B` in the high half |
//! | `… + 0x10` | `CHn_TOP` | the wrap value. Resets to `0xffff` |
//! | `0xf0` | `EN` | an alias of every slice's `CSR.EN`, to start several in step |
//! | `0xf4` | `INTR` | one raw wrap flag per slice; write one to clear |
//! | `0xf8`… | `IRQ0_INTE`, `IRQ0_INTF`, `IRQ0_INTS` | the first interrupt output |
//! | `0x104`… | `IRQ1_INTE`, `IRQ1_INTF`, `IRQ1_INTS` | the second |
//!
//! # Time
//!
//! **One tick of this device's clock domain is one cycle of `clk_sys`.**
//!
//! ```text
//! object pwm "rp.pwm" { clock = clk_sys }
//! map mem 0x400a8000 size 0x4000 = pwm
//! wire pwm.irq0 -> cpu0.irq8        # PWM_IRQ_WRAP_0
//! wire pwm.irq1 -> cpu0.irq9        # PWM_IRQ_WRAP_1
//! ```
//!
//! The divider is a phase accumulator in sixteenths of a cycle: every cycle
//! adds 16, and each time the sum reaches `16 × INT + FRAC` the counter is
//! enabled for that cycle and the divisor is subtracted. That is the
//! first-order delta-sigma §12.5.2.4 names — a divisor of 2.5 spaces its
//! enables 3, 2, 3, 2 cycles apart — and it makes the long-run rate exact.
//!
//! Free-running (`PH_CORRECT` clear), the counter goes `0 … TOP` and wraps:
//! `TOP + 1` counts a period. Phase-correct, it goes `0 … TOP`, dwells a
//! count, comes back `TOP … 0` and dwells a count, which is the
//! `2 × (TOP + 1)` of §12.5.2.6's period formula; the wrap is "the 0 to 0
//! count transition" of §12.5.2.3. A wrap sets the slice's `INTR` flag and
//! is when the latched copies of `TOP` and `CC` take the values last written
//! (double buffering, §12.5.2.3).
//!
//! The device is lazily advanced, and **nothing is scheduled per count or
//! per output edge**. A register access catches every running slice up by
//! arithmetic. A slice's next wrap is published as an event only while it
//! could change an output: its bit is set in one of the `INTE` registers and
//! clear in `INTR`. So a slice whose interrupt is enabled raises it on the
//! exact cycle of its wrap, and a slice that only drives a pin costs nothing
//! between accesses however fast it runs.
//!
//! ## Where a processor stands
//!
//! On a board whose crystal two processors share, neither is given a live
//! view of a lazily advanced device (`Scheduler::arm_live_cursors`), so this
//! block stands where the round began while the processor reading or writing
//! it may be most of a millisecond further on. Two accesses are placed at
//! the processor's own position instead, without moving the block
//! (`LazyHandle::reader_tick`, `writer_tick`): a read of `CTR` returns the
//! count as of the instruction that read it, and a write that starts or
//! stops a slice — `CSR.EN`, `DIVMODE`, the global `EN` — starts or stops it
//! at the instruction that wrote it, so a period measured against the system
//! timer is the period programmed. Every other write lands where the block
//! stands.
//!
//! # Outputs
//!
//! * `irq0`, `irq1` — `IRQn_INTS != 0`, where `INTS = (INTR | INTF) & INTE`
//!   (NVIC 8 and 9).
//! * `dreq0`…`dreq11` — `DREQ_PWM_WRAP0`…`11` (§12.6.4.1, requests 32–43):
//!   a pulse, high and low again in one instant, at every wrap of the
//!   slice, whether or not its interrupt is enabled. A DMA controller counts
//!   the pulses ([`dma`](super::dma), "The DREQ seam"). A wrap is an event
//!   only while a channel of the controller named by `dma` waits on that
//!   slice's request ([`PulseDemand`]), so a fast slice nobody paces a
//!   channel by costs what it always did; and a catch-up across several
//!   wraps delivers that many pulses (the request counter saturates at 63).
//!   Without `dma` every slice pulses, at whatever catch-up crosses its
//!   wraps.
//!
//! # Pins
//!
//! `io` names the `rp.io-bank0` whose pins the slices are on, through pin
//! function 4 (datasheet Table 677 and Table 1183: slice `(GPIO / 2) % 8`,
//! channel A on the even pin and B on the odd one; slices 8–11 are on
//! GPIO 32–47, which an RP2350A does not have).
//!
//! **Outputs.** A channel is high while the counter is below its latched
//! compare value, inverted by `A_INV`/`B_INV`, whether or not the slice is
//! enabled — a stopped slice holds the level it stopped at. The block is a
//! [`PinWave`]: it does not schedule its edges, it answers the bank's
//! question "what is on these pins at tick *t*, and when does that next
//! change" by arithmetic. So a PWM output toggles up to 75 million times a
//! second and costs nothing until something looks: a read of `GPIO_IN` gets
//! the level of the instant it was made, and only a pin somebody *observes*
//! — a wire on it (a jumper to another pin, a board's LED), an enabled GPIO
//! interrupt, a PIO state machine that samples it — is given an event per
//! edge, on the exact clk_sys cycle (see [`pins`](super::pins),
//! "Waveforms"). Measured on the catalog board in a release build, with the
//! output jumpered to a second slice's B pin that counts it: about 3.5 µs of
//! host time an observed edge, so a 10 kHz output costs 70 host milliseconds
//! a guest second and a 1 MHz one seven seconds.
//!
//! **The B input** (§12.5.2.5). In any `DIVMODE` but free-running the B pin
//! is an input — its output enable is off and `CC_B` is ignored — and the
//! slice sees the OR of every pin that selects it with its input buffer
//! enabled. Level-sensitive (`DIVMODE` 1), the divider runs while the input
//! is high; edge-sensitive (2, 3), each rising or falling edge is one enable
//! into the divider, so "at maximum division the counter only advances once
//! per 256 edges". An edge reaches the slice [`B_SYNC_CYCLES`] clk_sys
//! cycles after the tick the bank delivered it at — which for an observed
//! waveform is its own cycle — through the input's two-flipflop
//! synchroniser, so a gated slice starts and stops counting two cycles after
//! its pin moves: pico-examples' `measure_duty_cycle` over a jumper measures
//! the duty programmed.
//!
//! Without `io` no pin exists: the outputs can still be asked for
//! ([`Pwm::output`], [`Pwm::compare`], [`Pwm::period_sixteenths`],
//! [`Pwm::wraps`]) and a gated slice never counts.
//!
//! # Not modelled, and assumptions
//!
//! * The edge detector's one-cycle minimum on the B input. Every level on
//!   a pin here moves on a clk_sys cycle, so a high or low period is at
//!   least one cycle and each is seen; an asynchronous input that could
//!   be shorter does not exist on the board.
//! * An edge on the B pin that no waveform event carried — the SIO moving
//!   it — lands where the bank stands, which with two cores on one crystal
//!   is the start of the scheduling round.
//! * While a slice is disabled its latched `TOP` and `CC` follow the
//!   registers, so the first period after `pwm_init` + `pwm_set_enabled` has
//!   the programmed length. The datasheet says only that the latches update
//!   at the wrap.
//! * `PH_ADV` inserts its count, and `PH_RET` deletes the next one, in the
//!   write itself, and both read back zero; hardware takes until "the next
//!   available gap" or pulse. `PH_ADV` does nothing at a divisor of 1, as
//!   §12.5.2.8 says.
//! * A counter written, or caught by a lowered `TOP`, above the latched
//!   `TOP` counts on to `0xffff`, through zero and up to `TOP` before it
//!   wraps: the wrap is an equality with `TOP`.
//! * The divider's phase is kept across `EN` being cleared and set.
//!
//! # The `RESETS` line
//!
//! `reset` is the input for `RESETS.RESET.PWM` (bit 16;
//! [`resetin`]). Its rising edge stops all twelve slices and
//! puts every `CSR`, `DIV`, `CTR`, `CC` and `TOP`, `EN`, `INTR` and both
//! `IRQn_INTE`/`INTF` back to their reset values, the latched `TOP`/`CC` and
//! the dividers' phase with them, and drops both interrupts; a held block
//! reads zero and drops writes.
//!
//! Sources: the RP2350 datasheet §12.5; pico-sdk `hardware/regs/pwm.h` and
//! `hardware_pwm` (BSD-3-Clause). No emulator source of any licence was
//! consulted.

use alloc::boxed::Box;
use alloc::format;
use alloc::string::{String, ToString};
use alloc::sync::{Arc, Weak};
use alloc::vec;
use alloc::vec::Vec;
use core::fmt;

use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::{LazyHandle, LazyLink};
use crate::core::space::{MemAttrs, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU64, LockRank, Mutex, Ordering};
use crate::core::wire::{Level, WireId, WireSource};
use crate::dev::rp2::alias::{Aliased, AliasOp, BLOCK_BYTES, RegBlock};
use crate::dev::rp2::dma::{PULSE_DEMAND, PulseDemand, PulseWaker};
use crate::dev::rp2::pins::{FUNCSEL_PWM, PIN_BANK, PinBank, PinClient, PinFunction, PinWave};
use crate::dev::rp2::resetin::{self, ResetInput, Resettable};
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
use crate::machine::{BindCtx, Instance};

const CLASS_NAME: &str = "rp.pwm";
/// 2: the chunk begins with whether the block is held in reset
/// ([`ResetInput::save`](super::resetin::ResetInput::save)).
/// 3: each slice carries the level of its B input.
const STATE_VERSION: u32 = 3;

/// How many slices an RP2350 has.
pub const SLICES: usize = 12;

/// The interrupt outputs (`PWM_IRQ_WRAP_0`, `PWM_IRQ_WRAP_1`).
pub const IRQ_PINS: [&str; 2] = ["irq0", "irq1"];

/// The DMA request outputs, one per slice (`DREQ_PWM_WRAP0`…`11`).
pub const DREQ_PINS: [&str; SLICES] = [
    "dreq0", "dreq1", "dreq2", "dreq3", "dreq4", "dreq5", "dreq6", "dreq7", "dreq8", "dreq9",
    "dreq10", "dreq11",
];

/// The request number of slice 0's `DREQ_PWM_WRAP0` (§12.6.4.1): where a
/// DMA controller's [`PulseDemand`] has the slices' bits.
const DREQ_BASE: u32 = 32;

/// The most pulses one catch-up delivers on a request: a DMA channel's
/// request counter saturates at 63 (§12.6.4.2), so more change nothing.
const MAX_PULSES: u64 = 63;

const SLICE_BYTES: u64 = 0x14;
const SLICES_END: u64 = SLICE_BYTES * SLICES as u64;
const CSR: u64 = 0x00;
const DIV: u64 = 0x04;
const CTR: u64 = 0x08;
const CC: u64 = 0x0c;
const TOP: u64 = 0x10;

const EN: u64 = 0xf0;
const INTR: u64 = 0xf4;
const IRQ0_INTE: u64 = 0xf8;
const IRQ0_INTF: u64 = 0xfc;
const IRQ0_INTS: u64 = 0x100;
const IRQ1_INTE: u64 = 0x104;
const IRQ1_INTF: u64 = 0x108;
const IRQ1_INTS: u64 = 0x10c;

const CSR_EN: u32 = 1 << 0;
const CSR_PH_CORRECT: u32 = 1 << 1;
const CSR_A_INV: u32 = 1 << 2;
const CSR_B_INV: u32 = 1 << 3;
const CSR_DIVMODE: u32 = 3 << 4;
const CSR_PH_RET: u32 = 1 << 6;
const CSR_PH_ADV: u32 = 1 << 7;
/// The plain read/write fields of `CSR`.
const CSR_RW: u32 = 0x3f;

const DIV_MASK: u32 = 0xfff;
const DIV_RESET: u32 = 0x010;
const SLICE_MASK: u32 = (1 << SLICES) - 1;

/// "No event": no wrap anybody is waiting for.
const NO_EVENT: u64 = u64::MAX;

/// The pins function 4 puts channel A (`b` false) or B of `slice` on, one
/// bit per GPIO: [`pins::table::pwm`](super::pins::table::pwm), as a
/// constant.
const fn pwm_pins(slice: usize, b: bool) -> u64 {
    let base = if slice < 8 {
        (1u64 << (2 * slice)) | (1u64 << (2 * slice + 16))
    } else {
        (1u64 << (32 + 2 * (slice - 8))) | (1u64 << (40 + 2 * (slice - 8)))
    };
    if b { base << 1 } else { base }
}

/// Every B pin: the ones a slice can take its input from.
const B_PINS: u64 = 0xaaaa_aaaa_aaaa;

/// clk_sys cycles from a level reaching a B pin to the slice acting on it:
/// the two-flipflop synchroniser every GPIO input into a clk_sys block has
/// (the datasheet gives the pair for PIO, §11.5.6.3, and for the SIO,
/// `SYSCFG.PROC_IN_SYNC_BYPASS`; §12.5.2.5 gives the consequence for the
/// PWM, that a high or low period must be longer than a clk_sys cycle).
pub const B_SYNC_CYCLES: u64 = 2;

/// One of a slice's two compare channels.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Channel {
    /// The A output: `CC` bits 15:0, `CSR.A_INV`.
    A,
    /// The B output: `CC` bits 31:16, `CSR.B_INV`.
    B,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Slice {
    csr: u32,
    div: u32,
    ctr: u16,
    /// Phase-correct only: the counter is on its way down.
    down: bool,
    cc: u32,
    top: u16,
    /// The copies the counter is compared with (§12.5.2.3).
    cc_latched: u32,
    top_latched: u16,
    /// The divider's phase, in sixteenths of a cycle. Below the divisor;
    /// negative while a `PH_RET` is owed, or for a slice enabled by a writer
    /// that stood ahead of the block, until the block gets there.
    acc: i64,
    /// How many times the counter has wrapped since reset.
    wraps: u64,
    /// The B input: the OR of the pins that select it, as last delivered.
    /// A pin's level rather than a register, so a block reset leaves it.
    gate: bool,
}

impl Slice {
    const RESET: Slice = Slice {
        csr: 0,
        div: DIV_RESET,
        ctr: 0,
        down: false,
        cc: 0,
        top: 0xffff,
        cc_latched: 0,
        top_latched: 0xffff,
        acc: 0,
        wraps: 0,
        gate: false,
    };

    fn enabled(&self) -> bool {
        self.csr & CSR_EN != 0
    }

    fn divmode(&self) -> u32 {
        (self.csr & CSR_DIVMODE) >> 4
    }

    /// Whether the divider runs off clk_sys: enabled, and free-running or
    /// level-sensitive with the B input high. The edge-sensitive modes are
    /// clocked by the pin instead ([`Slice::event`]).
    fn counting(&self) -> bool {
        self.enabled()
            && match self.divmode() {
                0 => true,
                1 => self.gate,
                _ => false,
            }
    }

    /// One enable into the divider from an edge of the B input, in the
    /// edge-sensitive modes. Returns whether the counter wrapped.
    fn event(&mut self) -> bool {
        let divisor = self.divisor();
        let total = self.acc + 16;
        self.acc = total.rem_euclid(divisor);
        match total.div_euclid(divisor) {
            pulses if pulses > 0 => self.count(pulses as u64),
            _ => false,
        }
    }

    /// The latched compare value of channel A or B.
    fn compare(&self, b: bool) -> u16 {
        if b {
            (self.cc_latched >> 16) as u16
        } else {
            self.cc_latched as u16
        }
    }

    /// The level channel A or B drives: high while the counter is below the
    /// compare value, through `A_INV`/`B_INV`.
    fn level(&self, b: bool) -> bool {
        let inv = self.csr & if b { CSR_B_INV } else { CSR_A_INV } != 0;
        (self.ctr < self.compare(b)) != inv
    }

    /// Counts until the counter next crosses `cc` within this period.
    fn crossing(&self, cc: u16) -> Option<u64> {
        let (ctr, top) = (self.ctr, self.top_latched);
        if !self.phase_correct() || !self.down {
            if ctr < cc {
                // Up to `cc`, if it is reached before the turn.
                (cc <= top).then(|| u64::from(cc - ctr))
            } else if self.phase_correct() && cc != 0 {
                // To TOP, the dwell, and down to `cc - 1`.
                Some(u64::from(top - ctr) + 1 + u64::from(top - (cc - 1)))
            } else {
                None
            }
        } else if ctr >= cc && cc != 0 {
            Some(u64::from(ctr - (cc - 1)))
        } else {
            None
        }
    }

    /// Counts until the comparison with `cc` next changes its answer, or a
    /// point at which to ask again; `None` if it never will as programmed.
    fn counts_to_edge(&self, cc: u16) -> Option<u64> {
        let wrap = self.counts_to_wrap();
        let top = self.top_latched;
        if self.cc != self.cc_latched || self.top != top || self.ctr > top {
            // The wrap changes what is being compared: look again there.
            return Some(self.crossing(cc).map_or(wrap, |c| c.min(wrap)));
        }
        if let Some(counts) = self.crossing(cc) {
            return Some(counts);
        }
        if cc == 0 || cc > top {
            // Always low, or always high.
            None
        } else if self.phase_correct() {
            // High through the wrap and up to `cc` again.
            Some(wrap + u64::from(cc))
        } else {
            Some(wrap)
        }
    }

    fn phase_correct(&self) -> bool {
        self.csr & CSR_PH_CORRECT != 0
    }

    /// The divisor in sixteenths: `INT.FRAC`, with an `INT` of zero as 256.
    fn divisor(&self) -> i64 {
        match (self.div >> 4) & 0xff {
            0 => 256 * 16,
            int => i64::from(int * 16 + (self.div & 0xf)),
        }
    }

    /// Counts in a whole period of the latched `TOP`.
    fn period(&self) -> u64 {
        (u64::from(self.top_latched) + 1) * if self.phase_correct() { 2 } else { 1 }
    }

    /// Counts from here to the next wrap, never zero.
    fn counts_to_wrap(&self) -> u64 {
        let top = self.top_latched;
        if !self.phase_correct() {
            u64::from(top.wrapping_sub(self.ctr)) + 1
        } else if self.down {
            u64::from(self.ctr) + 1
        } else {
            u64::from(top.wrapping_sub(self.ctr)) + 1 + u64::from(top) + 1
        }
    }

    /// Count `m` times, `m` being short of the next wrap.
    fn step(&mut self, m: u64) {
        if !self.phase_correct() {
            self.ctr = self.ctr.wrapping_add(m as u16);
        } else if self.down {
            self.ctr -= m as u16;
        } else {
            let up = u64::from(self.top_latched.wrapping_sub(self.ctr));
            if m <= up {
                self.ctr = self.ctr.wrapping_add(m as u16);
            } else {
                // Reached TOP, dwelt there one count, and turned.
                self.down = true;
                self.ctr = self.top_latched - (m - up - 1) as u16;
            }
        }
    }

    /// The counter wraps: back to zero, counting up, with the latches
    /// refreshed.
    fn wrap(&mut self) {
        self.ctr = 0;
        self.down = false;
        self.top_latched = self.top;
        self.cc_latched = self.cc;
    }

    /// Count `pulses` times. Returns whether the counter wrapped.
    fn count(&mut self, pulses: u64) -> bool {
        let first = self.counts_to_wrap();
        if pulses < first {
            self.step(pulses);
            return false;
        }
        self.wrap();
        let rest = pulses - first;
        // Every later wrap latches the same values.
        let period = self.period();
        self.wraps += 1 + rest / period;
        self.step(rest % period);
        true
    }

    /// Let `cycles` of `clk_sys` pass. Returns whether the counter wrapped.
    fn advance(&mut self, cycles: u64) -> bool {
        if !self.counting() {
            return false;
        }
        let divisor = self.divisor();
        let total = self.acc + 16 * cycles as i64;
        self.acc = total.rem_euclid(divisor);
        match total.div_euclid(divisor) {
            pulses if pulses > 0 => self.count(pulses as u64),
            _ => false,
        }
    }

    /// Cycles from here to the next wrap, never zero.
    fn cycles_to_wrap(&self) -> u64 {
        let need = self.counts_to_wrap() as i64 * self.divisor() - self.acc;
        (need as u64).div_ceil(16)
    }

    /// Follow the registers while disabled: see the module docs.
    fn follow(&mut self) {
        if !self.enabled() {
            self.top_latched = self.top;
            self.cc_latched = self.cc;
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    slice: [Slice; SLICES],
    intr: u32,
    inte: [u32; 2],
    intf: [u32; 2],
    /// The tick of its own domain this device has been advanced to.
    tick: u64,
}

impl State {
    const RESET: State = State {
        slice: [Slice::RESET; SLICES],
        intr: 0,
        inte: [0; 2],
        intf: [0; 2],
        tick: 0,
    };

    fn ints(&self, n: usize) -> u32 {
        (self.intr | self.intf[n]) & self.inte[n]
    }

    fn en(&self) -> u32 {
        (0..SLICES).fold(0, |bits, n| bits | (u32::from(self.slice[n].enabled()) << n))
    }

    /// The pins a slice's output is moving on by itself.
    fn live(&self) -> u64 {
        let mut live = 0u64;
        for (n, slice) in self.slice.iter().enumerate() {
            if slice.counting() {
                live |= pwm_pins(n, false);
                if slice.divmode() == 0 {
                    live |= pwm_pins(n, true);
                }
            }
        }
        live
    }

    /// What the slices put on `pins` at `tick` — the output level and the
    /// output enable, a bit per pin — and the tick at which the first of
    /// those in `watched` next changes.
    fn levels(&self, tick: u64, pins: u64, watched: u64) -> (u64, u64, Option<u64>) {
        let ahead = tick.saturating_sub(self.tick);
        let at = tick.max(self.tick);
        let (mut out, mut oe, mut next) = (0u64, 0u64, NO_EVENT);
        for (n, slice) in self.slice.iter().enumerate() {
            let a = pwm_pins(n, false) & pins;
            let mut b = pwm_pins(n, true) & pins;
            if a | b == 0 {
                continue;
            }
            let mut slice = *slice;
            slice.advance(ahead);
            if slice.divmode() != 0 {
                // B is an input: nothing is driven on it.
                b = 0;
            }
            oe |= a | b;
            if slice.level(false) {
                out |= a;
            }
            if slice.level(true) {
                out |= b;
            }
            if !slice.counting() {
                continue;
            }
            for (channel, mask) in [(false, a), (true, b)] {
                if mask & watched == 0 {
                    continue;
                }
                if let Some(counts) = slice.counts_to_edge(slice.compare(channel)) {
                    let need = counts as i64 * slice.divisor() - slice.acc;
                    next = next.min(at.saturating_add((need.max(1) as u64).div_ceil(16)));
                }
            }
        }
        (out, oe, (next != NO_EVENT).then_some(next))
    }

    /// The next wrap that would raise a line, or pulse a request a DMA
    /// channel is waiting on (`paced`, a bit per slice).
    fn next_event(&self, paced: u32) -> u64 {
        let watched = ((self.inte[0] | self.inte[1]) & !self.intr) | paced;
        let mut next = NO_EVENT;
        for (n, slice) in self.slice.iter().enumerate() {
            if watched & (1 << n) != 0 && slice.counting() {
                next = next.min(self.tick.saturating_add(slice.cycles_to_wrap()));
            }
        }
        next
    }
}

struct Registers {
    state: Mutex<State>,
    irqs: Mutex<[Option<WireSource>; 2]>,
    /// The per-slice DMA requests, at `WIRE` rank so they nest under
    /// anything.
    dreqs: Mutex<[Option<WireSource>; SLICES]>,
    /// The DMA controller's demand for them, once bound (`dma`).
    demand: Mutex<Option<Arc<PulseDemand>>>,
    /// The lock-free half of the lazy contract.
    tick: AtomicU64,
    next_event: AtomicU64,
    lazy: LazyLink,
    /// The `RESETS` line.
    reset: ResetInput,
    /// The pins, once a board has said which bank they are in.
    io: Mutex<Option<Io>>,
    /// The pins last reported as carrying a moving output
    /// ([`PinBank::set_live`]).
    live: AtomicU64,
}

/// The bank the slices' pins are in, and pin function 4 on it.
#[derive(Debug, Clone)]
struct Io {
    bank: Arc<PinBank>,
    function: Arc<PinFunction>,
}

impl fmt::Debug for Registers {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Registers");
        match self.state.try_lock() {
            Some(state) => s.field("state", &*state),
            None => s.field("state", &"<locked>"),
        };
        s.finish()
    }
}

impl Registers {
    fn republish(&self, state: &State) {
        self.tick.store(state.tick, Ordering::Relaxed);
        self.next_event
            .store(state.next_event(self.paced()), Ordering::Relaxed);
    }

    /// The slices whose wrap a DMA channel is waiting on, a bit each: the
    /// ones whose wraps have to be events. With no controller bound, none —
    /// the requests still pulse, at whatever catch-up crosses a wrap.
    fn paced(&self) -> u32 {
        self.demand
            .lock()
            .as_ref()
            .map_or(0, |d| (d.mask() >> DREQ_BASE) as u32 & SLICE_MASK)
    }

    /// Pulse each slice's request once per wrap it made since `before`
    /// (each slice's [`Slice::wraps`]), for the slices a channel waits on —
    /// or all of them, with no controller bound to say. Called with **no
    /// lock held**.
    fn pulse(&self, before: &[u64; SLICES]) {
        let wired = self.dreqs.lock().clone();
        if wired.iter().all(Option::is_none) {
            return;
        }
        let paced = match self.demand.lock().as_ref() {
            Some(d) => (d.mask() >> DREQ_BASE) as u32 & SLICE_MASK,
            None => SLICE_MASK,
        };
        if paced == 0 {
            return;
        }
        let after = self.state.lock().slice.map(|s| s.wraps);
        for (n, line) in wired.iter().enumerate() {
            let Some(line) = line else { continue };
            if paced & (1 << n) == 0 {
                continue;
            }
            for _ in 0..after[n].saturating_sub(before[n]).min(MAX_PULSES) {
                line.set(Level::High);
                line.set(Level::Low);
            }
        }
    }

    /// Each slice's wrap count, for [`Registers::pulse`] to compare with.
    fn wraps(&self) -> [u64; SLICES] {
        self.state.lock().slice.map(|s| s.wraps)
    }

    fn next_event_tick(&self) -> Option<u64> {
        match self.next_event.load(Ordering::Relaxed) {
            NO_EVENT => None,
            at => Some(at),
        }
    }

    /// Drive both outputs. Called with **no lock held**.
    fn refresh_irq(&self) {
        let ints = {
            let state = self.state.lock();
            [state.ints(0), state.ints(1)]
        };
        let irqs = self.irqs.lock().clone();
        for (irq, ints) in irqs.iter().zip(ints) {
            if let Some(irq) = irq {
                irq.set(Level::from_bool(ints != 0));
            }
        }
    }

    fn advance_to(&self, tick: u64) {
        if self.live.load(Ordering::Acquire) != 0 && tick > self.tick.load(Ordering::Relaxed) {
            // Once the slices have moved on they cannot say what an output
            // nobody observes did before: the bank latches its edges first.
            self.settle_pins(tick);
        }
        let (fired, before) = {
            let mut state = self.state.lock();
            if tick <= state.tick {
                return;
            }
            let elapsed = tick - state.tick;
            let intr = state.intr;
            let before = state.slice.map(|s| s.wraps);
            let mut wrapped = false;
            for n in 0..SLICES {
                if state.slice[n].advance(elapsed) {
                    state.intr |= 1 << n;
                    wrapped = true;
                }
            }
            state.tick = tick;
            self.republish(&state);
            (state.intr != intr, wrapped.then_some(before))
        };
        if fired {
            self.refresh_irq();
        }
        if let Some(before) = before {
            self.pulse(&before);
        }
    }

    /// Have the bank latch the edges the outputs on pins nobody observes
    /// make up to `tick` ([`PinBank::settle_lazy`]), if there are any.
    /// Called with **no lock held**.
    fn settle_pins(&self, tick: u64) {
        let live = self.live.load(Ordering::Acquire);
        if let Some(io) = self.io()
            && io.bank.lazy_pins() & live != 0
        {
            io.bank.settle_lazy(tick);
        }
    }

    fn sync(&self, attrs: MemAttrs) {
        if !attrs.debug {
            self.lazy.sync(self.tick.load(Ordering::Relaxed));
        }
    }

    fn io(&self) -> Option<Io> {
        self.io.lock().clone()
    }

    /// The outputs on the pins in `affected` may have changed, or their
    /// future has: put the levels of those nobody observes on the mux as
    /// they are now, and have the bank ask again about the ones somebody
    /// does. Called with **no lock held**.
    fn kick(&self, affected: u64) {
        let Some(io) = self.io() else {
            return;
        };
        let watched = io.function.watched();
        let quiet = io.function.selected() & !watched & affected;
        let (live, out, oe) = {
            let state = self.state.lock();
            let (out, oe, _) = state.levels(state.tick, quiet, 0);
            (state.live(), out, oe)
        };
        if self.live.swap(live, Ordering::AcqRel) != live {
            io.bank.set_live(&io.function, u64::MAX, live);
        }
        io.bank.drive_function(&io.function, quiet, out, oe);
        if watched & affected != 0 {
            io.bank.wave_changed();
        }
    }

    /// Take the B inputs from the pins: the OR, per slice, of the pins that
    /// select function 4 with their input enabled. Called with **no lock
    /// held**.
    fn regate(&self) {
        let Some(io) = self.io() else {
            return;
        };
        let high = io.bank.inputs_now() & io.function.listening();
        // An edge happens where the bank that delivered it stands, and the
        // slice sees it once it is through the input's synchroniser: up to
        // then the slice counts as the old level had it.
        self.lazy.sync_marked(self.tick.load(Ordering::Relaxed));
        let moved = {
            let state = self.state.lock();
            (0..SLICES).any(|n| state.slice[n].gate != (high & pwm_pins(n, true) != 0))
        };
        if !moved {
            // A mux change that left every input where it was.
            return;
        }
        self.advance_to(io.bank.tick().saturating_add(B_SYNC_CYCLES));
        let before = self.wraps();
        let (moved, fired) = {
            let mut state = self.state.lock();
            let intr = state.intr;
            // The pins of the slices whose outputs this changes.
            let mut moved = 0u64;
            for n in 0..SLICES {
                let gate = high & pwm_pins(n, true) != 0;
                let slice = &mut state.slice[n];
                if slice.gate == gate {
                    continue;
                }
                slice.gate = gate;
                // A free-running slice drives its B pin and takes nothing
                // from it; a gated one starts or stops; an edge-counting
                // one moves only on the edge it counts.
                let counted = match slice.divmode() {
                    0 => continue,
                    1 => false,
                    2 => gate,
                    _ => !gate,
                };
                if counted || slice.divmode() == 1 {
                    moved |= pwm_pins(n, false);
                }
                if counted && slice.enabled() && slice.event() {
                    state.intr |= 1 << n;
                }
            }
            self.republish(&state);
            (moved, state.intr != intr)
        };
        if fired {
            self.refresh_irq();
            self.pulse(&before);
        }
        if moved != 0 {
            self.kick(moved);
        }
    }

    fn settle(&self) {
        self.lazy.settle(self.next_event_tick());
    }

    /// `reader` is where the processor making the read stands in this
    /// block's domain (zero for nobody): `CTR` is read there.
    fn read_register(&self, offset: u64, reader: u64) -> u32 {
        let state = self.state.lock();
        if offset < SLICES_END {
            let slice = &state.slice[(offset / SLICE_BYTES) as usize];
            return match offset % SLICE_BYTES {
                CSR => slice.csr,
                DIV => slice.div,
                CTR => {
                    // A copy counted on to the reader; the block stays put.
                    let mut ahead = *slice;
                    ahead.advance(reader.saturating_sub(state.tick));
                    u32::from(ahead.ctr)
                }
                CC => slice.cc,
                TOP => u32::from(slice.top),
                _ => 0,
            };
        }
        match offset {
            EN => state.en(),
            INTR => state.intr,
            IRQ0_INTE => state.inte[0],
            IRQ0_INTF => state.intf[0],
            IRQ0_INTS => state.ints(0),
            IRQ1_INTE => state.inte[1],
            IRQ1_INTF => state.intf[1],
            IRQ1_INTS => state.ints(1),
            _ => 0,
        }
    }

    fn write_slice(state: &mut State, n: usize, reg: u64, wdata: u32, op: AliasOp) {
        let slice = &mut state.slice[n];
        match reg {
            CSR => {
                slice.csr = op.apply(slice.csr, wdata) & CSR_RW;
                if !slice.phase_correct() {
                    slice.down = false;
                }
                // Self-clearing strobes: the written ones themselves.
                let strobes = if op == AliasOp::Clear { 0 } else { wdata };
                if slice.counting() {
                    if strobes & CSR_PH_ADV != 0 && slice.divisor() > 16 && slice.count(1) {
                        state.intr |= 1 << n;
                    }
                    let slice = &mut state.slice[n];
                    if strobes & CSR_PH_RET != 0 {
                        slice.acc -= slice.divisor();
                    }
                }
            }
            DIV => {
                slice.div = op.apply(slice.div, wdata) & DIV_MASK;
                slice.acc = slice.acc.min(slice.divisor() - 1);
            }
            CTR => slice.ctr = op.apply(u32::from(slice.ctr), wdata) as u16,
            CC => slice.cc = op.apply(slice.cc, wdata),
            TOP => slice.top = op.apply(u32::from(slice.top), wdata) as u16,
            _ => {}
        }
        state.slice[n].follow();
    }

    /// `here` is where the write happens in this block's domain: its own
    /// tick, or further on for a writer that stands ahead of it.
    fn write_register(&self, offset: u64, wdata: u32, op: AliasOp, here: u64) {
        let mut state = self.state.lock();
        let ahead = here.saturating_sub(state.tick);
        let before = *state;
        Self::apply(&mut state, offset, wdata, op);
        if ahead != 0 {
            let counting = |s: &State, n: usize| s.slice[n].counting();
            // A slice the write stops counted on to the writer's cycle
            // first: redo the write from there.
            let stopped: u32 = (0..SLICES)
                .filter(|&n| counting(&before, n) && !counting(&state, n))
                .fold(0, |bits, n| bits | (1 << n));
            if stopped != 0 {
                *state = before;
                for n in 0..SLICES {
                    if stopped & (1 << n) != 0 && state.slice[n].advance(ahead) {
                        state.intr |= 1 << n;
                    }
                }
                Self::apply(&mut state, offset, wdata, op);
            }
            // A slice the write starts begins at the writer's cycle: the
            // divider owes the cycles between here and there.
            for n in 0..SLICES {
                if !counting(&before, n) && counting(&state, n) {
                    state.slice[n].acc -= 16 * ahead as i64;
                }
            }
        }
        self.republish(&state);
    }

    fn apply(state: &mut State, offset: u64, wdata: u32, op: AliasOp) {
        if offset < SLICES_END {
            let n = (offset / SLICE_BYTES) as usize;
            Self::write_slice(state, n, offset % SLICE_BYTES, wdata, op);
        } else {
            match offset {
                EN => {
                    let en = op.apply(state.en(), wdata);
                    for (n, slice) in state.slice.iter_mut().enumerate() {
                        slice.csr = (slice.csr & !CSR_EN) | ((en >> n) & 1);
                        slice.follow();
                    }
                }
                // Write-one-to-clear: the written ones themselves.
                INTR => state.intr &= !(wdata & SLICE_MASK),
                IRQ0_INTE => state.inte[0] = op.apply(state.inte[0], wdata) & SLICE_MASK,
                IRQ0_INTF => state.intf[0] = op.apply(state.intf[0], wdata) & SLICE_MASK,
                IRQ1_INTE => state.inte[1] = op.apply(state.inte[1], wdata) & SLICE_MASK,
                IRQ1_INTF => state.intf[1] = op.apply(state.intf[1], wdata) & SLICE_MASK,
                _ => {}
            }
        }
    }
}

impl Registers {
    /// Every register back to its reset value, for a machine reset or the
    /// `RESETS` line. Called with no lock held.
    fn reset_registers(&self) {
        // The cursor is this device's place in its domain, not chip state.
        {
            let mut state = self.state.lock();
            let tick = state.tick;
            let gates = state.slice.map(|s| s.gate);
            *state = State::RESET;
            state.tick = tick;
            // The B inputs are the pins', not the block's.
            for (slice, gate) in state.slice.iter_mut().zip(gates) {
                slice.gate = gate;
            }
            self.republish(&state);
        }
        self.refresh_irq();
        self.kick(u64::MAX);
    }
}

impl PulseWaker for Registers {
    fn demand_rose(&self) {
        // A channel has started waiting on a slice's wrap: the next one is
        // an event now. Where the block stands is unchanged.
        {
            let state = self.state.lock();
            self.republish(&state);
        }
        if let Some(handle) = self.lazy.handle() {
            handle.event_moved();
        }
    }
}

impl PinWave for Registers {
    fn wave(&self, tick: u64, pins: u64) -> Option<u64> {
        let io = self.io()?;
        let pins = pins & io.function.selected();
        if pins == 0 {
            return None;
        }
        let (out, oe, next) = {
            let state = self.state.lock();
            state.levels(tick, pins, io.function.watched())
        };
        io.bank.present(&io.function, pins, out, oe);
        next
    }

    fn wave_any(&self, tick: u64, pins: u64) -> Option<u64> {
        let io = self.io()?;
        let pins = pins & io.function.selected();
        if pins == 0 {
            return None;
        }
        let (out, oe, next) = {
            let state = self.state.lock();
            state.levels(tick, pins, pins)
        };
        io.bank.present(&io.function, pins, out, oe);
        next
    }
}

impl PinClient for Registers {
    fn inputs_changed(&self, _inputs: u64, changed: u64) {
        let Some(io) = self.io() else {
            return;
        };
        if changed & io.function.listening() & B_PINS != 0 {
            self.regate();
        }
    }

    fn before_mux_change(&self) {
        // A pin about to select the function must find the level of this
        // instant there, not the one of the last time anybody asked.
        let Some(io) = self.io() else {
            return;
        };
        let (out, oe) = {
            let state = self.state.lock();
            let (out, oe, _) = state.levels(state.tick, u64::MAX, 0);
            (out, oe)
        };
        io.bank.present(&io.function, u64::MAX, out, oe);
    }

    fn after_mux_change(&self) {
        self.regate();
        self.kick(u64::MAX);
    }
}

impl Resettable for Registers {
    fn reset_input(&self) -> &ResetInput {
        &self.reset
    }

    fn before_reset_change(&self) {
        // Whatever the block was doing up to this instant, it did.
        self.lazy.sync_marked(self.tick.load(Ordering::Relaxed));
    }

    fn line_reset(&self) {
        self.reset_registers();
    }
}

impl RegBlock for Registers {
    fn held_in_reset(&self) -> bool {
        self.reset.held()
    }

    fn read_reg(&self, offset: u64, attrs: MemAttrs) -> core::result::Result<u32, BusError> {
        self.sync(attrs);
        // Before the state lock: it takes leaf locks of its own.
        let reader = match self.lazy.handle() {
            Some(handle) if !attrs.debug => handle.reader_tick(attrs.requester.0),
            _ => 0,
        };
        let value = self.read_register(offset, reader);
        self.settle();
        Ok(value)
    }

    fn write_reg(&self, offset: u64, wdata: u32, op: AliasOp, attrs: MemAttrs) -> MemResult {
        if attrs.debug {
            // A debug write would move a counter or acknowledge a wrap;
            // refused rather than guessed at.
            return Err(BusError::BadAccess);
        }
        self.sync(attrs);
        let writer = self
            .lazy
            .handle()
            .and_then(|handle| handle.writer_tick(attrs.requester.0));
        let tick = self.tick.load(Ordering::Relaxed);
        // `PH_ADV` can carry a counter through its wrap.
        let before = self.wraps();
        self.write_register(offset, wdata, op, writer.map_or(tick, |w| w.max(tick)));
        self.refresh_irq();
        self.pulse(&before);
        // The interrupt registers move no output.
        if offset < SLICES_END {
            let n = (offset / SLICE_BYTES) as usize;
            self.kick(pwm_pins(n, false) | pwm_pins(n, true));
        } else if offset == EN {
            self.kick(u64::MAX);
        }
        self.settle();
        Ok(())
    }
}

/// The RP2350 PWM block.
#[derive(Debug)]
pub struct Pwm {
    regs: Arc<Registers>,
    region: RegionRef,
    /// The `io` property: the object whose pins the slices are on.
    io: Option<String>,
    /// The `dma` property: the controller whose channels the per-slice
    /// requests pace.
    dma: Option<String>,
}

impl Pwm {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if a property was given: this class takes none.
    pub fn new(props: &Props) -> Result<Pwm> {
        let mut r = props.reader();
        let io = r.optional_link("io")?.map(|l| String::from(l.as_str()));
        let dma = r.optional_link("dma")?.map(|l| String::from(l.as_str()));
        r.finish()?;
        Ok(Pwm {
            io,
            dma,
            ..Pwm::default()
        })
    }

    /// Put the slices on `bank`'s pins, through pin function 4. `false` if
    /// they already are on a bank.
    pub fn attach(&self, bank: &Arc<PinBank>) -> bool {
        // Claimed before the leaf lock: the bank's own is a device lock.
        let claimed = Io {
            bank: Arc::clone(bank),
            function: bank.function(FUNCSEL_PWM),
        };
        {
            let mut io = self.regs.io.lock();
            if io.is_some() {
                return false;
            }
            *io = Some(claimed);
        }
        bank.wave_source(Arc::downgrade(&self.regs) as Weak<dyn PinWave>);
        bank.watch(Arc::downgrade(&self.regs) as Weak<dyn PinClient>, B_PINS);
        self.regs.regate();
        self.regs.kick(u64::MAX);
        true
    }

    /// Catch up to now and look at slice `slice`.
    fn with_slice<T>(&self, slice: usize, f: impl FnOnce(&Slice) -> T) -> Option<T> {
        if slice >= SLICES {
            return None;
        }
        self.regs.sync(MemAttrs::DEFAULT);
        let value = f(&self.regs.state.lock().slice[slice]);
        self.regs.settle();
        Some(value)
    }

    /// The level `channel` of `slice` drives this cycle: high while the
    /// counter is below the latched compare value, inverted by `A_INV` /
    /// `B_INV`. `None` for a slice that does not exist.
    #[must_use]
    pub fn output(&self, slice: usize, channel: Channel) -> Option<bool> {
        self.with_slice(slice, |s| {
            let (cc, inv) = match channel {
                Channel::A => (s.cc_latched as u16, s.csr & CSR_A_INV != 0),
                Channel::B => ((s.cc_latched >> 16) as u16, s.csr & CSR_B_INV != 0),
            };
            (s.ctr < cc) != inv
        })
    }

    /// The latched compare value of `channel`: the counts per period it is
    /// high for when free-running, twice that when phase-correct.
    #[must_use]
    pub fn compare(&self, slice: usize, channel: Channel) -> Option<u16> {
        self.with_slice(slice, |s| match channel {
            Channel::A => s.cc_latched as u16,
            Channel::B => (s.cc_latched >> 16) as u16,
        })
    }

    /// The period of `slice` in sixteenths of a `clk_sys` cycle:
    /// `(TOP + 1) × (PH_CORRECT + 1) × (16 × INT + FRAC)`, from the latched
    /// `TOP` (§12.5.2.6).
    #[must_use]
    pub fn period_sixteenths(&self, slice: usize) -> Option<u64> {
        self.with_slice(slice, |s| s.period() * s.divisor() as u64)
    }

    /// How many times `slice` has wrapped since reset.
    #[must_use]
    pub fn wraps(&self, slice: usize) -> Option<u64> {
        self.with_slice(slice, |s| s.wraps)
    }

    /// Pulse the per-slice requests for the channels of the controller
    /// whose [`PulseDemand`] this is, and make each wrap one of them waits
    /// on an event. What [`Instance::bind`] does with `dma`.
    pub fn attach_demand(&self, demand: Arc<PulseDemand>) {
        demand.watch(Arc::downgrade(&self.regs) as Weak<dyn PulseWaker>);
        *self.regs.demand.lock() = Some(demand);
        let state = self.regs.state.lock();
        self.regs.republish(&state);
    }
}

impl Default for Pwm {
    fn default() -> Pwm {
        let regs = Arc::new(Registers {
            state: Mutex::with_rank(LockRank::DEVICE, State::RESET),
            irqs: Mutex::with_rank(LockRank::WIRE, [const { None }; 2]),
            dreqs: Mutex::with_rank(LockRank::WIRE, [const { None }; SLICES]),
            demand: Mutex::with_rank(LockRank::LEAF, None),
            tick: AtomicU64::new(0),
            next_event: AtomicU64::new(NO_EVENT),
            lazy: LazyLink::new(),
            reset: ResetInput::new(),
            io: Mutex::with_rank(LockRank::LEAF, None),
            live: AtomicU64::new(0),
        });
        let region = Arc::new(Region::io(
            "pwm",
            BLOCK_BYTES,
            Arc::new(Aliased(Arc::clone(&regs))),
        ));
        Pwm {
            regs,
            region,
            io: None,
            dma: None,
        }
    }
}

impl Device for Pwm {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        self.regs.reset_registers();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        // First, so that everything `load` derives sees it (`resetin`).
        self.regs.reset.save(w)?;
        let state = *self.regs.state.lock();
        for slice in &state.slice {
            w.write_u32(slice.csr)?;
            w.write_u32(slice.div)?;
            w.write_u16(slice.ctr)?;
            w.write_bool(slice.down)?;
            w.write_u32(slice.cc)?;
            w.write_u16(slice.top)?;
            w.write_u32(slice.cc_latched)?;
            w.write_u16(slice.top_latched)?;
            w.write_u64(slice.acc as u64)?;
            w.write_u64(slice.wraps)?;
            w.write_bool(slice.gate)?;
        }
        w.write_u32(state.intr)?;
        for n in 0..2 {
            w.write_u32(state.inte[n])?;
            w.write_u32(state.intf[n])?;
        }
        w.write_u64(state.tick)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        self.regs.reset.load(r)?;
        let mut state = State::RESET;
        for slice in &mut state.slice {
            slice.csr = r.read_u32()? & CSR_RW;
            slice.div = r.read_u32()? & DIV_MASK;
            slice.ctr = r.read_u16()?;
            slice.down = r.read_bool()?;
            slice.cc = r.read_u32()?;
            slice.top = r.read_u16()?;
            slice.cc_latched = r.read_u32()?;
            slice.top_latched = r.read_u16()?;
            slice.acc = r.read_u64()? as i64;
            slice.wraps = r.read_u64()?;
            slice.gate = r.read_bool()?;
            let divisor = slice.divisor();
            if slice.acc >= divisor {
                return Err(Error::State(format!(
                    "a PWM slice's divider phase {} is outside its divisor {divisor}",
                    slice.acc
                )));
            }
        }
        state.intr = r.read_u32()? & SLICE_MASK;
        for n in 0..2 {
            state.inte[n] = r.read_u32()? & SLICE_MASK;
            state.intf[n] = r.read_u32()? & SLICE_MASK;
        }
        state.tick = r.read_u64()?;
        {
            let mut held = self.regs.state.lock();
            *held = state;
            self.regs.republish(&held);
        }
        self.regs.refresh_irq();
        // Which outputs are moving follows from the registers. What is on
        // the pins does not — a level nobody observes is as of the last look
        // at it — and is the bank's to restore.
        if let Some(io) = self.regs.io() {
            let live = self.regs.state.lock().live();
            self.regs.live.store(live, Ordering::Release);
            io.bank.set_live(&io.function, u64::MAX, live);
        }
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        resetin::sink(&self.regs, port, sources)
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if let Some(n) = DREQ_PINS.iter().position(|p| *p == port) {
            // A pulse is a high and a low in one instant: between pulses
            // the line is low.
            source.set(Level::Low);
            self.regs.dreqs.lock()[n] = Some(source);
            return Ok(());
        }
        let Some(i) = IRQ_PINS.iter().position(|p| *p == port) else {
            return Err(Error::Config {
                at: port.to_string(),
                message: format!(
                    "a PWM block drives {}, and dreq0 to dreq11",
                    IRQ_PINS.join(" and ")
                ),
            });
        };
        self.regs.irqs.lock()[i] = Some(source);
        self.regs.refresh_irq();
        Ok(())
    }

    fn announce(&self, port: &str) {
        if IRQ_PINS.contains(&port) {
            self.regs.refresh_irq();
        } else if let Some(n) = DREQ_PINS.iter().position(|p| *p == port)
            && let Some(line) = self.regs.dreqs.lock()[n].clone()
        {
            line.set(Level::Low);
        }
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
        self.regs.next_event_tick()
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        // So that an access can be placed where its processor stands.
        handle.read_at_readers();
        self.regs.lazy.attach(handle);
    }
}

impl Instance for Pwm {
    /// Resolve `io` to the bank it names.
    ///
    /// # Errors
    ///
    /// If `io` names something that publishes no pin bank.
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        if let Some(path) = &self.io {
            let bank = ctx.export_as::<PinBank>(path, PIN_BANK)?;
            self.attach(&bank);
        }
        if let Some(path) = &self.dma {
            self.attach_demand(ctx.export_as::<PulseDemand>(path, PULSE_DEMAND)?);
        }
        Ok(())
    }
}

/// The `rp.pwm` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "RP2350 PWM: twelve slices counting clk_sys through 8.4 fractional dividers, \
              phase-correct mode, double-buffered TOP/CC, two wrap interrupts, the A/B outputs \
              and the B input on the pins",
    properties: &[
        PropertySpec {
            name: "io",
            kind: ValueKind::Link,
            required: false,
            summary: "the rp.io-bank0 object whose pins the slices are on (default: no pins)",
        },
        PropertySpec {
            name: "dma",
            kind: ValueKind::Link,
            required: false,
            summary: "the rp.dma whose channels the per-slice wrap requests pace: a wrap a \
                      channel waits on is then an event (default: the requests pulse at \
                      whatever catch-up crosses a wrap)",
        },
    ],
    construct: |props| Ok(Box::new(Pwm::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Pwm::new(props)?)))
}

/// What the validator should know about `rp.pwm`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    let mut schema = resetin::port(
        ClassSchema::new(CLASS_NAME)
            .prop(PropSchema::new("io", ValueKind::Link))
            .prop(PropSchema::new("dma", ValueKind::Link))
            .region("")
            .region("regs"),
    );
    for pin in IRQ_PINS.iter().chain(DREQ_PINS.iter()) {
        schema = schema.port(*pin, PortDir::Out);
    }
    vec![schema]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::space::MemOps;
    use crate::dev::rp2::tickin::probe::watch;

    const SET: u64 = 0x2000;
    const CLR: u64 = 0x3000;

    fn read(dev: &Pwm, offset: u64) -> u32 {
        dev.regs.read_reg(offset, MemAttrs::DEFAULT).unwrap()
    }

    fn write(dev: &Pwm, offset: u64, value: u32) {
        Aliased(Arc::clone(&dev.regs))
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    fn run(dev: &Pwm, ticks: u64) {
        let now = Device::current_tick(dev);
        Device::advance_to(dev, now + ticks);
    }

    fn slice(n: u64, reg: u64) -> u64 {
        n * SLICE_BYTES + reg
    }

    /// Counts the rising edges a wire delivers.
    #[derive(Debug, Default)]
    struct Edges(crate::core::sync::AtomicU32);

    impl crate::core::wire::WireSink for Edges {
        fn set_level(&self, _src: WireId, _line: u32, level: Level) {
            if level.is_high() {
                self.0.fetch_add(1, Ordering::Relaxed);
            }
        }
    }

    #[test]
    fn a_wrap_a_dma_channel_waits_on_is_an_event_and_a_pulse() {
        use crate::core::device::Export;
        use crate::core::wire::{Wire, WireIdAllocator, WireSink};
        use crate::dev::rp2::dma::Dma;
        let dev = Pwm::default();
        let dma = Dma::default();
        let Some(Export::Opaque(demand)) = Device::export(&dma, PULSE_DEMAND) else {
            panic!("a DMA controller publishes its demand");
        };
        dev.attach_demand(demand.downcast::<PulseDemand>().unwrap());
        let edges = Arc::new(Edges::default());
        let ids = WireIdAllocator::new();
        let id = ids.alloc();
        let wire = Wire::builder()
            .source(id)
            .sink(Arc::clone(&edges) as Arc<dyn WireSink>, 0)
            .build_shared();
        dev.connect("dreq1", WireSource::new(wire, id)).unwrap();
        // Slice 1 wraps every 100 cycles, and nobody is waiting on it: no
        // event, and its request is quiet.
        write(&dev, slice(1, TOP), 99);
        write(&dev, SET + slice(1, CSR), CSR_EN);
        assert_eq!(Device::next_event_tick(&dev), None);
        run(&dev, 1000);
        assert_eq!(edges.0.load(Ordering::Relaxed), 0);
        // A channel paced by DREQ_PWM_WRAP1 (33) is triggered: the next wrap
        // is an event, and each wrap a pulse.
        let region = dma.region("").unwrap();
        let crate::core::space::RegionKind::Io(regs) = region.kind() else {
            panic!("an I/O region");
        };
        let w = |offset: u64, value: u32| {
            regs.write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
                .unwrap();
        };
        w(0x08, 4);
        w(0x0c, 1 | (33 << 17));
        let now = Device::current_tick(&dev);
        assert_eq!(Device::next_event_tick(&dev), Some(now + 100));
        run(&dev, 100);
        assert_eq!(edges.0.load(Ordering::Relaxed), 1);
        run(&dev, 250);
        assert_eq!(edges.0.load(Ordering::Relaxed), 3, "one a wrap");
    }

    #[test]
    fn the_sdk_sequence_counts_wraps_exactly() {
        let dev = Pwm::default();
        let (_w0, irq0) = watch(&dev, "irq0");
        let (_w1, irq1) = watch(&dev, "irq1");
        // `pwm_set_clkdiv_int_frac4(1, 100, 0)`, `pwm_set_wrap(1, 14999)`,
        // `pwm_set_chan_level(1, A, 7500)`, `pwm_set_irq_enabled(1, true)`.
        write(&dev, slice(1, DIV), 100 << 4);
        write(&dev, slice(1, TOP), 14999);
        write(&dev, slice(1, CC), 7500);
        write(&dev, SET + IRQ0_INTE, 1 << 1);
        assert_eq!(Device::next_event_tick(&dev), None, "not enabled yet");
        write(&dev, SET + slice(1, CSR), CSR_EN);
        assert_eq!(read(&dev, EN), 1 << 1);
        assert_eq!(dev.period_sixteenths(1), Some(15000 * 100 * 16));
        assert_eq!(
            Device::next_event_tick(&dev),
            Some(Device::current_tick(&dev) + 1_500_000)
        );
        run(&dev, 750_000 - 1);
        assert_eq!(read(&dev, slice(1, CTR)), 7499);
        assert_eq!(dev.output(1, Channel::A), Some(true));
        run(&dev, 1);
        assert_eq!(read(&dev, slice(1, CTR)), 7500);
        assert_eq!(dev.output(1, Channel::A), Some(false));
        run(&dev, 750_000 - 1);
        assert!(!irq0.is_high(), "one cycle short");
        run(&dev, 1);
        assert!(irq0.is_high() && !irq1.is_high());
        assert_eq!(read(&dev, slice(1, CTR)), 0);
        assert_eq!(read(&dev, INTR), 1 << 1);
        assert_eq!(read(&dev, IRQ0_INTS), 1 << 1);
        assert_eq!(read(&dev, IRQ1_INTS), 0);
        // Unacknowledged, later wraps are not events but are still counted.
        assert_eq!(Device::next_event_tick(&dev), None);
        run(&dev, 3 * 1_500_000);
        assert_eq!(dev.wraps(1), Some(4));
        // `pwm_clear_irq`: a plain write of the bit.
        write(&dev, INTR, 1 << 1);
        assert!(!irq0.is_high());
        assert_eq!(
            Device::next_event_tick(&dev),
            Some(Device::current_tick(&dev) + 1_500_000)
        );
        // And through the CLR alias, exactly that bit.
        write(&dev, SET + IRQ0_INTF, 0b101);
        run(&dev, 1_500_000);
        assert_eq!(read(&dev, INTR), 1 << 1);
        write(&dev, CLR + INTR, 1 << 1);
        assert_eq!(read(&dev, INTR), 0);
        assert!(!irq0.is_high(), "the forced bits are not enabled");
    }

    #[test]
    fn a_fractional_divider_is_a_delta_sigma() {
        let dev = Pwm::default();
        // 2.5: enables 3, 2, 3, 2 … cycles apart.
        write(&dev, slice(0, DIV), (2 << 4) | 8);
        write(&dev, slice(0, CSR), CSR_EN);
        let mut seen = Vec::new();
        for _ in 0..10 {
            run(&dev, 1);
            seen.push(read(&dev, slice(0, CTR)));
        }
        assert_eq!(seen, [0, 0, 1, 1, 2, 2, 2, 3, 3, 4]);
        // An INT of zero is 256.
        write(&dev, slice(2, DIV), 0);
        write(&dev, slice(2, CSR), CSR_EN);
        run(&dev, 255);
        assert_eq!(read(&dev, slice(2, CTR)), 0);
        run(&dev, 1);
        assert_eq!(read(&dev, slice(2, CTR)), 1);
    }

    #[test]
    fn phase_correct_counts_up_dwells_and_comes_back() {
        let dev = Pwm::default();
        let (_w, irq1) = watch(&dev, "irq1");
        write(&dev, slice(3, TOP), 3);
        write(&dev, slice(3, CC), 2 << 16);
        write(&dev, IRQ1_INTE, 1 << 3);
        write(&dev, slice(3, CSR), CSR_EN | CSR_PH_CORRECT | CSR_B_INV);
        assert_eq!(dev.period_sixteenths(3), Some(8 * 16));
        let mut seen = Vec::new();
        for _ in 0..9 {
            run(&dev, 1);
            seen.push(read(&dev, slice(3, CTR)));
        }
        assert_eq!(seen, [1, 2, 3, 3, 2, 1, 0, 0, 1]);
        assert!(irq1.is_high(), "the 0 to 0 transition");
        assert_eq!(dev.wraps(3), Some(1));
        // B is inverted: low below the compare value.
        assert_eq!(dev.output(3, Channel::B), Some(false));
        assert_eq!(dev.compare(3, Channel::B), Some(2));
        assert_eq!(dev.output(12, Channel::A), None);
    }

    #[test]
    fn top_and_cc_are_latched_at_the_wrap() {
        let dev = Pwm::default();
        write(&dev, slice(0, TOP), 9);
        write(&dev, slice(0, CSR), CSR_EN);
        run(&dev, 5);
        // Written mid-period: the counter still runs to the old TOP.
        write(&dev, slice(0, TOP), 3);
        write(&dev, slice(0, CC), 2);
        assert_eq!(read(&dev, slice(0, TOP)), 3);
        assert_eq!(dev.compare(0, Channel::A), Some(0));
        run(&dev, 4);
        assert_eq!(read(&dev, slice(0, CTR)), 9);
        run(&dev, 1);
        assert_eq!(read(&dev, slice(0, CTR)), 0);
        assert_eq!(dev.compare(0, Channel::A), Some(2));
        run(&dev, 4);
        assert_eq!(read(&dev, slice(0, CTR)), 0, "and now to the new one");
        assert_eq!(dev.wraps(0), Some(2));
        // A counter written above TOP goes the long way round.
        write(&dev, slice(0, CTR), 0xfffe);
        run(&dev, 2);
        assert_eq!(read(&dev, slice(0, CTR)), 0);
        assert_eq!(dev.wraps(0), Some(2));
        run(&dev, 4);
        assert_eq!(dev.wraps(0), Some(3));
    }

    #[test]
    fn the_global_enable_starts_slices_in_step_and_phase_can_be_nudged() {
        let dev = Pwm::default();
        write(&dev, slice(4, DIV), 4 << 4);
        write(&dev, slice(5, DIV), 4 << 4);
        write(&dev, SET + EN, 0b11 << 4);
        assert_eq!(read(&dev, slice(4, CSR)) & CSR_EN, 1);
        run(&dev, 40);
        assert_eq!(read(&dev, slice(4, CTR)), 10);
        assert_eq!(read(&dev, slice(5, CTR)), 10);
        write(&dev, SET + slice(4, CSR), CSR_PH_ADV);
        write(&dev, SET + slice(5, CSR), CSR_PH_RET);
        assert_eq!(read(&dev, slice(4, CSR)) & (CSR_PH_ADV | CSR_PH_RET), 0);
        assert_eq!(read(&dev, slice(4, CTR)), 11);
        run(&dev, 4);
        assert_eq!(read(&dev, slice(4, CTR)), 12);
        assert_eq!(read(&dev, slice(5, CTR)), 10, "one enable was deleted");
        run(&dev, 4);
        assert_eq!(read(&dev, slice(5, CTR)), 11);
        // The gated modes have no pin to open them.
        write(&dev, slice(4, CSR), CSR_EN | (1 << 4));
        assert_eq!(read(&dev, slice(4, CTR)), 13);
        run(&dev, 100);
        assert_eq!(read(&dev, slice(4, CTR)), 13);
        write(&dev, CLR + EN, 0b11 << 4);
        assert_eq!(read(&dev, EN), 0);
    }

    #[test]
    fn a_debug_access_advances_nothing_and_a_debug_write_is_refused() {
        let dev = Pwm::default();
        write(&dev, slice(0, CSR), CSR_EN);
        run(&dev, 7);
        assert_eq!(dev.regs.read_reg(slice(0, CTR), MemAttrs::DEBUG).unwrap(), 7);
        assert!(
            dev.regs
                .write_reg(INTR, 1, AliasOp::Write, MemAttrs::DEBUG)
                .is_err()
        );
        assert_eq!(read(&dev, 0x110), 0, "a hole");
    }

    use crate::dev::rp2::io_bank0;
    use crate::dev::rp2::pins::IoBank;
    use crate::dev::rp2::pins::testkit::{A, mux, probe};

    fn on_pins() -> (Pwm, IoBank) {
        let io = io_bank0::with_pins(30);
        let dev = Pwm::default();
        assert!(dev.attach(io.bank()));
        assert!(!dev.attach(io.bank()), "once");
        (dev, io)
    }

    /// Slice 5 — GP10 is its A, GP11 its B — with a period of 100 counts,
    /// A high for 25 of them and B for 75.
    fn quarter(dev: &Pwm, csr: u32) {
        write(dev, slice(5, TOP), 99);
        write(dev, slice(5, CC), (75 << 16) | 25);
        write(dev, slice(5, CSR), csr);
    }

    #[test]
    fn an_unobserved_output_is_the_level_of_the_instant_it_is_read() {
        let (dev, io) = on_pins();
        let bank = io.bank();
        quarter(&dev, 0);
        mux(bank, 10, FUNCSEL_PWM);
        mux(bank, 11, FUNCSEL_PWM);
        let pins = |io: &IoBank| (io.bank().inputs(A) >> 10) & 3;
        // Stopped at zero, below both compare values.
        assert_eq!(pins(&io), 0b11);
        write(&dev, SET + slice(5, CSR), CSR_EN);
        for (ticks, level) in [(24, 0b11), (1, 0b10), (49, 0b10), (1, 0b00), (25, 0b11)] {
            run(&dev, ticks);
            assert_eq!(pins(&io), level, "at {}", Device::current_tick(&dev));
        }
        // Nothing was scheduled for it: nobody is watching the pins.
        assert_eq!(Device::next_event_tick(&io), None);
        // Inverted, and a stopped slice holds where it stopped.
        write(&dev, SET + slice(5, CSR), CSR_A_INV);
        assert_eq!(pins(&io), 0b10);
        run(&dev, 30);
        write(&dev, CLR + slice(5, CSR), CSR_EN);
        run(&dev, 500);
        assert_eq!(read(&dev, slice(5, CTR)), 30);
        assert_eq!(pins(&io), 0b11, "A inverted and past its compare; B below its");
        // Only a pin that selects the function shows it.
        mux(bank, 10, 5);
        assert_eq!(pins(&io), 0b10);
    }

    #[test]
    fn an_observed_output_gets_each_edge_on_its_own_cycle() {
        let (dev, io) = on_pins();
        let bank = io.bank();
        mux(bank, 10, FUNCSEL_PWM);
        let pin = probe(&io, "gpio10");
        quarter(&dev, CSR_EN);
        assert!(pin.high());
        // Free-running at a divisor of 1: down at 25, up at the wrap.
        for edge in [25u64, 100, 125, 200] {
            assert_eq!(Device::next_event_tick(&io), Some(edge));
            Device::advance_to(&io, edge - 1);
            let before = pin.high();
            Device::advance_to(&io, edge);
            assert_ne!(pin.high(), before, "an edge at {edge}");
        }
        assert!(pin.high());
        // A divisor of 2.5: 25 counts are 62.5 cycles, so the edge is on
        // the 63rd.
        write(&dev, slice(5, CSR), 0);
        write(&dev, slice(5, CTR), 0);
        write(&dev, slice(5, DIV), (2 << 4) | 8);
        Device::advance_to(&dev, 200);
        write(&dev, slice(5, CSR), CSR_EN);
        assert_eq!(Device::next_event_tick(&io), Some(263));
        // Phase-correct: down at 25 on the way up, up again at 24 on the way
        // down, which is 150 counts later.
        write(&dev, slice(5, CSR), 0);
        write(&dev, slice(5, CTR), 0);
        write(&dev, slice(5, DIV), 1 << 4);
        write(&dev, slice(5, CSR), CSR_EN | CSR_PH_CORRECT);
        let start = Device::current_tick(&io).max(Device::current_tick(&dev));
        assert!(pin.high());
        for (edge, level) in [(25, false), (175, true), (225, false), (375, true)] {
            assert_eq!(Device::next_event_tick(&io), Some(start + edge));
            Device::advance_to(&io, start + edge);
            assert_eq!(pin.high(), level, "at {edge}");
        }
        // A compare value of zero never rises: no event is owed.
        write(&dev, slice(5, CSR), 0);
        write(&dev, slice(5, CC), 0);
        write(&dev, slice(5, CSR), CSR_EN);
        assert!(!pin.high());
        assert_eq!(Device::next_event_tick(&io), None);
    }

    #[test]
    fn intr_latches_every_edge_of_an_output_nobody_observes() {
        // GP8–15's raw interrupt word; GP10 is its third nibble.
        const INTR1: u64 = 0x234;
        const FELL: u32 = 0b0100 << 8;
        const ROSE: u32 = 0b1000 << 8;
        let (dev, io) = on_pins();
        let bank = io.bank();
        quarter(&dev, 0);
        mux(bank, 10, FUNCSEL_PWM);
        let intr = || bank.read_reg(INTR1, A).unwrap() & (FELL | ROSE);
        let ack = || {
            bank.write_reg(INTR1, FELL | ROSE, AliasOp::Write, A)
                .unwrap();
        };
        ack();
        write(&dev, slice(5, CSR), CSR_EN);
        let both = |t: u64| {
            Device::advance_to(&io, t);
            Device::advance_to(&dev, t);
        };
        // High until 25, low until the wrap at 100.
        both(10);
        assert_eq!(intr(), 0);
        both(30);
        assert_eq!(intr(), FELL, "the fall at 25");
        ack();
        both(99);
        assert_eq!(intr(), 0);
        both(101);
        assert_eq!(intr(), ROSE, "the rise at 100");
        // A pulse entirely between two reads: down at 125, up at 200.
        ack();
        both(201);
        assert_eq!(intr(), FELL | ROSE);
        // The slices moving on first say nothing of the edges they made:
        // the bank was told of them before they went.
        ack();
        Device::advance_to(&dev, 230);
        Device::advance_to(&io, 230);
        assert_eq!(intr(), FELL);
        // Nothing was scheduled for any of it.
        assert_eq!(Device::next_event_tick(&io), None);
        // Many periods later, both, and the pin's level as it is.
        ack();
        both(100_000 + 50);
        assert_eq!(intr(), FELL | ROSE);
        assert_eq!(bank.inputs(A) >> 10 & 1, 0, "low from 25 to 100");
    }

    #[test]
    fn the_b_input_is_seen_through_its_synchroniser() {
        let (dev, io) = on_pins();
        let bank = io.bank();
        mux(bank, 13, FUNCSEL_PWM);
        // Level-sensitive, both standing on tick 100 when the pin rises.
        write(&dev, slice(6, CSR), CSR_EN | (1 << 4));
        Device::advance_to(&io, 100);
        Device::advance_to(&dev, 100);
        bank.set_external(13, Some(true));
        Device::advance_to(&dev, 110);
        assert_eq!(
            read(&dev, slice(6, CTR)),
            10 - B_SYNC_CYCLES as u32,
            "counting from two cycles after the edge"
        );
        // And it stops two cycles after the pin falls.
        Device::advance_to(&io, 110);
        bank.set_external(13, Some(false));
        Device::advance_to(&dev, 200);
        assert_eq!(read(&dev, slice(6, CTR)), 10);
        // An edge-counting slice counts the edge, two cycles on.
        write(&dev, slice(6, CSR), 0);
        write(&dev, slice(6, CTR), 0);
        write(&dev, slice(6, CSR), CSR_EN | (2 << 4));
        Device::advance_to(&io, 300);
        Device::advance_to(&dev, 300);
        bank.set_external(13, Some(true));
        assert_eq!(Device::current_tick(&dev), 300 + B_SYNC_CYCLES);
        assert_eq!(read(&dev, slice(6, CTR)), 1);
    }

    #[test]
    fn the_b_pin_gates_and_clocks_the_counter() {
        let (dev, io) = on_pins();
        let bank = io.bank();
        // Slice 6's B is on GP13 and on GP29.
        mux(bank, 13, FUNCSEL_PWM);
        mux(bank, 29, FUNCSEL_PWM);
        // Level-sensitive: the divider runs while B is high.
        write(&dev, slice(6, CSR), CSR_EN | (1 << 4));
        run(&dev, 1000);
        assert_eq!(read(&dev, slice(6, CTR)), 0, "B is low");
        assert_eq!(bank.function(FUNCSEL_PWM).levels().1 & (1 << 13), 0, "B is an input");
        bank.set_external(13, Some(true));
        run(&dev, 1000);
        assert_eq!(read(&dev, slice(6, CTR)), 1000);
        // The OR of the pins that select it.
        bank.set_external(29, Some(true));
        bank.set_external(13, Some(false));
        run(&dev, 500);
        assert_eq!(read(&dev, slice(6, CTR)), 1500);
        bank.set_external(29, Some(false));
        run(&dev, 500);
        assert_eq!(read(&dev, slice(6, CTR)), 1500);
        // pico-examples' measure_duty_cycle: a divisor of 100.
        write(&dev, slice(6, CSR), 0);
        write(&dev, slice(6, CTR), 0);
        write(&dev, slice(6, DIV), 100 << 4);
        write(&dev, slice(6, CSR), CSR_EN | (1 << 4));
        for _ in 0..10 {
            bank.set_external(13, Some(true));
            run(&dev, 2500);
            bank.set_external(13, Some(false));
            run(&dev, 7500);
        }
        assert_eq!(read(&dev, slice(6, CTR)), 250);

        // Edge-sensitive: one count an edge, through the divider.
        let pulse = |n: u32| {
            for _ in 0..n {
                bank.set_external(13, Some(true));
                bank.set_external(13, Some(false));
            }
        };
        for (mode, div, edges, counted) in [(2u32, 1u32, 7u32, 7u32), (3, 1, 5, 5), (2, 2, 7, 3)] {
            write(&dev, slice(6, CSR), 0);
            write(&dev, slice(6, CTR), 0);
            write(&dev, slice(6, DIV), div << 4);
            write(&dev, slice(6, CSR), CSR_EN | (mode << 4));
            pulse(edges);
            run(&dev, 10_000);
            assert_eq!(read(&dev, slice(6, CTR)), counted, "mode {mode} / {div}");
        }
        // An edge that wraps the counter raises the interrupt.
        let (_w, irq0) = watch(&dev, "irq0");
        write(&dev, slice(6, CSR), 0);
        write(&dev, slice(6, CTR), 0);
        write(&dev, slice(6, DIV), 1 << 4);
        write(&dev, slice(6, TOP), 2);
        write(&dev, IRQ0_INTE, 1 << 6);
        write(&dev, slice(6, CSR), CSR_EN | (2 << 4));
        pulse(2);
        assert!(!irq0.is_high());
        pulse(1);
        assert!(irq0.is_high());
        // A pin whose input buffer is off is not listened to.
        write(&dev, slice(6, CSR), 0);
        write(&dev, slice(6, CTR), 0);
        write(&dev, slice(6, TOP), 0xffff);
        write(&dev, slice(6, CSR), CSR_EN | (2 << 4));
        bank.pad_write(13, AliasOp::Clear, crate::dev::rp2::pins::PAD_IE);
        pulse(3);
        assert_eq!(read(&dev, slice(6, CTR)), 0);
    }

    #[test]
    fn a_snapshot_keeps_the_b_input() {
        let (saved, io) = on_pins();
        mux(io.bank(), 13, FUNCSEL_PWM);
        io.bank().set_external(13, Some(true));
        write(&saved, slice(6, CSR), CSR_EN | (1 << 4));
        run(&saved, 100);
        let restored = Pwm::default();
        crate::dev::rp2::round_trip(&saved, &restored);
        let before = *saved.regs.state.lock();
        assert_eq!(before, *restored.regs.state.lock());
        run(&restored, 50);
        assert_eq!(read(&restored, slice(6, CTR)), 150, "still gated open");
    }

    #[test]
    fn a_snapshot_mid_period_wraps_on_the_same_cycle() {
        let saved = Pwm::default();
        write(&saved, slice(7, DIV), (3 << 4) | 5);
        write(&saved, slice(7, TOP), 999);
        write(&saved, slice(7, CC), 0x0123_0456);
        write(&saved, IRQ0_INTE, 1 << 7);
        write(&saved, IRQ1_INTF, 1 << 2);
        write(&saved, slice(7, CSR), CSR_EN | CSR_PH_CORRECT);
        run(&saved, 1234);
        write(&saved, slice(7, TOP), 499);

        let restored = Pwm::default();
        let (_w, irq0) = watch(&restored, "irq0");
        crate::dev::rp2::round_trip(&saved, &restored);
        let before = *saved.regs.state.lock();
        assert_eq!(before, *restored.regs.state.lock());
        assert_ne!(before, State::RESET);
        let at = Device::next_event_tick(&saved).unwrap();
        assert_eq!(Device::next_event_tick(&restored), Some(at));
        // 2000 counts of 53/16 cycles.
        assert_eq!(at, (2000u64 * 53).div_ceil(16));
        Device::advance_to(&restored, at - 1);
        assert!(!irq0.is_high());
        Device::advance_to(&restored, at);
        assert!(irq0.is_high());
        assert_eq!(restored.period_sixteenths(7), Some(1000 * 53));
    }

    #[test]
    fn a_reset_and_the_class() {
        let dev = Pwm::default();
        let (_w, irq0) = watch(&dev, "irq0");
        write(&dev, IRQ0_INTE, 1);
        write(&dev, IRQ0_INTF, 1);
        assert!(irq0.is_high());
        Device::reset(&dev, ResetKind::Warm);
        assert!(!irq0.is_high());
        assert_eq!(read(&dev, slice(11, TOP)), 0xffff);
        assert_eq!(read(&dev, slice(11, DIV)), DIV_RESET);

        let mut reg = crate::core::Registry::new();
        register(&mut reg).unwrap();
        assert!(register(&mut reg).is_err());
        let made = reg.create(CLASS_NAME, &Props::new()).unwrap();
        assert!(made.is_lazy());
        assert!(made.region("regs").is_some());
        let schema = &schemas()[0];
        assert_eq!(schema.port_named("irq1").map(|p| p.dir), Some(PortDir::Out));
        assert!(schema.port_named("irq2").is_none());
    }


    #[test]
    fn the_resets_line_stops_every_slice_and_restores_the_registers() {
        use crate::dev::rp2::resetin::testkit as line;

        let dev = Pwm::default();
        let (_w0, irq0) = watch(&dev, "irq0");
        let pin = line::released(&dev);
        let setup = |dev: &Pwm| {
            write(dev, slice(1, DIV), 100 << 4);
            write(dev, slice(1, TOP), 14999);
            write(dev, slice(1, CC), 7500);
            write(dev, SET + IRQ0_INTE, 1 << 1);
            write(dev, SET + slice(1, CSR), CSR_EN);
        };
        setup(&dev);
        write(&dev, slice(7, CTR), 0x1234);
        run(&dev, 1_500_000);
        assert!(irq0.is_high());
        assert_eq!(dev.wraps(1), Some(1));

        // `reset_block(RESET_PWM)`.
        line::set(&pin, true);
        assert!(!irq0.is_high());
        assert_eq!(Device::next_event_tick(&dev), None, "nothing counting");
        assert_eq!(line::rd(&dev, slice(1, TOP)), 0, "a held block reads zero");
        line::wr(&dev, SET + slice(1, CSR), CSR_EN);
        run(&dev, 3_000_000);

        line::set(&pin, false);
        line::assert_reset_registers(&dev, &Pwm::default());
        assert_eq!(read(&dev, slice(1, TOP)), 0xffff);
        assert_eq!(read(&dev, slice(1, DIV)), 1 << 4);
        assert_eq!(read(&dev, EN), 0);
        assert_eq!(dev.wraps(1), Some(0));
        // And it counts again, from the top.
        setup(&dev);
        run(&dev, 1_500_000 - 1);
        assert!(!irq0.is_high());
        run(&dev, 1);
        assert!(irq0.is_high());
    }
}
