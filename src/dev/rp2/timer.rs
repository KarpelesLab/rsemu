//! An RP2350 system timer (`TIMER0`, `TIMER1`; datasheet §12.8).
//!
//! A 64-bit counter that goes up by one per tick, and four alarms that match
//! on its low word.
//!
//! | Offset | Register | |
//! | --- | --- | --- |
//! | `0x00` | `TIMEHW` | write bits 63:32, and commit the pair |
//! | `0x04` | `TIMELW` | write bits 31:0; held until `TIMEHW` is written |
//! | `0x08` | `TIMEHR` | bits 63:32 as latched by the last `TIMELR` read |
//! | `0x0c` | `TIMELR` | bits 31:0; reading it latches `TIMEHR` |
//! | `0x10`… | `ALARM0`…`ALARM3` | the compare value; writing it arms the alarm |
//! | `0x20` | `ARMED` | one bit per alarm; write one to disarm |
//! | `0x24`, `0x28` | `TIMERAWH`, `TIMERAWL` | the counter, no latching |
//! | `0x2c` | `DBGPAUSE` | storage |
//! | `0x30` | `PAUSE` | stops the counter |
//! | `0x34` | `LOCKED` | sticky; see below |
//! | `0x38` | `SOURCE` | storage; see below |
//! | `0x3c`… | `INTR`, `INTE`, `INTF`, `INTS` | the alarm interrupts; `INTR` is write-one-to-clear |
//!
//! An armed alarm fires when its value equals the low word of the counter:
//! `ARMED` clears, the `INTR` bit sets, and `irq0`…`irq3` each carry one
//! `INTS` bit (`(INTR | INTF) & INTE`).
//!
//! # Time base
//!
//! **One tick of this device's clock domain is one count.** On an RP2350 the
//! machine file puts the timer on the domain of its tick generator, which
//! [`rp.ticks`](super::ticks) re-rates to `clk_ref ÷ CYCLES`, and wires the
//! generator's pin to this device's `enable` input ([`tickin`]):
//!
//! ```text
//! object tick_timer0 "clock" { clock = clk_ref / 12 }
//! object timer0 "rp.timer" { clock = tick_timer0 }
//! map mem 0x400b0000 size 0x4000 = timer0
//! wire ticks.timer0 -> timer0.enable
//! wire timer0.irq0 -> nvic.irq0        # … irq3 -> 3; TIMER1 takes 4…7
//! ```
//!
//! The counter stands still while `enable` is low or `PAUSE` is set. The
//! device is lazily advanced: a register access catches it up, and an armed
//! alarm is published as its next event, so the interrupt rises on the tick
//! of the compare and nothing polls.
//!
//! # Where an access happens
//!
//! Catch-up brings the block to the position the scheduler last published
//! for its domain. On a board whose two processors share a crystal — every
//! RP2350 — that is where the round *began* (`Scheduler::arm_live_cursors`,
//! "Not on a shared crystal"), while the processor making the access may be
//! most of a round further on: a millisecond, at the default quantum. Read
//! there, the counter is a staircase with a one-round tread. `busy_wait_until`
//! — a loop on `TIMERAWH`/`TIMERAWL`, and the tail of every `sleep_until` —
//! then ends at the first round boundary past its target instead of on it,
//! and an alarm armed from such a reading is not looked at until the round
//! closes either, so a `sleep_us(50)` lasted a whole round.
//!
//! So the counter is read **where the reading processor stands**
//! ([`LazyHandle::reader_tick`]): `TIMELR`, `TIMERAWH` and `TIMERAWL` return
//! the count as of the instruction that read them, without moving the block.
//! Asking for that ([`LazyHandle::read_at_readers`]) is also what lets the
//! processor that armed an alarm end its round on it (`TickCursor::settle`),
//! so the interrupt rises on the alarm's tick however long the round was
//! planned to be.
//!
//! When the tick stops — `TICKS.ENABLE` cleared, or the DORMANT state taking
//! `clk_ref` away — the counter stops **where its last reader stood** and
//! not where the block did: a processor that reads the time, stops the
//! clock and reads again when it is back must never find the second value
//! below the first, and the block is up to a scheduling round behind what
//! it showed. The counts in between are counted, alarms and all, as the
//! line falls.
//!
//! An alarm compares the counter with an absolute value, so the tick it
//! fires on does not depend on where the write that armed it is placed, and
//! every write lands where the block stands. One consequence is visible, and
//! is listed under the assumptions below: an alarm written with a value the
//! writer's own counter has already passed.
//!
//! # Write-one-to-clear and the aliases
//!
//! `INTR` and `ARMED` clear the bits written as one, through whichever alias
//! the write came: `hw_clear_bits(&timer_hw->intr, bit)` and a plain write of
//! `bit` both clear exactly `bit`. (What the XOR and SET aliases do to a
//! write-one-to-clear field is not in the datasheet; the SDK uses neither.)
//!
//! # Not modelled, and assumptions
//!
//! * `SOURCE.CLK_SYS` is storage: the timer always counts its tick.
//! * `DBGPAUSE` is storage: a debug halt does not stop the counter.
//! * `LOCKED` is sticky until reset and is taken to block writes to the
//!   time, `PAUSE` and `SOURCE`. The datasheet says only "disable write access
//!   to timer"; alarms and interrupt acknowledges stay writable here so that
//!   a locked timer can still be used.
//! * An alarm armed with a value equal to the current low word fires inside
//!   the write, which is the literal reading of "fires when `ALARM == TIMELR`".
//! * An alarm armed with a value that the writing processor has already read
//!   past, but that the block — standing where the round began — has not
//!   reached, fires when the block gets there: at once, as far as the writer
//!   can tell, where the hardware would wait for the low word to come round
//!   again (71 minutes). pico-sdk checks for exactly this after arming
//!   (`timer_hardware_alarm_set_target`, the alarm pool's handler loop) and
//!   treats the alarm as missed whether or not the interrupt arrives, so the
//!   difference is one interrupt that finds nothing to do. An alarm equal to
//!   where the *block* stands, armed by a writer that is past it, does wait
//!   the whole wrap.
//! * `TIMEHW` and `PAUSE` are applied where the block stands, which on a
//!   shared crystal is up to a round before the instruction that wrote them.
//!   pico-sdk writes neither.
//!
//! # The `RESETS` line
//!
//! `reset` is the input for `RESETS.RESET.TIMER0`/`TIMER1` (bits 23 and 24;
//! [`resetin`]). Its rising edge puts the counter back to
//! zero and every register to its reset value, disarming the alarms and
//! dropping the interrupts; while it is high the block reads zero, drops
//! writes and **does not count**, so the counter starts from zero at the
//! release and not at the assertion. The tick generator's `enable` level and
//! the device's cursor in its domain are not the block's and stay.
//!
//! Sources: the RP2350 datasheet §12.8; pico-sdk `hardware/regs/timer.h` and
//! `hardware_timer/timer.c` (BSD-3-Clause). No emulator source of any licence
//! was consulted.

use alloc::boxed::Box;
use alloc::format;
use alloc::string::ToString;
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;
use core::fmt;

use crate::core::device::{Device, DeviceClass, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::Props;
use crate::core::sched::{LazyHandle, LazyLink};
use crate::core::space::{MemAttrs, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU64, LockRank, Mutex, Ordering};
use crate::core::wire::{Level, WireId, WireSource};
use crate::dev::rp2::alias::{Aliased, AliasOp, BLOCK_BYTES, RegBlock};
use crate::dev::rp2::resetin::{self, ResetInput, Resettable};
use crate::dev::rp2::tickin::{self, TickInput, Ticked};
use crate::machine::Instance;
use crate::machine::validate::{ClassSchema, PortDir};

const CLASS_NAME: &str = "rp.timer";
/// 2: the chunk begins with whether the block is held in reset
/// ([`ResetInput::save`](super::resetin::ResetInput::save)).
const STATE_VERSION: u32 = 2;

/// How many alarms a timer has.
pub const ALARMS: usize = 4;

/// The interrupt outputs, one per alarm.
pub const IRQ_PINS: [&str; ALARMS] = ["irq0", "irq1", "irq2", "irq3"];

const TIMEHW: u64 = 0x00;
const TIMELW: u64 = 0x04;
const TIMEHR: u64 = 0x08;
const TIMELR: u64 = 0x0c;
const ALARM0: u64 = 0x10;
const ALARM3: u64 = 0x1c;
const ARMED: u64 = 0x20;
const TIMERAWH: u64 = 0x24;
const TIMERAWL: u64 = 0x28;
const DBGPAUSE: u64 = 0x2c;
const PAUSE: u64 = 0x30;
const LOCKED: u64 = 0x34;
const SOURCE: u64 = 0x38;
const INTR: u64 = 0x3c;
const INTE: u64 = 0x40;
const INTF: u64 = 0x44;
const INTS: u64 = 0x48;

const ALARM_MASK: u32 = 0xf;
/// `DBGPAUSE.DBG0 | DBG1`. Bit 0 is reserved and reads one
/// (`TIMER_DBGPAUSE_RESET` = 7).
const DBGPAUSE_MASK: u32 = 0x6;

/// "No event": nothing is armed, or the counter is not moving.
const NO_EVENT: u64 = u64::MAX;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    /// The 64-bit counter.
    time: u64,
    /// `TIMEHR`: bits 63:32 as the last `TIMELR` read latched them.
    latch_hi: u32,
    /// `TIMELW`, waiting for `TIMEHW`.
    write_lo: u32,
    alarm: [u32; ALARMS],
    armed: u32,
    intr: u32,
    inte: u32,
    intf: u32,
    dbgpause: u32,
    pause: bool,
    locked: bool,
    source: u32,
    /// The tick of its own domain this device has been advanced to.
    tick: u64,
}

impl State {
    const RESET: State = State {
        time: 0,
        latch_hi: 0,
        write_lo: 0,
        alarm: [0; ALARMS],
        armed: 0,
        intr: 0,
        inte: 0,
        intf: 0,
        dbgpause: DBGPAUSE_MASK,
        pause: false,
        locked: false,
        source: 0,
        tick: 0,
    };

    fn ints(&self) -> u32 {
        (self.intr | self.intf) & self.inte
    }

    /// Alarm `i` matched: it disarms itself and latches its interrupt.
    fn fire(&mut self, i: usize) {
        self.armed &= !(1 << i);
        self.intr |= 1 << i;
    }

    /// Fire every armed alarm that equals the counter as it stands.
    fn match_now(&mut self) {
        for i in 0..ALARMS {
            if self.armed & (1 << i) != 0 && self.alarm[i] == self.time as u32 {
                self.fire(i);
            }
        }
    }

    /// Counts from here until alarm `i` matches, never zero: a match on the
    /// present value has already been taken by [`State::match_now`].
    fn until(&self, i: usize) -> u64 {
        match self.alarm[i].wrapping_sub(self.time as u32) {
            0 => 1 << 32,
            d => u64::from(d),
        }
    }

    /// Count `elapsed` ticks, firing what they pass.
    fn count(&mut self, elapsed: u64) {
        for i in 0..ALARMS {
            if self.armed & (1 << i) != 0 && self.until(i) <= elapsed {
                self.fire(i);
            }
        }
        self.time = self.time.wrapping_add(elapsed);
    }
}

struct Registers {
    state: Mutex<State>,
    /// The tick generator's `ENABLE`, as the wire delivers it.
    tick_in: TickInput,
    /// The `RESETS` line.
    reset: ResetInput,
    irqs: Mutex<[Option<WireSource>; ALARMS]>,
    /// The lock-free half of the lazy contract.
    tick: AtomicU64,
    next_event: AtomicU64,
    lazy: LazyLink,
    /// The furthest tick of this device's domain a read of the counter has
    /// been answered at ([`Registers::reader`]). Derived, never saved: it is
    /// only ever ahead of the device inside a round, and a snapshot is taken
    /// between rounds.
    shown: AtomicU64,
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
    /// Whether the counter moves.
    fn counting(&self, state: &State) -> bool {
        self.tick_in.running() && !state.pause && !self.reset.held()
    }

    /// How many counts past `state.time` the counter is for a processor
    /// standing at tick `at` of this device's domain.
    fn ahead(&self, state: &State, at: u64) -> u64 {
        if self.counting(state) {
            at.saturating_sub(state.tick)
        } else {
            0
        }
    }

    /// Where the processor making an access stands in this device's domain;
    /// zero, which is behind everything, for a debug access or with no
    /// scheduler. Called with **no lock held**: it takes leaf locks of its
    /// own.
    fn reader(&self, attrs: MemAttrs) -> u64 {
        match self.lazy.handle() {
            Some(handle) if !attrs.debug => handle.reader_tick(attrs.requester.0),
            _ => 0,
        }
    }

    /// [`Registers::reader`] for a write: zero as well when catch-up has
    /// already put the device where its writer stands
    /// ([`LazyHandle::writer_tick`]), which is every board with one
    /// processor.
    fn writer(&self, attrs: MemAttrs) -> u64 {
        self.lazy
            .handle()
            .and_then(|handle| handle.writer_tick(attrs.requester.0))
            .unwrap_or(0)
    }

    /// Republish what the lock-free lazy surface reads.
    fn republish(&self, state: &State) {
        self.tick.store(state.tick, Ordering::Relaxed);
        let mut next = NO_EVENT;
        if self.counting(state) {
            for i in 0..ALARMS {
                if state.armed & (1 << i) != 0 {
                    next = next.min(state.tick.saturating_add(state.until(i)));
                }
            }
        }
        self.next_event.store(next, Ordering::Relaxed);
    }

    fn next_event_tick(&self) -> Option<u64> {
        match self.next_event.load(Ordering::Relaxed) {
            NO_EVENT => None,
            at => Some(at),
        }
    }

    /// Drive the four outputs to `INTS`. Called with **no lock held**.
    fn refresh_irq(&self) {
        let ints = self.state.lock().ints();
        let irqs = self.irqs.lock().clone();
        for (i, irq) in irqs.iter().enumerate() {
            if let Some(irq) = irq {
                irq.set(Level::from_bool(ints & (1 << i) != 0));
            }
        }
    }

    fn advance_to(&self, tick: u64) {
        let fired = {
            let mut state = self.state.lock();
            if tick <= state.tick {
                return;
            }
            let elapsed = tick - state.tick;
            let intr = state.intr;
            state.tick = tick;
            if self.counting(&state) {
                state.count(elapsed);
            }
            self.republish(&state);
            state.intr != intr
        };
        if fired {
            self.refresh_irq();
        }
    }

    /// Catch up before an access. A debug access advances nothing.
    fn sync(&self, attrs: MemAttrs) {
        if !attrs.debug {
            self.lazy.sync(self.tick.load(Ordering::Relaxed));
        }
    }

    fn settle(&self) {
        self.lazy.settle(self.next_event_tick());
    }

    /// Read one register for a processor standing at tick `at` of this
    /// device's domain.
    fn read_register(&self, offset: u64, attrs: MemAttrs, at: u64) -> u32 {
        let mut state = self.state.lock();
        // The counter as the reader sees it. The device stays where it is:
        // an alarm fires at the device's own event, never because somebody
        // read the counter.
        let time = state.time.wrapping_add(self.ahead(&state, at));
        match offset {
            TIMEHR => state.latch_hi,
            TIMELR => {
                if !attrs.debug {
                    state.latch_hi = (time >> 32) as u32;
                }
                time as u32
            }
            ALARM0..=ALARM3 => state.alarm[((offset - ALARM0) / 4) as usize],
            ARMED => state.armed,
            TIMERAWH => (time >> 32) as u32,
            TIMERAWL => time as u32,
            DBGPAUSE => state.dbgpause | 1,
            PAUSE => u32::from(state.pause),
            LOCKED => u32::from(state.locked),
            SOURCE => state.source,
            INTR => state.intr,
            INTE => state.inte,
            INTF => state.intf,
            INTS => state.ints(),
            // `TIMEHW`/`TIMELW` are write-only; the rest is a hole.
            _ => 0,
        }
    }

    /// Write one register, from a processor standing at tick `at` of this
    /// device's domain.
    fn write_register(&self, offset: u64, wdata: u32, op: AliasOp, at: u64) {
        let mut state = self.state.lock();
        let locked = state.locked;
        let ahead = self.ahead(&state, at);
        match offset {
            TIMELW if !locked => state.write_lo = op.apply(state.write_lo, wdata),
            TIMEHW if !locked => {
                let hi = op.apply((state.time >> 32) as u32, wdata);
                state.time = (u64::from(hi) << 32) | u64::from(state.write_lo);
                state.match_now();
            }
            ALARM0..=ALARM3 => {
                let i = ((offset - ALARM0) / 4) as usize;
                state.alarm[i] = op.apply(state.alarm[i], wdata);
                state.armed |= 1 << i;
                // "Fires inside the write" is about the counter the writer
                // sees. A writer ahead of the device has already watched the
                // device's present value go by, so a match on it is one the
                // hardware would make a whole wrap from now — which is what
                // `until` answers for a distance of zero.
                if ahead == 0 {
                    state.match_now();
                }
            }
            // Write-one-to-clear: the written ones themselves, not a merge.
            ARMED => state.armed &= !(wdata & ALARM_MASK),
            INTR => state.intr &= !(wdata & ALARM_MASK),
            DBGPAUSE => state.dbgpause = op.apply(state.dbgpause, wdata) & DBGPAUSE_MASK,
            PAUSE if !locked => state.pause = op.apply(u32::from(state.pause), wdata) & 1 != 0,
            // "Once set, cannot be cleared (without a reset)."
            LOCKED => state.locked |= op.apply(0, wdata) & 1 != 0,
            SOURCE if !locked => state.source = op.apply(state.source, wdata) & 1,
            INTE => state.inte = op.apply(state.inte, wdata) & ALARM_MASK,
            INTF => state.intf = op.apply(state.intf, wdata) & ALARM_MASK,
            _ => {}
        }
        self.republish(&state);
    }
}

impl Ticked for Registers {
    fn tick_input(&self) -> &TickInput {
        &self.tick_in
    }

    fn before_tick_change(&self) {
        self.lazy.sync_marked(self.tick.load(Ordering::Relaxed));
        // The tick is about to stop, and it stops where its last reader
        // stood rather than where the round began. A processor reads the
        // counter at its own instant, ahead of the block; one that then
        // stops the tick — the DORMANT state, which stops everything — and
        // reads again when it is back must not find the counter earlier
        // than it was. So the block counts up to what it has shown.
        let fired = {
            let mut state = self.state.lock();
            let shown = self.shown.load(Ordering::Relaxed);
            let extra = shown.saturating_sub(state.tick);
            if extra == 0 || !self.counting(&state) {
                return;
            }
            let intr = state.intr;
            state.count(extra);
            state.intr != intr
        };
        if fired {
            self.refresh_irq();
        }
    }

    fn after_tick_change(&self) {
        let state = self.state.lock();
        self.republish(&state);
    }
}

impl RegBlock for Registers {
    fn read_reg(&self, offset: u64, attrs: MemAttrs) -> core::result::Result<u32, BusError> {
        self.sync(attrs);
        let at = self.reader(attrs);
        self.shown.fetch_max(at, Ordering::Relaxed);
        let value = self.read_register(offset, attrs, at);
        self.settle();
        Ok(value)
    }

    fn write_reg(&self, offset: u64, wdata: u32, op: AliasOp, attrs: MemAttrs) -> MemResult {
        if attrs.debug {
            // A debug write would arm an alarm or acknowledge an interrupt;
            // refused rather than guessed at.
            return Err(BusError::BadAccess);
        }
        self.sync(attrs);
        let at = self.writer(attrs);
        self.write_register(offset, wdata, op, at);
        self.refresh_irq();
        self.settle();
        Ok(())
    }

    fn held_in_reset(&self) -> bool {
        self.reset.held()
    }
}

impl Resettable for Registers {
    fn reset_input(&self) -> &ResetInput {
        &self.reset
    }

    fn before_reset_change(&self) {
        // Whether the counter moves depends on the level: catch up under
        // the old one, as for the tick's `enable`.
        self.lazy.sync_marked(self.tick.load(Ordering::Relaxed));
    }

    fn line_reset(&self) {
        // The register half of `Device::reset`: the cursor stays.
        {
            let mut state = self.state.lock();
            let tick = state.tick;
            *state = State::RESET;
            state.tick = tick;
            self.republish(&state);
        }
        self.shown.store(0, Ordering::Relaxed);
        self.refresh_irq();
    }

    fn line_released(&self) {
        // The counter moves again: nothing is armed, but say so.
        let state = self.state.lock();
        self.republish(&state);
    }
}

/// An RP2350 system timer.
#[derive(Debug)]
pub struct Timer {
    regs: Arc<Registers>,
    region: RegionRef,
}

impl Timer {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if a property was given: this class takes none.
    pub fn new(props: &Props) -> Result<Timer> {
        props.reader().finish()?;
        Ok(Timer::default())
    }
}

impl Default for Timer {
    fn default() -> Timer {
        let regs = Arc::new(Registers {
            state: Mutex::with_rank(LockRank::DEVICE, State::RESET),
            tick_in: TickInput::new(),
            reset: ResetInput::new(),
            irqs: Mutex::with_rank(LockRank::WIRE, [const { None }; ALARMS]),
            tick: AtomicU64::new(0),
            next_event: AtomicU64::new(NO_EVENT),
            lazy: LazyLink::new(),
            shown: AtomicU64::new(0),
        });
        let region = Arc::new(Region::io(
            "timer",
            BLOCK_BYTES,
            Arc::new(Aliased(Arc::clone(&regs))),
        ));
        Timer { regs, region }
    }
}

impl Device for Timer {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        // Every kind: the timer is on the switched core and a system reset
        // reaches it. The tick is this device's cursor in its domain, not
        // chip state, and the `enable` level is the tick generator's to
        // drive, so both stay.
        {
            let mut state = self.regs.state.lock();
            let tick = state.tick;
            *state = State::RESET;
            state.tick = tick;
            self.regs.republish(&state);
        }
        self.regs.shown.store(0, Ordering::Relaxed);
        self.regs.refresh_irq();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        // First, so that everything `load` derives sees it (`resetin`).
        self.regs.reset.save(w)?;
        let state = *self.regs.state.lock();
        w.write_u64(state.time)?;
        w.write_u32(state.latch_hi)?;
        w.write_u32(state.write_lo)?;
        for alarm in state.alarm {
            w.write_u32(alarm)?;
        }
        w.write_u32(state.armed)?;
        w.write_u32(state.intr)?;
        w.write_u32(state.inte)?;
        w.write_u32(state.intf)?;
        w.write_u32(state.dbgpause)?;
        w.write_bool(state.pause)?;
        w.write_bool(state.locked)?;
        w.write_u32(state.source)?;
        w.write_u64(state.tick)?;
        // A sibling drives this level, so it is saved: load order is
        // nobody's to depend on.
        w.write_bool(self.regs.tick_in.level())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        self.regs.reset.load(r)?;
        // What a reader was shown belongs to the run being replaced.
        self.regs.shown.store(0, Ordering::Relaxed);
        let mut state = State::RESET;
        state.time = r.read_u64()?;
        state.latch_hi = r.read_u32()?;
        state.write_lo = r.read_u32()?;
        for alarm in &mut state.alarm {
            *alarm = r.read_u32()?;
        }
        state.armed = r.read_u32()? & ALARM_MASK;
        state.intr = r.read_u32()? & ALARM_MASK;
        state.inte = r.read_u32()? & ALARM_MASK;
        state.intf = r.read_u32()? & ALARM_MASK;
        state.dbgpause = r.read_u32()? & DBGPAUSE_MASK;
        state.pause = r.read_bool()?;
        state.locked = r.read_bool()?;
        state.source = r.read_u32()? & 1;
        state.tick = r.read_u64()?;
        self.regs.tick_in.restore(r.read_bool()?);
        {
            let mut held = self.regs.state.lock();
            *held = state;
            self.regs.republish(&held);
        }
        self.regs.refresh_irq();
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        let Some(i) = IRQ_PINS.iter().position(|p| *p == port) else {
            return Err(Error::Config {
                at: port.to_string(),
                message: format!("a system timer drives {}", IRQ_PINS.join(", ")),
            });
        };
        self.regs.irqs.lock()[i] = Some(source);
        self.regs.refresh_irq();
        Ok(())
    }

    fn announce(&self, port: &str) {
        if IRQ_PINS.contains(&port) {
            self.regs.refresh_irq();
        }
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        tickin::sink(&self.regs, port, sources)
            .or_else(|| resetin::sink(&self.regs, port, sources))
    }

    fn is_lazy(&self) -> bool {
        true
    }

    fn quiet_between_events(&self) -> bool {
        // `core::sched::Scheduler::sync_lazy_devices` may pass it by.
        // Between alarms a catch-up only adds to `TIME`, exactly, and the alarm
        // that raises the interrupt is an event; every input syncs first.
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
        // So that the counter can be read where its reader stands, and so
        // that an alarm ends the round of the processor that armed it.
        handle.read_at_readers();
        self.regs.lazy.attach(handle);
    }
}

impl Instance for Timer {}

/// The `rp.timer` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "RP2350 system timer: a 64-bit counter of its tick and four alarms on the low word",
    properties: &[],
    construct: |props| Ok(Box::new(Timer::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Timer::new(props)?)))
}

/// What the validator should know about `rp.timer`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    let mut schema = ClassSchema::new(CLASS_NAME)
        .region("")
        .region("regs")
        .port(tickin::ENABLE_PIN, PortDir::In)
        .port(resetin::RESET_PIN, PortDir::In);
    for pin in IRQ_PINS {
        schema = schema.port(pin, PortDir::Out);
    }
    vec![schema]
}

#[cfg(test)]
mod tests;
