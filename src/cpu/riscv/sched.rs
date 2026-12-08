//! What a hart is to the scheduler, beyond a thing that consumes a budget:
//! a *stretch* — many instructions under one lock, with the end of the budget
//! free to move in — sleep that is stepped over, coupling to the hart beside
//! it, and the pins an RP2350's Hazard3 has that a generic hart does not.
//!
//! # When a hart runs this way
//!
//! [`Hart::stretches`]: an interpreted hart that asked for idle skipping
//! (`idle-skip = true`), for coupling (`interleave = N`), or that is a
//! Hazard3. Every other hart is scheduled by `Hart::run_budget`'s own loop —
//! one chain of blocks a lock under a translating engine, and under the
//! interpreter one lock and one borrow a budget (`Hart::run_interpreted`)
//! that publishes and samples exactly where the old step-a-lock loop did —
//! which is what keeps the boards that compare an interpreter against a
//! translator instruction for instruction (`riscv-virt`) on the path they
//! were measured on. That loop asks the scheduler one question a stretch
//! asks, and only that one: whether an access moved the end of the budget in
//! (below). Every engine asks it after the same accesses and stops on the
//! same instruction boundary, because the answer lowers the allowance every
//! engine already compares against.
//!
//! # What a stretch does differently
//!
//! * **One lock, one borrow.** `Hart::step_to_exit` takes the session lock,
//!   copies the configuration and builds an [`Exec`] for every instruction.
//!   A stretch does each once per budget and re-arms the borrow between steps
//!   ([`Exec::rearm`]). `cpu::arm::v7m` measured the lock alone at a fifth of
//!   its interpreter's time.
//! * **The end of the budget can move in.** A write that starts a timer gives
//!   that device an event the round was not bounded by; the hart asks after
//!   every access that reached a device ([`Exec::settle`]) and stops at the
//!   event (`core::sched::TickCursor::settle`). Not a stretch's alone: the
//!   other loop asks the same question through the same [`Exec::settle`].
//! * **Sleep is stepped over.** A hart stalled in `wfi` or `h3.block` with
//!   nothing in sight to wake it does the same thing every cycle — nothing —
//!   so the cycles up to the next thing that could change that are charged in
//!   one step ([`Hart::skip_sleep`]). Exact: cycle counts and state are what
//!   stepping would have left.
//! * **So is an idle loop.** With `idle-skip`, the steps are reported to a
//!   `core::idle` tracker — loads, stores and anything that taints an
//!   iteration (a trap, a CSR instruction, an atomic, `WFI`, a fetch from
//!   memory that is not steady) — and at the head of a confirmed loop the
//!   iterations up to the end of the stretch or the next device event are
//!   charged in one step ([`Hart::skip_idle_loop`]), `mcycle` and
//!   `minstret` with them. Exact for the same reason; the tracker module
//!   has the argument. MaixPy's second core waits for work this way.
//! * **Coupling.** `core::sched::TickCursor::couple` has the rules; the
//!   hart's half is [`Hart::parked`], [`csr::Lines`]' gate, and the question
//!   it asks as it goes to sleep (`Exec::park`).
//!
//! This is the RISC-V counterpart of what `cpu::arm::v7m` does for the
//! RP2350's other pair of cores, through the same scheduler interface
//! (`core::sched::Stops`, `TickCursor::couple`, `Device::run_parked`). The
//! two cores share that interface rather than code: what a stretch *is* —
//! which inputs are sampled when, what a sleep is, what an output is — is the
//! architecture's.
//!
//! # Sources
//!
//! The RP2350 datasheet: §3.4 for the unblock signals and how the two
//! processors' are cross-connected, §3.8.6.1 for the external interrupt
//! inputs, §3.8.6.3 for `h3.block` and `h3.unblock`. No emulator source of
//! any licence was consulted.

use alloc::sync::Arc;

use crate::core::exec::ExitingCore;
use crate::core::sched::{Peers, TickCursor};
use crate::core::sync::{self, AtomicBool, LockRank, Ordering};
use crate::core::wire::{FanIn, Level, Resolve, WireId, WireSink, WireSource};

use super::csr::{self, Lines, Part, irq, meicontext};
use super::exec::{Exec, State};
use super::{Engine, Hart, Session};

/// How often, in instructions, a hart with peers says where it has got to
/// (`core::sched::TickCursor::progress`).
const PROGRESS_EVERY: u32 = 64;

/// How long not to ask about a sleep skip again after one was refused, at
/// most, in cycles. A skip is refused when the next device event is too close
/// to be worth one, and asking costs a walk of the machine's lazily advanced
/// devices; the wait doubles up to this.
const SKIP_BACKOFF_MAX: u64 = 64;

/// `msleep.DEEPSLEEP`, `POWERDOWN` and `SLEEPONBLOCK` (RP2350 datasheet
/// §3.8.6.3, Table 433).
const MSLEEP_POWERDOWN: u8 = 1 << 1;
const MSLEEP_SLEEPONBLOCK: u8 = 1 << 2;

/// The hart's outputs: `unblock-out`, pulsed by `h3.unblock`, and
/// `sleepdeep`, high while the hart sleeps having released its power
/// request.
///
/// # `sleepdeep`
///
/// `msleep.POWERDOWN` is "release the external power request when going to
/// sleep", whose function is "platform-defined" (Table 433). On an RP2350 it
/// is the processor's half of the chip's SLEEP state: the boot ROM sets it
/// for core 1's wait so that "the h3.block instruction [can] release system
/// wake request" (pico-bootrom-rp2350 `riscv_bootrom_rt0.S`, BSD-3-Clause),
/// and pico-extras' `processor_deep_sleep` sets it on both cores where the
/// Arm build sets `SCR.SLEEPDEEP` (`pico_sleep/sleep.c`, BSD-3-Clause). So
/// the output is what the Cortex-M33's `SLEEPDEEP` is on the other board:
/// asleep in `wfi` with `POWERDOWN` set, or in `h3.block` with
/// `SLEEPONBLOCK` set too — "if this bit is clear, a `h3.block` is always
/// implemented as a simple pipeline stall". `DEEPSLEEP` gates the core's
/// own clock and nothing outside it, so it is not part of this.
///
/// The level is worked out where a budget ends, not at the instruction that
/// went to sleep: what listens to it acts at the scheduling boundary that
/// follows either way (`core::clock::ClockControl`).
#[derive(Debug)]
pub(super) struct Outputs {
    unblock: sync::Mutex<Option<WireSource>>,
    /// Whether anything is connected: an `h3.unblock` is otherwise nobody's
    /// business.
    wired: AtomicBool,
    sleepdeep: sync::Mutex<Option<WireSource>>,
    /// Whether `sleepdeep` is connected.
    deep_wired: AtomicBool,
    /// The level `sleepdeep` was last driven to.
    deep_driven: AtomicBool,
}

/// Whether a hart in `st` is in the sleep its `msleep` makes deep.
pub(super) fn sleeping_deep(st: &State) -> bool {
    let msleep = st.csrs.msleep;
    msleep & MSLEEP_POWERDOWN != 0 && (st.wfi || (st.blocked && msleep & MSLEEP_SLEEPONBLOCK != 0))
}

impl Outputs {
    pub(super) fn new() -> Outputs {
        Outputs {
            unblock: sync::Mutex::with_rank(LockRank::WIRE, None),
            wired: AtomicBool::new(false),
            sleepdeep: sync::Mutex::with_rank(LockRank::WIRE, None),
            deep_wired: AtomicBool::new(false),
            deep_driven: AtomicBool::new(false),
        }
    }

    /// Take the source for `sleepdeep`.
    pub(super) fn connect_sleepdeep(&self, source: WireSource) {
        *self.sleepdeep.lock() = Some(source);
        self.deep_wired.store(true, Ordering::Relaxed);
    }

    /// Whether `sleepdeep` has a wire: one load, and all an unwired hart
    /// pays at the end of a budget.
    #[inline]
    pub(super) fn deep_wired(&self) -> bool {
        self.deep_wired.load(Ordering::Relaxed)
    }

    /// Drive `sleepdeep` to `deep` if that is not where it stands, or
    /// whatever it stands at when `force` (a net just built, a state just
    /// loaded). **No lock held.**
    pub(super) fn drive_deep(&self, deep: bool, force: bool) {
        if self.deep_driven.swap(deep, Ordering::Relaxed) == deep && !force {
            return;
        }
        let source = self.sleepdeep.lock().clone();
        if let Some(source) = source {
            source.set(Level::from_bool(deep));
        }
    }

    /// Take the source for `unblock-out`.
    pub(super) fn connect(&self, source: WireSource) {
        *self.unblock.lock() = Some(source);
        self.wired.store(true, Ordering::Relaxed);
    }

    /// Pulse `unblock-out`: the far end latches the rising edge. Called with
    /// the session lock released, as every output of a core is driven
    /// (`core::device`'s re-entrancy contract).
    pub(super) fn pulse_unblock(&self) {
        if !self.wired.load(Ordering::Relaxed) {
            return;
        }
        let source = self.unblock.lock().clone();
        if let Some(source) = source {
            source.set(Level::High);
            source.set(Level::Low);
        }
    }
}

/// One external interrupt input of an Xh3irq controller, as something a wire
/// can drive: `irq0`…`irq51` on an RP2350, numbered as the system interrupts
/// are (RP2350 datasheet §3.2, the same on both architectures).
///
/// A level. Several drivers wire-OR, as on [`super::InterruptPin`].
#[derive(Debug)]
pub struct IrqPin {
    lines: Arc<Lines>,
    line: u32,
    inputs: FanIn,
}

impl IrqPin {
    /// Connect input `line` to a net driven by `sources`.
    #[must_use]
    pub fn new(lines: Arc<Lines>, line: u32, sources: &[WireId]) -> IrqPin {
        IrqPin {
            lines,
            line,
            inputs: FanIn::new(sources),
        }
    }
}

impl WireSink for IrqPin {
    fn set_level(&self, src: WireId, _line: u32, level: Level) {
        self.inputs.set(src, level);
        self.lines
            .set_irq(self.line, self.inputs.resolve(Resolve::Or).is_high());
    }
}

/// The `unblock-in` input: a rising edge is an unblock signal, which ends an
/// `h3.block` or lets the next one fall through.
///
/// On an RP2350 each processor's `unblock-out` goes to the other's input and
/// back to its own (datasheet §3.4). A latch, not a level: the signal is
/// taken once, at the next instruction boundary.
#[derive(Debug)]
pub struct UnblockPin {
    lines: Arc<Lines>,
    inputs: FanIn,
}

impl UnblockPin {
    /// Connect the input to a net driven by `sources`.
    #[must_use]
    pub fn new(lines: Arc<Lines>, sources: &[WireId]) -> UnblockPin {
        UnblockPin {
            lines,
            inputs: FanIn::new(sources),
        }
    }
}

impl WireSink for UnblockPin {
    fn set_level(&self, src: WireId, _line: u32, level: Level) {
        // Only a driver going high is a signal; one releasing the line while
        // another still holds it is not a second one.
        let was = self.inputs.resolve(Resolve::Or).is_high();
        self.inputs.set(src, level);
        if !was && self.inputs.resolve(Resolve::Or).is_high() {
            self.lines.set_unblock();
        }
    }
}

/// The `hold` input: high while the hart's clock is stopped or its supply is
/// off. A level, and several drivers wire-OR: on an RP2350 both the DORMANT
/// state (`clocks.dormant`) and a powered-down switched core
/// (`powman.swcore-off`) stop the processors (datasheet §6.5.3, §6.2.3).
///
/// The Hazard3 itself has no such pin — its power controller handshake is
/// `msleep`'s business (§3.8.6.3) — but the *clock* it is given does stop,
/// and the supply does go away, and this is how a board says so.
#[derive(Debug)]
pub struct HoldPin {
    lines: Arc<Lines>,
    inputs: FanIn,
    /// The level last passed on. A driver that re-drives the level it
    /// already had — the clock block does, at every register write that
    /// recomputes its tree — is not a write to the input: on a coupled hart
    /// every write may end the round, and one that changes nothing must not.
    level: AtomicBool,
}

impl HoldPin {
    /// Connect the input to a net driven by `sources`.
    #[must_use]
    pub fn new(lines: Arc<Lines>, sources: &[WireId]) -> HoldPin {
        HoldPin {
            lines,
            inputs: FanIn::new(sources),
            level: AtomicBool::new(false),
        }
    }
}

impl WireSink for HoldPin {
    fn set_level(&self, src: WireId, _line: u32, level: Level) {
        self.inputs.set(src, level);
        let high = self.inputs.resolve(Resolve::Or).is_high();
        if self.level.swap(high, Ordering::AcqRel) != high {
            self.lines.set_hold(high);
        }
    }
}

/// Why a run of steps under one borrow ended.
enum Paused {
    /// The allowance is used up.
    Spent,
    /// Nowhere to run, or nothing more to do: the stretch is over.
    Stop,
    /// The reset input latched a request: the state is replaced, and the
    /// stretch carries on from the reset vector.
    Reset,
    /// The step posted an unblock signal, to be pulsed with the lock
    /// released.
    Pulse,
    /// The hart is asleep with nothing in sight to wake it.
    Asleep,
    /// The `hold` input is asserted: nothing executes.
    Held,
    /// The hart sits at the head of a confirmed idle loop (`core::idle`).
    IdleLoop,
}

impl Hart {
    /// Whether this hart runs its budgets as stretches (see the module
    /// documentation).
    pub(super) fn stretches(&self) -> bool {
        matches!(self.engine, Engine::Interp)
            && (self.idle_skip || self.interleave != 0 || matches!(self.cfg.part, Part::Hazard3))
    }

    /// Turn sleep skipping on or off. Before the machine starts the hart.
    pub fn set_idle_skip(&mut self, on: bool) {
        self.idle_skip = on;
    }

    /// Couple this hart to the other runnables on its board that ask the
    /// same, at a slice of `cycles`; zero, the default, leaves it as it was
    /// (`core::sched::TickCursor::couple`). Before the machine layer attaches
    /// the scheduler's cursor, which is when it takes effect.
    pub fn set_interleave(&mut self, cycles: u64) {
        self.interleave = cycles;
    }

    /// Whether the hart is stalled in `wfi` or in `h3.block`.
    #[must_use]
    pub fn is_asleep(&self) -> bool {
        let session = self.session.lock();
        session.state.wfi || session.state.blocked
    }

    /// How many cycles asleep have been stepped over, since the hart was
    /// built: a diagnostic, and no part of its state.
    #[must_use]
    pub fn sleep_skipped(&self) -> u64 {
        self.session.lock().skipped
    }

    /// Diagnostics for idle-loop skipping (`core::idle`): `(skips, cycles
    /// skipped, the last load that kept a candidate loop from being
    /// confirmed)`. No part of the hart's state.
    #[must_use]
    pub fn idle_stats(&self) -> (u64, u64, Option<u64>) {
        self.session.lock().idle.stats()
    }

    /// The scheduler's cursor has arrived: a coupled hart hands it the means
    /// to hold its inputs back and to let them go.
    pub(super) fn couple(&self, cursor: &TickCursor) {
        // Every hart ends a budget at an event a device takes on while it
        // runs, so the scheduler builds it the means to ask: a stretch asks
        // from `run_stretch`, and any other hart from `Hart::run_budget`'s
        // own loop, whichever engine it runs on.
        cursor.stop_at_new_events();
        if !self.stretches() {
            return;
        }
        // A stretch's sleep in a dispatched round keeps no further ahead than
        // the other harts awake (`run_stretch`, `core::sched::Peers`).
        cursor.pace_against_peers();
        if self.interleave != 0 {
            // Weak, because the cursor is kept by the inputs it lets go of.
            let lines = Arc::downgrade(&self.lines);
            cursor.couple(
                self.interleave,
                Arc::new(move || {
                    if let Some(lines) = lines.upgrade() {
                        lines.release();
                    }
                }),
            );
            self.lines.couple(cursor);
        }
    }

    /// Whether the hart is asleep with nothing to wake it but an input, and
    /// for how many cycles (`core::sched::Runnable::parked`).
    ///
    /// Asleep in `wfi` or `h3.block`, and nothing the next step would take or
    /// wake on: no reset latched, no interrupt both pending and enabled, and
    /// for an `h3.block` no unblock signal — latched in the state or still on
    /// the input, which have to answer alike because a snapshot folds the
    /// second into the first.
    ///
    /// A hart has no timer of its own — the platform timer is a device, and
    /// its comparator reaches the hart as an input — so the answer is good
    /// for ever. As it answers, it tells its inputs which of them would end
    /// the sleep ([`Lines::set_wakes`]).
    pub(super) fn parked(&self) -> Option<u64> {
        // A held hart is parked whatever else is true of it: its clock or its
        // supply is off, and nothing ends that but the input falling — which
        // reaches the scheduler as any input does. `cpu::arm::v7m` measured
        // two held cores on one crystal taking turns a slice at a time
        // without this, for the whole of a board's time in a low-power state.
        if self.lines.held() {
            return Some(u64::MAX);
        }
        let session = self.session.lock();
        let st = &session.state;
        if !(st.wfi || st.blocked) || self.lines.reset_requested() {
            return None;
        }
        let csrs = &st.csrs;
        let xh3irq = self.cfg.ext.xh3irq;
        let levels = self.lines.irq();
        let mut mip = self.lines.pending();
        if xh3irq {
            mip &= !irq::MEI;
            if csrs.meip(levels) {
                mip |= irq::MEI;
            }
        }
        if mip & csrs.mie != 0 {
            return None;
        }
        if st.blocked && (st.unblocked || self.lines.unblock_pending()) {
            return None;
        }
        let (wake_mip, wake_irq) = if xh3irq {
            // An external interrupt wakes the hart when `meip` is enabled and
            // the line is, at a priority that reaches it.
            let lines = if csrs.mie & irq::MEI != 0 {
                let preempt = (csrs.meicontext & meicontext::PREEMPT) >> meicontext::PREEMPT_SHIFT;
                csrs.irq_at_or_above(csrs.meiea, preempt)
            } else {
                0
            };
            (csrs.mie & !irq::MEI, lines)
        } else {
            (csrs.mie, 0)
        };
        self.lines.set_wakes(wake_mip, wake_irq, st.blocked);
        Some(u64::MAX)
    }

    /// Run a scheduler budget as a stretch, reporting exactly what was
    /// consumed. `Hart::run_budget`'s contract: an overshoot is carried as
    /// debt, and a stretch that stopped at an event a device took on reports
    /// the lowered allowance.
    pub(super) fn run_budget_stretch(&self, ticks: u64) -> u64 {
        let owed = {
            let mut session = self.session.lock();
            session.spin.refresh();
            // The world outside the hart may have moved since the last budget
            // (`core::idle`): a candidate is re-examined, not trusted.
            let idle_skip = self.idle_skip;
            session.idle.set_enabled(idle_skip);
            session.idle.restart();
            let owed = session.state.debt;
            // Where this hart stands in its own domain is where the forest
            // says the call began, plus the cycles it has already run that
            // this budget still owes. Re-anchored every call, so that a reset
            // — which zeroes the cycle count — cannot take the published
            // position back with it.
            let cycles = session.state.cycles;
            session.offset = session
                .timing
                .cursor
                .as_ref()
                .map(|c| c.anchor().wrapping_add(owed).wrapping_sub(cycles));
            session.stops = session.timing.cursor.as_ref().and_then(TickCursor::stops);
            session.peers = session.timing.cursor.as_ref().and_then(TickCursor::peers);
            owed
        };
        if owed >= ticks {
            let mut session = self.session.lock();
            session.state.debt = owed - ticks;
            session.offset = None;
            session.stops = None;
            session.peers = None;
            return ticks;
        }
        if self.lines.held() {
            // Held for the whole budget: the time passes in one piece. A hold
            // that begins part-way through one is taken where the stretch
            // notices it (`Paused::Held`).
            let mut session = self.session.lock();
            Self::hold_for(&mut session, ticks - owed);
            session.state.debt = 0;
            session.offset = None;
            session.stops = None;
            session.peers = None;
            return ticks;
        }
        let (used, allowance) = self.run_stretch(ticks - owed);
        let mut session = self.session.lock();
        // The platform-timer cache, brought level as `Hart::run_budget`
        // brings it and for its reason: computed from this hart's own
        // position where there is a counter to ask.
        let sampled = match (
            &session.timing.counter,
            &session.timing.cursor,
            session.offset,
        ) {
            (Some(counter), Some(cursor), Some(offset)) => {
                Some(counter.read_at(cursor, offset.wrapping_add(session.state.cycles)))
            }
            _ => session
                .time_src
                .as_ref()
                .map(|timer| timer.load(Ordering::Relaxed)),
        };
        if let Some(now) = sampled {
            session.state.csrs.mtime = now;
        }
        session.offset = None;
        session.stops = None;
        session.peers = None;
        if used >= allowance {
            session.state.debt = used - allowance;
            owed + allowance
        } else {
            // Stopped early — no address space. Nothing is owed.
            session.state.debt = 0;
            owed + used
        }
    }

    /// Step until `allowance` cycles have been charged; returns the cycles
    /// charged and the allowance it ended with, which is lower than the one
    /// it was given when the scheduler moved the end of the budget in.
    fn run_stretch(&self, mut allowance: u64) -> (u64, u64) {
        let cfg = self.effective_config();
        let exits = self.exit_mask();
        let mut used = 0u64;
        // When a skip was last refused, and for how long not to ask again.
        let mut ask_from = 0u64;
        let mut backoff = 1u64;
        let mut session = self.session.lock();
        // Instructions since this hart last told its peers where it is
        // (`core::sched::TickCursor::progress`).
        let mut quiet = 0u32;
        // The inputs' write count as the stretch last sampled them: what a
        // sleep paced against peers wakes on a change from, so that a signal
        // that landed between that sample and the sleep is not slept through.
        let mut sampled = self.lines.version();
        while used < allowance {
            let paused = {
                let Session {
                    state,
                    tlb,
                    space,
                    monitor,
                    time_src,
                    timing,
                    spin,
                    idle,
                    decode,
                    offset,
                    stops,
                    peers,
                    ..
                } = &mut *session;
                let Some(space) = space.as_deref() else {
                    break;
                };
                let mut exec = Exec::new(
                    state,
                    tlb,
                    space,
                    &cfg,
                    &self.lines,
                    exits,
                    monitor.as_ref(),
                )
                .with_timing(timing)
                .with_spin(spin)
                .with_idle(idle)
                .with_decode(decode)
                .with_stretch(offset.unwrap_or(0), stops.as_ref(), allowance, used);
                // The latches are taken when the inputs have been written
                // since they were last looked at, and not otherwise: between
                // two instructions they have almost never moved.
                let mut seen = None;
                let paused = loop {
                    if used >= exec.room() {
                        break Paused::Spent;
                    }
                    let version = self.lines.version();
                    if seen != Some(version) {
                        seen = Some(version);
                        sampled = version;
                        // `hold` first, and nothing else — the reset latch
                        // least of all — while it is asserted.
                        if self.lines.held() {
                            break Paused::Held;
                        }
                        if self.lines.take_reset_request() {
                            break Paused::Reset;
                        }
                        if self.lines.take_unblock() {
                            exec.st.unblocked = true;
                        }
                    }
                    if let Some(timer) = time_src {
                        exec.st.csrs.mtime = timer.load(Ordering::Relaxed);
                    }
                    exec.rearm();
                    let before = exec.st.pc;
                    let n = exec.step();
                    used += n;
                    if n == 0 {
                        break Paused::Stop;
                    }
                    if peers.is_some() {
                        quiet += 1;
                        if quiet >= PROGRESS_EVERY {
                            quiet = 0;
                            if let Some(cursor) = &timing.cursor {
                                let here = offset.unwrap_or(0).wrapping_add(exec.st.cycles);
                                cursor.progress(here);
                                // A peer returned short of where this
                                // stretch ends: it stopped at an event and
                                // the round closes there, so this stretch
                                // ends too, as every turn after a stop does
                                // in the deterministic round
                                // (`core::sched::Peers::gone_bound`).
                                let end = here.saturating_add(exec.room().saturating_sub(used));
                                if peers
                                    .as_ref()
                                    .and_then(Peers::gone_bound)
                                    .is_some_and(|gone| gone < end)
                                {
                                    break Paused::Stop;
                                }
                            }
                        }
                    }
                    if self.idle_skip && exec.idle_step(before, n) && used >= ask_from {
                        break Paused::IdleLoop;
                    }
                    if exec.unblock {
                        break Paused::Pulse;
                    }
                    if self.idle_skip
                        && (exec.st.wfi || exec.st.blocked)
                        && used >= ask_from
                        && exec.sleeping()
                    {
                        break Paused::Asleep;
                    }
                };
                allowance = exec.room();
                paused
            };
            match paused {
                Paused::Spent => {}
                Paused::Stop => break,
                Paused::Reset => {
                    // The cycle count starts again from zero and the hart's
                    // place in its clock domain does not.
                    let cycles = session.state.cycles;
                    session.offset = session.offset.map(|o| o.wrapping_add(cycles));
                    session.state = State::new(&cfg);
                    session.tlb.flush();
                }
                Paused::Pulse => {
                    drop(session);
                    self.outs.pulse_unblock();
                    session = self.session.lock();
                    // The pulse is another hart's input: if that hart is
                    // coupled and has yet to take its turn, this one's ends
                    // here (`TickCursor::hold_input`).
                    if let (Some(stops), Some(offset)) = (&session.stops, session.offset)
                        && stops.touched()
                    {
                        let here = offset.wrapping_add(session.state.cycles);
                        if let Some(at) = stops.settle_touched(here) {
                            allowance = allowance.min(used.saturating_add(at.saturating_sub(here)));
                        }
                    }
                }
                Paused::Held => {
                    // The rest of the allowance in one piece. What lowers the
                    // input is a device's event, and that bounds the budget,
                    // so the hart is at the instant the level falls when the
                    // next budget begins.
                    let rest = allowance.saturating_sub(used);
                    Self::hold_for(&mut session, rest);
                    used += rest;
                }
                Paused::IdleLoop => {
                    let mut room = allowance.saturating_sub(used);
                    // No further than an awake peer has got: what the loop
                    // waits for is most likely that peer's to write.
                    if let Some((peers, _, here)) = Self::paced(&session)
                        && let Some(bound) = peers.awake_bound()
                    {
                        room = room.min(bound.saturating_sub(here));
                    }
                    let n = self.skip_idle_loop(&mut session, room);
                    used += n;
                    if n == 0 {
                        ask_from = used.saturating_add(backoff);
                        backoff = (backoff * 2).min(SKIP_BACKOFF_MAX);
                    } else {
                        backoff = 1;
                    }
                }
                Paused::Asleep => {
                    let room = allowance.saturating_sub(used);
                    let n = match Self::paced(&session) {
                        Some((peers, cursor, from)) => {
                            // As far as the sleep would go, but no further
                            // ahead than an awake peer, waiting for it
                            // (`core::sched::Peers`) — with the session
                            // lock released, so that the inputs a peer
                            // drives are not held up by it.
                            let want = Self::sleep_room(&session, room);
                            drop(session);
                            let (to, ends) =
                                peers.sleep(&cursor, from, from.saturating_add(want), || {
                                    self.lines.version() != sampled
                                });
                            session = self.session.lock();
                            let n = to.saturating_sub(from);
                            Self::charge_sleep(&mut session, n);
                            if ends {
                                // The round closes where a peer stopped,
                                // and this stretch with it.
                                allowance = used.saturating_add(n);
                            }
                            n
                        }
                        None => Self::skip_sleep(&mut session, room),
                    };
                    used += n;
                    if n == 0 {
                        ask_from = used.saturating_add(backoff);
                        backoff = (backoff * 2).min(SKIP_BACKOFF_MAX);
                    } else {
                        backoff = 1;
                    }
                }
            }
        }
        (used, allowance)
    }

    /// Skip iterations of the confirmed idle loop the hart sits at the head
    /// of (`core::idle`): as many whole iterations as fit in `max_cycles`
    /// and short of the next tick at which a lazily advanced device has an
    /// event of its own — the only thing, inside one budget, that can change
    /// what an iteration reads or an input of the hart — always leaving the
    /// last one to be run. Returns the cycles skipped.
    ///
    /// The state after is what running them leaves: the registers and
    /// memory are an iteration's fixed point, and the cycle count, `mcycle`
    /// and `minstret` advance by what the iterations charged and retired.
    /// Nothing happens while an interrupt the next step would take is
    /// pending, so it is taken where stepping takes it.
    fn skip_idle_loop(&self, session: &mut Session, max_cycles: u64) -> u64 {
        let Some(found) = session.idle.confirmed() else {
            return 0;
        };
        if !session
            .idle
            .holds(session.state.pc, &session.state.idle_snap())
        {
            return 0;
        }
        let st = &session.state;
        // An interrupt both pending and enabled is taken by the next step.
        // (A Hazard3's external interrupts are its own controller's, which
        // the lines alone do not say: such a hart is not skipped.)
        if st.wfi || st.blocked || self.cfg.ext.xh3irq || st.csrs.mie & self.lines.pending() != 0 {
            return 0;
        }
        let period = found.cycles.max(1);
        let mut iterations = (max_cycles / period).saturating_sub(1);
        if iterations == 0 {
            return 0;
        }
        if let (Some(cursor), Some(offset)) = (&session.timing.cursor, session.offset) {
            let at = offset.wrapping_add(session.state.cycles);
            let deadline = cursor.next_device_event(at);
            if deadline != u64::MAX {
                iterations = iterations.min(deadline.saturating_sub(at).saturating_sub(1) / period);
            }
        }
        let n = iterations * period;
        if n == 0 {
            return 0;
        }
        session.idle.note_skip(n);
        let retired = iterations * found.steps.len() as u64;
        let st = &mut session.state;
        st.cycles = st.cycles.wrapping_add(n);
        if st.csrs.mcountinhibit & 1 == 0 {
            st.csrs.mcycle = st.csrs.mcycle.wrapping_add(n);
        }
        if st.csrs.mcountinhibit & 0b100 == 0 {
            st.csrs.minstret = st.csrs.minstret.wrapping_add(retired);
        }
        n
    }

    /// Pass `cycles` with the `hold` input asserted: the hart's place in its
    /// clock domain moves on and nothing else does — not `mcycle`, whose
    /// clock is what has stopped, not an instruction, not a latch.
    pub(super) fn hold_for(session: &mut Session, cycles: u64) {
        session.state.cycles = session.state.cycles.wrapping_add(cycles);
    }

    /// Step over the cycles of a sleep in which nothing can happen: up to
    /// `max_cycles`, and short of the next tick at which a lazily advanced
    /// device has an event of its own — the only thing, inside one budget,
    /// that can change an input of a hart that is asleep. Returns the cycles
    /// skipped.
    ///
    /// The caller has checked that the hart is asleep with nothing pending
    /// ([`Exec::sleeping`]). The last cycle before the bound is always
    /// stepped, not skipped, so the event that ends the budget finds the hart
    /// having just looked at its inputs, as stepping would have left it.
    fn skip_sleep(session: &mut Session, max_cycles: u64) -> u64 {
        let n = Self::sleep_room(session, max_cycles);
        Self::charge_sleep(session, n);
        n
    }

    /// How many cycles [`Hart::skip_sleep`] would step over.
    fn sleep_room(session: &Session, max_cycles: u64) -> u64 {
        let mut room = max_cycles;
        if let (Some(cursor), Some(offset)) = (&session.timing.cursor, session.offset) {
            let at = offset.wrapping_add(session.state.cycles);
            let deadline = cursor.next_device_event(at);
            if deadline != u64::MAX {
                room = room.min(deadline.saturating_sub(at).saturating_sub(1));
            }
        }
        room.saturating_sub(1)
    }

    /// Step over `n` cycles asleep.
    fn charge_sleep(session: &mut Session, n: u64) {
        if n == 0 {
            return;
        }
        session.skipped = session.skipped.wrapping_add(n);
        let st = &mut session.state;
        // What `Exec::charge_n` does, for the cycles a stalled step charges
        // one at a time.
        st.cycles = st.cycles.wrapping_add(n);
        if st.csrs.mcountinhibit & 1 == 0 {
            st.csrs.mcycle = st.csrs.mcycle.wrapping_add(n);
        }
    }

    /// The peers this stretch paces itself against, its cursor, and where
    /// the hart stands: `Some` only in a dispatched round that gave it peers
    /// (`core::sched::Peers`), with the world not stopping.
    fn paced(session: &Session) -> Option<(Peers, TickCursor, u64)> {
        let peers = session.peers.as_ref()?;
        let cursor = session.timing.cursor.as_ref()?;
        if cursor.exit_requested() {
            return None;
        }
        let here = session.offset?.wrapping_add(session.state.cycles);
        Some((peers.clone(), cursor.clone(), here))
    }
}

/// Which `mip` bit or external interrupt line a hart's input port names:
/// `None` for a port this configuration does not have.
pub(super) fn irq_line(port: &str, xh3irq: bool) -> Option<u32> {
    if !xh3irq {
        return None;
    }
    crate::machine::validate::port_index(port, "irq", csr::H3_IRQS)
}
