//! The interpreter.
//!
//! # One cycle is one bus access
//!
//! RISC-V does not architecturally define instruction timing — that is a
//! property of a particular implementation's pipeline, not of the ISA — so
//! there is no cycle table here and no cycle counter that ticks independently
//! of the bus. What this interpreter counts is **accesses**: an instruction
//! fetch is one (two for an uncompressed instruction, because it is fetched as
//! two halfwords and either half may fault on its own page), each page-table
//! read during a walk is one, and each load or store is one. That is a fact
//! about the machine being modelled rather than an invention, and it is what
//! `ROADMAP.md` §6 asks for: accounting driven through the bus.
//!
//! # A Hazard3 counts its pipeline instead
//!
//! The paragraph above is the rule for a hart that is no particular
//! processor. [`Part::Hazard3`] *is* one, its manufacturer publishes what
//! each instruction costs (RP2350 datasheet §3.8.7, "Instruction cycle
//! counts"), and firmware on the part measures time by it — so that hart is
//! charged by that table: one cycle an instruction, at its fetch, and then
//! the stalls the table names. A jump is two; a branch one when the
//! single-entry predictor has it right and two when not (§3.8.7.10, with the
//! delay-loop caveat of §3.8.7.10.1); a load one, or two when the next
//! instruction needs its result a stage early (footnote 2); a divide 18 or
//! 19; an AMO four; a `Zcmp` push or pop one and one for each register;
//! `mret` two, an exception three, `wfi` at least two; and one more for a
//! jump to a 32-bit instruction that is not 32-bit aligned (footnote 1).
//! The data accesses themselves are free, because they are in the pipeline
//! stages already counted. [`Exec::h3_stall`] has what is inferred.
//!
//! Not counted, because the datasheet gives no number: bus stalls (a flash
//! cache miss, an APB bridge), and the wake-up latency of the deeper sleep
//! states `msleep` selects.
//!
//! # The compressed extension has no code here
//!
//! Volume I defines every 16-bit encoding as an alias for exactly one 32-bit
//! instruction, so [`isa::expand`] turns a compressed instruction into its
//! base form and the rest of this file never learns that `C` exists. One
//! implementation, not two that can disagree. `Zcb` is the same again. `Zcmp`
//! is not — a push is a sequence, not an alias — so its six instructions are
//! rows of their own that a compressed encoding expands to
//! ([`isa::ZCMP_OPCODE`]), executed in [`Exec::zcmp`].
//!
//! # Sources
//!
//! *The RISC-V Instruction Set Manual, Volume I: Unprivileged ISA* and
//! *Volume II: Privileged Architecture* (both CC-BY-4.0). Specific citations
//! sit next to the rules they justify: the division-by-zero results, the trap
//! delegation sequence, the `MRET`/`SRET` field shuffle, the interrupt
//! priority order, and the NaN-boxing rule for single-precision values held in
//! double-precision registers.

use super::Timing;
use crate::core::exec::{Access as ExitAccess, Exit, ExitMask, ExitReason};
use crate::core::idle;
use crate::core::sched::Stops;
use crate::core::space::{
    AccessPurpose, AddressSpace, BusLockGuard, DirectSpan, MemAttrs, MonitorSlot,
};
use crate::core::spin::Watch;
use crate::core::sync;
use crate::core::value::Width;

use super::csr::{self, Csrs, Lines, Part, Priv, cause, irq, status};
use super::isa::{self, Fmt, Op, Xlen};
use super::mmu::{self, Access, Tlb};
use super::{Config, PAGE_MASK};
use crate::float::{self, B32, B64, Env, Flags, Format, Round};

/// A trap the current instruction raised.
///
/// Carries the value `mtval`/`stval` will hold, because that value is decided
/// where the fault happens — a page fault reports the address, an illegal
/// instruction reports the encoding — and reconstructing it later is how the
/// two drift apart.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) struct Trap {
    /// The exception code, without the interrupt bit.
    pub cause: u64,
    /// The value to write to `mtval` or `stval`.
    pub tval: u64,
}

impl Trap {
    /// A trap with no meaningful trap value.
    const fn bare(cause: u64) -> Trap {
        Trap { cause, tval: 0 }
    }

    /// An illegal-instruction trap reporting the encoding that caused it.
    const fn illegal(encoding: u64) -> Trap {
        Trap {
            cause: cause::ILLEGAL_INSN,
            tval: encoding,
        }
    }
}

/// The architectural state of one hart.
///
/// Split from the device wrapper because the interrupt *lines* live outside
/// the execution lock (see [`Lines`]), and because the TLB beside it is
/// derived state that a snapshot must not carry.
#[derive(Debug, Clone)]
pub(super) struct State {
    /// The integer register file. `x[0]` is architecturally zero and is kept
    /// zero rather than special-cased on read.
    pub x: [u64; 32],
    /// The floating-point register file, always 64 bits wide, with
    /// single-precision values NaN-boxed.
    pub f: [u64; 32],
    /// The program counter.
    pub pc: u64,
    /// Every CSR, and the current privilege mode.
    pub csrs: Csrs,
    /// The **virtual** address `LR` reserved, if any — the *local* half of
    /// the reservation.
    ///
    /// The other half is this hart's slot in the space's
    /// [`ExclusiveMonitor`](crate::core::space::ExclusiveMonitor), which
    /// carries the same reservation keyed by its *physical* address so that a
    /// sibling hart's store can break it. An `SC` needs both to agree.
    ///
    /// Virtual here and physical there on purpose: this field is what the
    /// snapshot carries, and it is the address the `SC` compares, neither of
    /// which involves a translation. See the monitor's module docs for why the
    /// shared half is deliberately not serialized.
    pub reservation: Option<u64>,
    /// Bus accesses since reset.
    pub cycles: u64,
    /// Cycles already executed past the last budget, owed to the next one.
    pub debt: u64,
    /// Whether a `WFI` is stalling the hart.
    pub wfi: bool,
    /// How many accesses the address space refused.
    pub faults: u64,
    /// Whether an `h3.block` is stalling the hart (Xh3power): like `wfi`,
    /// and ended by an unblock signal as well.
    pub blocked: bool,
    /// The unblock latch: an unblock signal has arrived since the last
    /// `h3.block` finished, so the next one falls through (RP2350 datasheet
    /// §3.4, "sticky").
    pub unblocked: bool,
    /// Hazard3's branch target buffer: the address of the last taken
    /// backward branch, or [`NO_BRANCH`]. Part of the state because it
    /// decides what the next branch costs.
    pub btb: u64,
    /// The register the previous instruction loaded, for Hazard3's load-use
    /// stall, or zero; bit 7 marks an `lr`/`sc`.
    pub load_rd: u8,
    /// The previous instruction redirected the fetch, so a misaligned 32-bit
    /// instruction here costs Hazard3 a second bus cycle.
    pub jumped: bool,
}

/// [`State::btb`] when the predictor holds nothing: no instruction is at an
/// odd address.
pub(super) const NO_BRANCH: u64 = u64::MAX;

/// What an idle loop's iteration must leave as it found it
/// (`core::idle`): every register an instruction can read, and the state
/// beside them a step moves — the reservation, the timing model's branch
/// and load-use memory, the sleep flags. The CSRs are not in it: a CSR
/// instruction, a trap or anything else that writes one taints the
/// iteration, except `mstatus.FS` and `fcsr`, which floating-point
/// arithmetic moves, and the counters, which a skip advances.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(super) struct IdleSnap {
    x: [u64; 32],
    f: [u64; 32],
    reservation: Option<u64>,
    btb: u64,
    load_rd: u8,
    jumped: bool,
    wfi: bool,
    blocked: bool,
    unblocked: bool,
    priv_mode: Priv,
    mstatus: u64,
    fcsr: u64,
}

impl State {
    /// The [`IdleSnap`] of this state.
    pub(super) fn idle_snap(&self) -> IdleSnap {
        IdleSnap {
            x: self.x,
            f: self.f,
            reservation: self.reservation,
            btb: self.btb,
            load_rd: self.load_rd,
            jumped: self.jumped,
            wfi: self.wfi,
            blocked: self.blocked,
            unblocked: self.unblocked,
            priv_mode: self.csrs.priv_mode,
            mstatus: self.csrs.mstatus,
            fcsr: self.csrs.fcsr,
        }
    }
}

impl State {
    /// The reset state for a given configuration.
    pub(super) fn new(cfg: &Config) -> State {
        State {
            x: [0; 32],
            f: [0; 32],
            pc: cfg.xlen.trunc(cfg.reset_vector),
            csrs: Csrs::for_part(cfg.part, cfg.xlen, cfg.ext, cfg.hartid, cfg.pmp_count),
            reservation: None,
            cycles: 0,
            debt: 0,
            wfi: false,
            faults: 0,
            blocked: false,
            unblocked: false,
            btb: NO_BRANCH,
            load_rd: 0,
            jumped: false,
        }
    }
}

/// One step's worth of execution, borrowing everything it needs.
pub(super) struct Exec<'a> {
    pub(super) st: &'a mut State,
    tlb: &'a mut Tlb,
    space: &'a AddressSpace,
    pub(super) cfg: &'a Config,
    lines: &'a Lines,
    /// Which architectural traps leave the hart instead of vectoring into the
    /// guest (`core::exec`). Empty for a level-1 machine, which is every
    /// machine in `machines/`.
    exits: ExitMask,
    /// Set instead of vectoring, when a trap is named in `exits`.
    exit: Option<Exit>,
    attrs: MemAttrs,
    /// What a load or a store carries, where that differs from a fetch: on a
    /// Hazard3 under `mstatus.MPRV` ([`Exec::present_privilege`]).
    data_attrs: MemAttrs,
    /// Cycles charged by this step.
    pub(super) used: u64,
    /// Where execution continues, unless a jump overrides it.
    pub(super) next_pc: u64,
    /// The address of the instruction being executed, for `mepc`.
    pub(super) this_pc: u64,
    /// Guest-**physical** pages this borrow has written to, for the block
    /// cache's self-modifying-code check (`jit::dispatch`).
    ///
    /// Two, and two is the whole answer: an access is at most eight bytes and
    /// each byte of a misaligned one is translated on its own, so a single
    /// store reaches at most two pages. A run that writes to more than that
    /// has taken more than one step, and the engine drains this between them.
    ///
    /// Recorded unconditionally rather than behind a flag: it is two compares
    /// and a store on a path that has just charged a bus cycle, and a flag
    /// that could be off is a way for an invalidation to be silently missed.
    pub(super) wrote: [u64; 2],
    /// How many of [`Exec::wrote`] are live.
    pub(super) wrote_n: u8,
    /// The spin detector's per-hart state, when the session lent one
    /// (`core::spin`).
    ///
    /// An `Option` because this arrives through a builder rather than through
    /// [`Exec::new`], which already takes seven arguments; the test helpers in
    /// `engine` that build an `Exec` by hand pass nothing and watch nothing.
    /// The cost on the load path is a null test against a niche-packed
    /// reference, ahead of the watch's own disarmed test.
    spin: Option<&'a mut Watch>,
    /// The idle-loop tracker, when the session lent one (`core::idle`).
    idle: Option<&'a mut idle::Tracker<IdleSnap>>,
    /// The hart's decode memo, when the borrow was lent one
    /// ([`Exec::with_decode`]).
    decode: Option<&'a mut isa::DecodeCache>,
    /// This hart's slot in the space's global exclusive monitor, if it has
    /// one.
    ///
    /// `None` on a hart whose space had no free slot — a ceiling only
    /// `usermode` can reach — in which case the reservation is core-local
    /// exactly as it was before the monitor existed.
    monitor: Option<&'a MonitorSlot>,
    /// Set when this instruction wrote `minstret` itself.
    ///
    /// Volume II: a write to `minstret` takes precedence over the increment
    /// the writing instruction would otherwise cause, so the value written is
    /// the value the *next* instruction reads. Without this the counter is
    /// always one ahead of what software asked for.
    wrote_instret: bool,
    /// Where the scheduler learns how far into its quantum this hart has got
    /// (`core::sched::TickCursor`), or `None` on a hart nothing scheduled.
    ///
    /// Published from [`Exec::publish_position`], which [`Exec::read_at`] and
    /// [`Exec::write_once`] call and nothing else does — see that method for
    /// why that is the only place it may be published from if the three
    /// engines are to stay indistinguishable — and the platform timer, which
    /// only an instruction that reads `time` consults ([`Exec::csr_access`]).
    /// One borrow for both: see [`Timing`].
    timing: &'a Timing,
    /// Whether this hart is a Hazard3, which is charged by its pipeline
    /// rather than by its bus accesses (see the module documentation).
    h3: bool,
    /// Set once a Hazard3 instruction has paid for its fetch: the accesses
    /// after it are in pipeline stages already counted.
    paid: bool,
    /// What to add to [`State::cycles`] to get this hart's position in its
    /// clock domain, as [`TickCursor::set`](crate::core::sched::TickCursor::set)
    /// wants it. Zero for a hart driven a step at a time, whose cycle count
    /// *is* its position; a scheduled stretch re-anchors it every call
    /// (`Hart::run_stretch`), so that a reset — which zeroes the count —
    /// does not take the published position back with it.
    offset: u64,
    /// What to ask whether an access has moved the end of the stretch
    /// ([`Exec::settle`]), when the stretch has one.
    stops: Option<&'a Stops>,
    /// The stretch's allowance, which an access may lower.
    room: u64,
    /// What to add to [`State::cycles`] to get the cycles this stretch has
    /// used.
    spent: u64,
    /// The instruction posted an unblock signal (`h3.unblock`): the caller
    /// pulses the `unblock` output once the step is over.
    pub(super) unblock: bool,
    /// The physical page the last word-at-a-time fetch came from, and the
    /// store behind it as the read cache resolved it ([`Tlb::span_phys`]): a
    /// copy of the cache's answer, so that the instructions which follow on
    /// the same page read the store without asking the cache which of its
    /// pages this is. Good for as long as the cache's own entry would be —
    /// while the space's topology generation is the span's — and for a
    /// fetch only, since the span was resolved for one. `u64::MAX`, which
    /// is no page's address, when there is none.
    fetch_page: u64,
    fetch_span: Option<DirectSpan>,
    /// The program counters an instruction may be fetched from with nothing
    /// asked, as `[lo, hi)`: translation is off, so the address is its own
    /// physical address, and PMP lets this privilege mode fetch every byte
    /// of the range ([`Tlb::pmp_fetch_span`]). Good while `fetch_key` is
    /// still what the hart's CSRs say; empty (`lo == hi`) until a fetch has
    /// established one. See [`Exec::translate_fetch`].
    fetch_window: (u64, u64),
    /// What `fetch_window` was established under: the PMP generation,
    /// `satp`, and the privilege mode.
    fetch_key: (u64, u64, Priv),
    /// What [`Exec::present_privilege`] last worked the bus attributes out
    /// from: the privilege mode with `mstatus.MPRV` and `MPP`, as one word,
    /// or `u64::MAX` before the first.
    presented: u64,
    /// Whether [`Exec::rearm`] makes the next step's first fetch publish the
    /// hart's position (`Exec::fetch_owed`): set by
    /// [`Exec::publishing_first_fetch`] for the one borrow `Hart::run_budget`
    /// steps a whole budget through.
    publish_first_fetch: bool,
    /// This step's first fetch has yet to publish the hart's position.
    ///
    /// A borrow built for one step starts with no kept fetch page, so its
    /// first fetch always went the paged way and published
    /// ([`Exec::read_fetched_paged`]). A borrow kept across a budget keeps the
    /// page, and this is what still publishes at that same access, so that
    /// keeping the borrow changes how much host work a step is and nothing a
    /// device can see.
    fetch_owed: bool,
}

/// Physical memory as the page-table walker sees it.
///
/// A separate borrow of the address space, because the walker runs while
/// `Exec` is holding its own `&mut` on the state and the two must not alias.
struct Walker<'a> {
    space: &'a AddressSpace,
    attrs: MemAttrs,
    accesses: u64,
}

impl mmu::ReadPte for Walker<'_> {
    fn read_pte(&mut self, addr: u64, bytes: u32) -> Option<u64> {
        self.accesses += 1;
        let width = Width::from_bytes(u64::from(bytes))?;
        self.space.read(addr, width, self.attrs).ok()
    }
}

impl mmu::PhysMem for Walker<'_> {
    fn write_pte(&mut self, addr: u64, bytes: u32, value: u64) -> Option<()> {
        self.accesses += 1;
        let width = Width::from_bytes(u64::from(bytes))?;
        self.space.write(addr, width, value, self.attrs).ok()
    }
}

/// Resolve one address the way a debugger asks it: no TLB, no accessed or
/// dirty bit, no PMP, no permission check, no cycles, and every descriptor read
/// carrying [`MemAttrs::DEBUG`].
///
/// A free function rather than a method on [`Exec`] because there is no step in
/// progress: a monitor listing or a `m` packet arrives between instructions.
/// This is the only route to [`mmu::translate_debug`] in the core, and the
/// [`Walker`] it builds is handed over as a [`mmu::ReadPte`] — so the write
/// half of [`mmu::PhysMem`] is not merely unused here, it is unreachable.
///
/// `None` means the tables map nothing there.
pub(super) fn debug_translate(
    st: &State,
    space: &AddressSpace,
    cfg: &Config,
    va: u64,
) -> Option<u64> {
    let mut walker = Walker {
        space,
        attrs: MemAttrs::DEBUG.with_requester(cfg.requester),
        accesses: 0,
    };
    mmu::translate_debug(&st.csrs, &mut walker, va, st.csrs.priv_mode).ok()
}

/// The wiring a hart nobody scheduled has: no cursor to publish into and no
/// platform timer to read. A borrow of this rather than an `Option` keeps
/// [`Exec`] one word smaller, which is a word copied per guest instruction.
static NOTHING_SCHEDULED: Timing = Timing {
    cursor: None,
    counter: None,
};

impl<'a> Exec<'a> {
    /// Borrow a hart for one step.
    pub(super) fn new(
        st: &'a mut State,
        tlb: &'a mut Tlb,
        space: &'a AddressSpace,
        cfg: &'a Config,
        lines: &'a Lines,
        exits: ExitMask,
        monitor: Option<&'a MonitorSlot>,
    ) -> Exec<'a> {
        let attrs = MemAttrs::DEFAULT.with_requester(cfg.requester);
        let this_pc = st.pc;
        Exec {
            st,
            tlb,
            space,
            cfg,
            lines,
            exits,
            exit: None,
            attrs,
            data_attrs: attrs,
            spin: None,
            idle: None,
            monitor,
            used: 0,
            next_pc: this_pc,
            this_pc,
            wrote: [0; 2],
            wrote_n: 0,
            wrote_instret: false,
            timing: &NOTHING_SCHEDULED,
            decode: None,
            h3: matches!(cfg.part, Part::Hazard3),
            paid: false,
            offset: 0,
            stops: None,
            room: u64::MAX,
            spent: 0,
            unblock: false,
            fetch_page: u64::MAX,
            fetch_span: None,
            fetch_window: (0, 0),
            fetch_key: (0, 0, Priv::Machine),
            presented: u64::MAX,
            publish_first_fetch: false,
            fetch_owed: false,
        }
    }

    /// Make this borrow ready for another step: what [`Exec::new`] sets up
    /// that a step uses up. A stretch builds one borrow and steps it many
    /// times (`Hart::run_stretch`), because building one moves a dozen
    /// references into place and that was being done per instruction.
    #[inline]
    pub(super) fn rearm(&mut self) {
        self.used = 0;
        self.wrote_n = 0;
        self.wrote_instret = false;
        self.unblock = false;
        self.fetch_owed = self.publish_first_fetch;
    }

    /// [`Exec::rearm`] for a borrow kept across a scheduler budget whose
    /// caller counts the budget itself: `used` is what that count says has
    /// been charged so far, and the stretch's own count ([`Exec::settle`]'s
    /// `spent`) is re-anchored to it. A step that takes an interrupt charges
    /// no cycle and still reports one, so the two would otherwise drift by
    /// one at every trap entry — which a borrow built afresh per step never
    /// saw, since it anchored the count at every step.
    #[inline]
    pub(super) fn rearm_at(&mut self, used: u64) {
        self.rearm();
        self.spent = used.wrapping_sub(self.st.cycles);
    }

    /// Make every step of this borrow publish the hart's position at its first
    /// fetch, as a borrow built afresh for each step does (`Exec::fetch_owed`).
    /// For `Hart::run_budget`'s interpreter loop, which keeps one borrow for a
    /// whole budget but has to look, to every device, exactly like the
    /// step-at-a-time loop it replaced.
    pub(super) fn publishing_first_fetch(mut self) -> Exec<'a> {
        self.publish_first_fetch = true;
        self.fetch_owed = true;
        self
    }

    /// Give this borrow a scheduled stretch: `offset` turns the cycle count
    /// into a position in the hart's clock domain, and the stretch has
    /// `room` cycles of which `used` are already charged, which an access
    /// may lower through `stops` ([`Exec::settle`]).
    pub(super) fn with_stretch(
        mut self,
        offset: u64,
        stops: Option<&'a Stops>,
        room: u64,
        used: u64,
    ) -> Exec<'a> {
        self.offset = offset;
        self.stops = stops;
        self.room = room;
        self.spent = used.wrapping_sub(self.st.cycles);
        self
    }

    /// The stretch's allowance as it now stands: what it was given, or less
    /// if an access has moved the end of the budget in.
    #[inline]
    pub(super) fn room(&self) -> u64 {
        self.room
    }

    /// This hart's position in its clock domain.
    #[inline]
    fn here(&self) -> u64 {
        self.offset.wrapping_add(self.st.cycles)
    }

    /// Ask the scheduler whether the access just made moved where this
    /// stretch has to end (`core::sched::TickCursor::settle`): a write that
    /// starts a timer gives it an event the round was not bounded by, and so
    /// does one that raises an input of a coupled hart waiting for its turn.
    /// Two loads and a branch when the access was served by plain memory.
    #[inline]
    pub(super) fn settle(&mut self) {
        if let Some(stops) = self.stops
            && stops.touched()
        {
            self.settle_touched(stops);
        }
    }

    /// The rare half of [`Exec::settle`]: the access reached a lazily
    /// advanced device, or something asked this hart to end its turn.
    #[cold]
    #[inline(never)]
    fn settle_touched(&mut self, stops: &Stops) {
        let here = self.here();
        if let Some(at) = stops.settle_touched(here) {
            let used = self.spent.wrapping_add(self.st.cycles);
            self.room = self.room.min(used.saturating_add(at.saturating_sub(here)));
        }
    }

    /// The hart has just gone to sleep: ask the scheduler whether this
    /// stretch has to end here (`core::sched::Stops::park`), which it does
    /// when a coupled hart that could wake this one has yet to take its turn.
    #[cold]
    #[inline(never)]
    fn park(&mut self) {
        let Some(stops) = self.stops else {
            return;
        };
        let here = self.here();
        if let Some(at) = stops.park(here) {
            let used = self.spent.wrapping_add(self.st.cycles);
            self.room = self.room.min(used.saturating_add(at.saturating_sub(here)));
        }
    }

    /// The interrupt-pending register as this hart computes it.
    ///
    /// The lines' word, except that on a hart with an Xh3irq controller
    /// `meip` is the controller's output rather than a wire: asserted while
    /// an external interrupt is pending, enabled, and of priority at least
    /// `meicontext.preempt` (RP2350 datasheet, `MIP`).
    #[inline]
    pub(super) fn mip(&self) -> u64 {
        let pending = self.lines.pending();
        if !self.cfg.ext.xh3irq {
            return pending;
        }
        let pending = pending & !irq::MEI;
        if self.st.csrs.meip(self.lines.irq()) {
            pending | irq::MEI
        } else {
            pending
        }
    }

    /// Whether the hart is asleep with nothing in sight that ends the sleep:
    /// no interrupt both pending and enabled, and for an `h3.block` no
    /// unblock latched.
    #[inline]
    pub(super) fn sleeping(&self) -> bool {
        (self.st.wfi || self.st.blocked)
            && self.mip() & self.st.csrs.mie == 0
            && !(self.st.blocked && self.st.unblocked)
    }

    /// Lend this borrow the hart's decode memo ([`isa::DecodeCache`]).
    ///
    /// A builder for the reason [`Exec::with_spin`] is one. A borrow without
    /// it decodes from the tables every time, which is the same answer.
    pub(super) fn with_decode(mut self, decode: &'a mut isa::DecodeCache) -> Exec<'a> {
        self.decode = Some(decode);
        self
    }

    /// Lend this borrow the scheduler's wiring: the cursor this hart
    /// publishes its bus-access counter into as it runs, and the platform
    /// timer it answers `time` from.
    ///
    /// The scheduler converts what is published into every lazily advanced
    /// device's own domain, so a guest load of a timer is answered at the
    /// instant the load happens rather than at the instant the quantum began
    /// (`ROADMAP.md` §4.2, `core::sched::TickCursor`); the same conversion at
    /// this hart's own position is what a read of `time` uses
    /// ([`Exec::refresh_time`]).
    pub(super) fn with_timing(mut self, timing: &'a Timing) -> Exec<'a> {
        self.timing = timing;
        self
    }

    /// Lend this borrow the hart's spin detector state (`core::spin`).
    ///
    /// A builder rather than an eighth constructor argument, for the same
    /// reason [`Exec::with_cursor`] is one: it is wiring the session owns and
    /// the interpreter merely borrows, and the helpers that build an `Exec` to
    /// ask it one question do not have one.
    pub(super) fn with_spin(mut self, spin: &'a mut Watch) -> Exec<'a> {
        self.spin = Some(spin);
        self
    }

    /// Lend this borrow the hart's idle-loop tracker (`core::idle`), which
    /// the accesses and the traps of the steps it makes are reported to.
    pub(super) fn with_idle(mut self, idle: &'a mut idle::Tracker<IdleSnap>) -> Exec<'a> {
        self.idle = Some(idle);
        self
    }

    /// The idle-loop tracker, while it is recording an iteration.
    #[inline]
    fn idle_recording(&mut self) -> Option<&mut idle::Tracker<IdleSnap>> {
        self.idle.as_deref_mut().filter(|t| t.recording())
    }

    /// Tell the idle-loop tracker that something outside the register file
    /// moved: this iteration is no fixed point.
    #[inline]
    fn idle_taint(&mut self) {
        if let Some(t) = self.idle_recording() {
            t.taint();
        }
    }

    /// Tell the idle-loop tracker about the step just made, from `before`,
    /// charging `n` cycles; whether the hart now sits at the head of a
    /// confirmed idle loop.
    pub(super) fn idle_step(&mut self, before: u64, n: u64) -> bool {
        let Some(t) = self.idle.as_deref_mut() else {
            return false;
        };
        let st = &*self.st;
        t.step(before, st.pc, n, || st.idle_snap(), self.space)
    }

    /// Tell the cursor where this hart has got to, immediately before an
    /// access leaves for the address space.
    ///
    /// # Why here, and not in `Exec::charge`
    ///
    /// The three engines must be indistinguishable to the guest, cycle counts
    /// included (`ROADMAP.md` §0), so a *published position a device can read*
    /// has to be published at points every engine reaches. The interpreter
    /// steps an instruction at a time and a translated block runs up to
    /// `lift::MAX_INSNS` of them, so publishing per step or per block would
    /// hand a mid-block load of `mtime` a different answer under `interp` than
    /// under `jit` — a divergence in guest-visible state, not a resolution
    /// nit.
    ///
    /// This point is engine-independent by construction: every access that
    /// reaches a *device* goes through [`Exec::read_at`] or
    /// [`Exec::write_once`] under every engine, because the compiled fast path
    /// covers plain RAM and nothing else (`engine::FastMem`). The value
    /// published is `State::cycles`, which the differential tests already
    /// assert is identical across engines at every instruction boundary — so
    /// the *value* a device reads at a given access is identical too.
    ///
    /// # And an inlined access publishes too
    ///
    /// This used to end *"the inlined RAM accesses that skip this publish
    /// nothing, which costs nothing: no lazily advanced device sits behind
    /// them"*. The first clause is true and the second does not follow from it,
    /// which is where the argument stopped: `TickCursor::set` compares the
    /// position against `CursorInner::deadline` — *"the first tick at which
    /// some lazily-advanced device has an event of its own"* — and calls
    /// `TickCursor::reach`, which syncs **every** such device and lets it drive
    /// its wires. So what a publication advances is not the device the access
    /// reached; it is the whole machine, and what advances it is the tick count
    /// crossing a deadline.
    ///
    /// A block whose accesses are all served inline therefore stood still as
    /// far as the CLINT was concerned, and `mtimecmp`'s edge arrived at the
    /// next access a plan did not cover instead of at its own tick. Measured
    /// on `FAR_LOOP` under `jit-host`: over one 4 000-tick round the
    /// interpreter published 4 001 and the translated hart **14** — and 14
    /// again after eight rounds, because once the shadow is warm nothing in
    /// that loop leaves the fast path at all.
    /// `cpu::x86::engine` found the same hole on a real kernel;
    /// `engine::FastMem` is where this core's inlined path publishes.
    #[inline]
    pub(super) fn publish_position(&self) {
        if let Some(cursor) = &self.timing.cursor {
            cursor.set(self.here());
        }
    }

    /// Execute one instruction, or take one trap.
    ///
    /// Returns the bus accesses charged, which is never zero: even a stalled
    /// `WFI` charges one, so a scheduler always makes progress.
    pub(super) fn step(&mut self) -> u64 {
        let mip = self.mip();
        if let Some(code) = self.interrupt_in(mip) {
            // Taking the trap *is* the end of a `WFI`: Volume II, "Wait for
            // Interrupt", "the interrupt trap will be taken on the following
            // instruction, i.e., execution resumes in the trap handler". Left
            // set, the stall was re-examined at the handler's first
            // instruction — and a line that had dropped by then (two harts
            // asleep on one PLIC source, and the other claimed it) put the
            // hart back to sleep *inside its handler*.
            self.st.wfi = false;
            self.end_block();
            self.this_pc = self.st.pc;
            self.enter_trap(Trap::bare(code), true);
            self.st.pc = self.next_pc;
            return self.used.max(1);
        }
        if self.st.wfi || self.st.blocked {
            // Volume II: the stall ends when an enabled interrupt becomes
            // pending. It is also architecturally legal to wake for any other
            // reason, but waking only on an interrupt is the behaviour a guest
            // can actually reason about. An `h3.block` ends on an unblock
            // signal as well.
            if mip & self.st.csrs.mie == 0 && !(self.st.blocked && self.st.unblocked) {
                self.charge();
                return self.used;
            }
            self.st.wfi = false;
            self.end_block();
        }

        self.paid = false;
        if self.h3 {
            self.present_privilege();
        }
        self.this_pc = self.st.pc;
        self.next_pc = self.st.pc;
        match self.execute() {
            Ok(()) => {
                if self.st.csrs.mcountinhibit & 0b100 == 0 && !self.wrote_instret {
                    self.st.csrs.minstret = self.st.csrs.minstret.wrapping_add(1);
                }
                self.st.pc = self.cfg.xlen.trunc(self.next_pc);
            }
            Err(trap) => match self.exit_for(&trap) {
                Some(exit) => {
                    // `resume_pc` is the whole convention: a syscall resumes
                    // past the instruction, a fault re-executes it. `next_pc`
                    // already points past, because `execute` set it before it
                    // decoded (`core::exec`).
                    self.st.pc = self.cfg.xlen.trunc(exit.resume_pc());
                    self.exit = Some(exit);
                }
                None => {
                    self.enter_trap(trap, false);
                    self.st.pc = self.next_pc;
                }
            },
        }
        self.used.max(1)
    }

    /// Put this instruction's privilege on the bus, as an RP2350's Hazard3
    /// does: "SIO has internal banking over Secure/Non-secure bus
    /// attribution, which is mapped onto Machine and User modes" (datasheet
    /// §3.8.8.1, §10.6.2) — an M-mode access is Secure and privileged, a
    /// U-mode one neither, which is what `rp.accessctrl` judges a write by.
    /// A load or store under `mstatus.MPRV` carries `MPP`'s ("the privilege
    /// level asserted on the system bus alongside the load/store address",
    /// `MSTATUS`); a fetch never does.
    ///
    /// The attributes are a function of the privilege mode and of
    /// `mstatus.MPRV` and `MPP`, which almost never move between two
    /// instructions, so they are worked out when those have changed and
    /// otherwise left as they stand.
    #[inline]
    fn present_privilege(&mut self) {
        // `MPRV` and `MPP` are bits 17 and 12:11; the mode takes bits 1:0.
        let key =
            (self.st.csrs.mstatus & (status::MPRV | status::MPP)) | self.st.csrs.priv_mode.bits();
        if key == self.presented {
            return;
        }
        self.presented = key;
        let fetch = self.st.csrs.priv_mode == Priv::Machine;
        let data = self.effective_priv(Access::Load) == Priv::Machine;
        self.attrs = self.attrs.with_secure(fetch).with_privileged(fetch);
        self.data_attrs = self.attrs.with_secure(data).with_privileged(data);
    }

    /// An `h3.block` stops stalling. The unblock latch goes with it whatever
    /// ended the stall: it is cleared as the stall is released, so that the
    /// signal which woke a block does not also let the next one through
    /// (`hazard3_power_ctrl.v`).
    #[inline]
    fn end_block(&mut self) {
        if self.st.blocked {
            self.st.blocked = false;
            self.st.unblocked = false;
        }
    }

    /// Take the exit this step produced, if it produced one.
    pub(super) fn take_exit(&mut self) -> Option<Exit> {
        self.exit.take()
    }

    /// Whether `trap` should leave the hart rather than vector into the guest,
    /// and as what.
    ///
    /// Volume II's exception codes carry more than a generic consumer can use,
    /// so the mapping keeps both: [`Exit::detail`] is the `mcause` code
    /// verbatim, and [`Exit::access`] is the architecture-independent half a
    /// demand-paging consumer branches on.
    pub(super) fn exit_for(&self, trap: &Trap) -> Option<Exit> {
        let (reason, access) = match trap.cause {
            cause::ECALL_U | cause::ECALL_S | cause::ECALL_M => {
                (ExitReason::SYSCALL, ExitAccess::None)
            }
            cause::BREAKPOINT => (ExitReason::BREAKPOINT, ExitAccess::None),
            cause::ILLEGAL_INSN => (ExitReason::FAULT, ExitAccess::None),
            cause::INSN_MISALIGNED | cause::INSN_ACCESS | cause::INSN_PAGE_FAULT => {
                (ExitReason::FAULT, ExitAccess::Execute)
            }
            cause::LOAD_MISALIGNED | cause::LOAD_ACCESS | cause::LOAD_PAGE_FAULT => {
                (ExitReason::FAULT, ExitAccess::Read)
            }
            cause::STORE_MISALIGNED | cause::STORE_ACCESS | cause::STORE_PAGE_FAULT => {
                (ExitReason::FAULT, ExitAccess::Write)
            }
            _ => return None,
        };
        if !self.exits.contains(reason) {
            return None;
        }
        // `next_pc` is one past the instruction for everything that got as far
        // as decoding; a fetch fault never set it, and reports length zero
        // rather than a made-up one.
        let len = self.next_pc.wrapping_sub(self.this_pc);
        let len = if len <= 4 { len as u8 } else { 0 };
        let exit = Exit::new(reason, self.this_pc, len).with_detail(trap.cause);
        // `stval` is an address only for the faults that have one. For an
        // illegal instruction it is the encoding, and reporting that as an
        // address would be worse than reporting nothing.
        Some(match access {
            ExitAccess::None => exit,
            _ => exit.with_access(trap.tval, access),
        })
    }

    // -----------------------------------------------------------------
    // The clock: one access, one cycle
    // -----------------------------------------------------------------

    /// Charge one bus access.
    #[inline]
    pub(super) fn charge(&mut self) {
        self.charge_n(1);
    }

    /// Charge `ticks` bus accesses at once.
    ///
    /// The scaled form of [`Exec::charge`], and the `mcountinhibit` test is
    /// read **once** rather than once per tick: nothing between two ticks of
    /// one charge can write that CSR, because a charge is a single call with
    /// no guest instruction inside it and nothing else runs inside one. The
    /// loop this replaces in [`IrHost::charge`](crate::ir::IrHost::charge) ran
    /// two additions, that test and a third addition per tick, for a static
    /// column `lift` makes one or two. `cpu::x86::engine`'s `charge` already
    /// had the scaled form. Guest-visible state is identical by construction:
    /// `charge` is this with `ticks == 1`.
    #[inline]
    pub(super) fn charge_n(&mut self, ticks: u64) {
        self.used += ticks;
        self.st.cycles = self.st.cycles.wrapping_add(ticks);
        if self.st.csrs.mcountinhibit & 1 == 0 {
            self.st.csrs.mcycle = self.st.csrs.mcycle.wrapping_add(ticks);
        }
    }

    // -----------------------------------------------------------------
    // Registers
    // -----------------------------------------------------------------

    /// Read an integer register. `x0` reads as zero.
    #[inline]
    fn x(&self, i: u32) -> u64 {
        self.st.x[i as usize]
    }

    /// Write an integer register, sign-extended to the configured width.
    ///
    /// Writes to `x0` are discarded rather than written and masked back:
    /// keeping the slot zero means every read is unconditional.
    #[inline]
    fn set_x(&mut self, i: u32, value: u64) {
        if i != 0 {
            self.st.x[i as usize] = self.cfg.xlen.sext(value);
        }
    }

    /// Read a double-precision register.
    #[inline]
    fn f(&self, i: u32) -> u64 {
        self.st.f[i as usize]
    }

    /// Write a double-precision register, marking the FP state dirty.
    #[inline]
    fn set_f(&mut self, i: u32, value: u64) {
        self.st.f[i as usize] = value;
        self.st.csrs.dirty_fp();
    }

    /// Read a single-precision register, honouring the NaN box.
    ///
    /// Volume I, "NaN Boxing of Narrower Values": a single-precision value in
    /// a double-precision register is valid only when the upper 32 bits are
    /// all ones. Anything else is *not* the number it looks like — it is
    /// interpreted as the canonical NaN, so a program that stores a double and
    /// reads it back as a float gets a NaN rather than nonsense.
    #[inline]
    fn fs(&self, i: u32) -> u64 {
        let v = self.st.f[i as usize];
        if v >> 32 == 0xffff_ffff {
            v & 0xffff_ffff
        } else {
            B32::QUIET_NAN
        }
    }

    /// Write a single-precision register, NaN-boxing it.
    #[inline]
    fn set_fs(&mut self, i: u32, value: u64) {
        self.set_f(i, 0xffff_ffff_0000_0000 | (value & 0xffff_ffff));
    }

    /// Accumulate floating-point exception flags into `fcsr`.
    ///
    /// The shared arithmetic reports the five IEEE exceptions in the standard's
    /// own order; `fcsr.fflags` has its own, so the translation is
    /// [`Flags::to_fcsr`] rather than a cast.
    #[inline]
    fn raise(&mut self, flags: Flags) {
        if !flags.is_empty() {
            self.st.csrs.fcsr |= u64::from(flags.to_fcsr());
            self.st.csrs.dirty_fp();
        }
    }

    // -----------------------------------------------------------------
    // Memory
    // -----------------------------------------------------------------

    /// The privilege an ordinary load or store is checked against.
    ///
    /// Volume II: `mstatus.MPRV` makes M-mode loads and stores — but never
    /// instruction fetches — use `MPP`'s privilege instead of the current one,
    /// which is how machine-mode firmware reaches a supervisor's address
    /// space.
    fn effective_priv(&self, kind: Access) -> Priv {
        if kind != Access::Fetch
            && self.st.csrs.priv_mode == Priv::Machine
            && self.st.csrs.mstatus & status::MPRV != 0
        {
            Priv::from_bits((self.st.csrs.mstatus & status::MPP) >> status::MPP_SHIFT)
                .unwrap_or(Priv::Machine)
        } else {
            self.st.csrs.priv_mode
        }
    }

    /// Which cause a translation failure raises for this access type.
    fn fault_cause(kind: Access, fault: mmu::Fault) -> u64 {
        match (kind, fault) {
            (Access::Fetch, mmu::Fault::Page) => cause::INSN_PAGE_FAULT,
            (Access::Fetch, mmu::Fault::Access) => cause::INSN_ACCESS,
            (Access::Load, mmu::Fault::Page) => cause::LOAD_PAGE_FAULT,
            (Access::Load, mmu::Fault::Access) => cause::LOAD_ACCESS,
            (Access::Store, mmu::Fault::Page) => cause::STORE_PAGE_FAULT,
            (Access::Store, mmu::Fault::Access) => cause::STORE_ACCESS,
        }
    }

    /// Translate one virtual address, consulting and filling the TLB.
    pub(super) fn translate(&mut self, vaddr: u64, kind: Access, len: u64) -> Result<u64, Trap> {
        let mode = self.effective_priv(kind);
        let phys = if mmu::translation_active(&self.st.csrs, mode) {
            let vpn = vaddr >> mmu::PAGE_BITS;
            let asid = mmu::asid(&self.st.csrs);
            let generation = self.st.csrs.translation_gen;
            if let Some(base) = self.tlb.lookup(kind, vpn, asid, mode, generation) {
                base | (vaddr & PAGE_MASK)
            } else {
                let mut walker = Walker {
                    space: self.space,
                    attrs: self.attrs,
                    accesses: 0,
                };
                let result = mmu::translate(&self.st.csrs, &mut walker, vaddr, kind, mode);
                for _ in 0..walker.accesses {
                    self.charge();
                }
                let phys = result.map_err(|f| Trap {
                    cause: Self::fault_cause(kind, f),
                    tval: vaddr,
                })?;
                self.tlb
                    .insert(kind, vpn, asid, mode, generation, phys & !PAGE_MASK);
                // The insert above has just replaced whatever this slot held,
                // so the shadow's matching slot is replaced here and nowhere
                // else. That is the lockstep the compiled fast path's single
                // tick depends on: a shadow entry left behind by an eviction
                // would promise a hit this TLB no longer has, and the walk it
                // skipped is a walk the interpreter charges for.
                #[cfg(feature = "jit")]
                self.refresh_shadow(kind, vaddr, phys, mode, true);
                phys
            }
        } else {
            // Bare mode consults no entry and charges no walk, so there is no
            // eviction to be in lockstep with: the shadow is filled on demand
            // and the only cost a hit skips is the flat-view lookup.
            #[cfg(feature = "jit")]
            self.refresh_shadow(kind, vaddr, vaddr, mode, false);
            vaddr
        };
        // PMP applies to physical addresses in every mode, and a region may be
        // smaller than a page, so it is checked per access rather than cached
        // alongside the translation. The check goes through the TLB's span
        // memo — same answer, without rescanning sixteen entries per access.
        if !self.tlb.pmp_allows(&self.st.csrs, phys, len, kind, mode) {
            return Err(Trap {
                cause: Self::fault_cause(kind, mmu::Fault::Access),
                tval: vaddr,
            });
        }
        Ok(phys)
    }

    /// Write the shadow's slot for this page, so a compiled access may serve
    /// it.
    ///
    /// Loads and stores — the backend inlines nothing else
    /// (`jit::x86::compile`, `Compiler::inlinable`) — and always a *write*,
    /// never a skip, on the paged path, because the caller has just evicted the
    /// matching slot of the hart's own TLB.
    ///
    /// The two sets are filled by the same code and are not interchangeable.
    /// A store entry exists only because a walk **for a store** succeeded,
    /// which is what makes three things true that a compiled store then does
    /// not repeat: the PTE's `W` bit was checked, its dirty bit was set by that
    /// walk (`mmu::translate`), and PMP was asked about stores rather than
    /// loads. Filling the store set from a load's walk would lose all three.
    ///
    /// Three things decide what is written, and each is a case where an
    /// inlined load would otherwise answer differently from
    /// [`Exec::read_once`]:
    ///
    /// * **PMP.** The compiled path does not check it. A page PMP does not
    ///   answer uniformly over cannot be cached at all, and one it refuses
    ///   outright is remembered as slow rather than left to be re-resolved.
    /// * **The topology and the guest's own fence.** Both ride in
    ///   [`jit::Epoch`](crate::jit::Epoch) and are read live here, so a fill
    ///   never lands in a table that is stale in either — which matters
    ///   because a hart is reachable through paths that never enter the
    ///   dispatcher at all, `Hart::step` among them.
    /// * **What is behind the page.** `jit::Tlb::fill` decides that, and its
    ///   conditions are the ones a hit has to satisfy to be indistinguishable
    ///   from the slow path.
    #[cfg(feature = "jit")]
    fn refresh_shadow(
        &mut self,
        kind: Access,
        vaddr: u64,
        phys: u64,
        mode: Priv,
        translating: bool,
    ) {
        use crate::ir::AccessKind;
        let set = match kind {
            Access::Load => AccessKind::Load,
            Access::Store => AccessKind::Store,
            // A fetch is never inlined, so a fetch entry would be a fill
            // nothing reads.
            Access::Fetch => return,
        };
        let Exec { st, tlb, .. } = self;
        let Some(shadow) = tlb.shadow_mut() else {
            return;
        };
        let epoch = crate::jit::Epoch {
            topology: shadow.topology_generation(),
            translation: st.csrs.translation_gen,
        };
        shadow.sync(epoch);
        let ctx = crate::jit::Context {
            level: mode.bits() as u8,
            translating,
        };
        // Bare mode reaches this on every access rather than on a miss, so the
        // flat-view probe a fill costs is asked for only when there is nothing
        // here yet. A page already remembered as uncacheable counts as here.
        if !translating && shadow.caches(set, vaddr, ctx) {
            return;
        }
        if mmu::pmp_page_uniform(&st.csrs, phys & !PAGE_MASK, kind, mode) {
            shadow.fill(set, vaddr, phys, ctx);
        } else {
            shadow.refuse(set, vaddr, ctx);
        }
    }

    /// Whether PMP lets this hart fetch the two bytes at physical `phys`.
    ///
    /// The last thing [`Exec::translate`] asks about an instruction fetch,
    /// alone: the same call, through the same span memo, for the parcel's
    /// width and the current privilege mode — a fetch is never subject to
    /// `MPRV`. What `engine`'s shortcut for a block boundary on an
    /// already-translated page still owes, because PMP is decided per access
    /// rather than per page.
    #[cfg(all(feature = "cpu-riscv-lift", feature = "jit"))]
    #[inline]
    pub(super) fn pmp_allows_fetch(&mut self, phys: u64) -> bool {
        let mode = self.st.csrs.priv_mode;
        self.tlb
            .pmp_allows(&self.st.csrs, phys, 2, Access::Fetch, mode)
    }

    /// The world this hart's accesses happen in, as the shadow tags them.
    ///
    /// Read at a block boundary by `engine::Host::load_plan` and
    /// `store_plan`, which is also where the shadow is resynchronised — so the
    /// tag a block compares against is the one the table is currently filling
    /// with.
    ///
    /// `kind` selects the set; the context is the same for both, because
    /// `effective_priv` distinguishes a fetch from everything else and nothing
    /// finer.
    #[cfg(all(feature = "cpu-riscv-lift", feature = "jit"))]
    pub(super) fn mem_plan(&mut self, kind: Access) -> Option<crate::jit::MemPlan> {
        use crate::ir::AccessKind;
        let set = match kind {
            Access::Load => AccessKind::Load,
            Access::Store => AccessKind::Store,
            Access::Fetch => AccessKind::Fetch,
        };
        let mode = self.effective_priv(kind);
        let translating = mmu::translation_active(&self.st.csrs, mode);
        let ctx = crate::jit::Context {
            level: mode.bits() as u8,
            translating,
        };
        let Exec { st, tlb, .. } = self;
        let shadow = tlb.shadow_mut()?;
        let epoch = crate::jit::Epoch {
            topology: shadow.topology_generation(),
            translation: st.csrs.translation_gen,
        };
        shadow.sync(epoch);
        Some(shadow.plan(set, ctx))
    }

    /// [`Exec::mem_plan`] for a load and for a store, in that order, with the
    /// one resynchronisation the pair needs rather than the two it was
    /// getting.
    ///
    /// One context for both, and that is `effective_priv`'s doing rather than
    /// an assumption made here: it distinguishes a fetch from everything
    /// else and nothing finer, so under `MPRV` a load and a store are
    /// redirected to the same privilege.
    #[cfg(all(feature = "cpu-riscv-lift", feature = "jit"))]
    pub(super) fn mem_plans(&mut self) -> Option<(crate::jit::MemPlan, crate::jit::MemPlan)> {
        let mode = self.effective_priv(Access::Load);
        debug_assert_eq!(mode, self.effective_priv(Access::Store));
        let translating = mmu::translation_active(&self.st.csrs, mode);
        let ctx = crate::jit::Context {
            level: mode.bits() as u8,
            translating,
        };
        let Exec { st, tlb, .. } = self;
        let shadow = tlb.shadow_mut()?;
        let epoch = crate::jit::Epoch {
            topology: shadow.topology_generation(),
            translation: st.csrs.translation_gen,
        };
        shadow.sync(epoch);
        Some(shadow.plans(ctx))
    }

    /// Pay what a store the backend served itself still owes.
    ///
    /// `jit::x86` moved `bytes` bytes into guest RAM through the host address
    /// the shadow's store entry carries, and did nothing else. This is
    /// everything `Exec::write_once` does apart from moving them, in the same
    /// order the guest could observe it in:
    ///
    /// * **the reservation**, broken by a store into it — the rule
    ///   [`Exec::store`] applies before the write, applied after it here, which
    ///   is unobservable because nothing runs in between and a `sc` is a
    ///   separate guest instruction;
    /// * **one tick**, because one bus access is one cycle and the walk was
    ///   charged when the entry was filled;
    /// * **the live position**, for the whole of the reason
    ///   [`Exec::publish_position`] gives: a lazily-advanced device's own event
    ///   is delivered by a publication and by nothing else, so a block that
    ///   only ever stores inline stands still as far as the CLINT is concerned;
    /// * **the `RamStore`'s dirty bitmap and the guest-physical dirty log**,
    ///   which `jit::Tlb::note_fast_store` marks and reports — the first is the
    ///   only record a framebuffer refresh or a snapshot has, and the second is
    ///   what invalidates a translation of a page the guest just rewrote.
    ///
    /// # Panics
    ///
    /// Never on a guest condition. A shadow entry that does not resolve to RAM
    /// cannot have been used by generated code, which found a host address in
    /// it one instruction earlier; reaching that arm is a code-generation bug
    /// and losing the dirty page silently would hide it.
    #[cfg(all(feature = "cpu-riscv-lift", feature = "jit"))]
    pub(super) fn note_fast_store(&mut self, vaddr: u64, bytes: u64) {
        if let Some(reserved) = self.st.reservation
            && reserved >> 3 == vaddr >> 3
        {
            self.st.reservation = None;
        }
        self.charge();
        self.publish_position();
        let phys = self
            .tlb
            .shadow_mut()
            .and_then(|shadow| shadow.note_fast_store(vaddr, bytes));
        let Some(phys) = phys else {
            debug_assert!(false, "an inlined store used an entry that holds no RAM");
            return;
        };
        // The **global** monitor, which an inlined store would otherwise walk
        // straight past: it is broken by `SpaceView::write_span` and this store
        // never went through one. A sibling's reservation surviving a store
        // because the store happened to be compiled is the same defect in a
        // faster wrapper, and 99.8% of this core's stores are compiled.
        self.space.monitor().note_store(phys, bytes);
        self.note_write(phys);
    }

    /// One read that does not cross a page boundary.
    fn read_once(&mut self, vaddr: u64, width: Width, kind: Access) -> Result<u64, Trap> {
        let phys = self.translate(vaddr, kind, width.bytes())?;
        self.read_at(vaddr, phys, width, kind)
    }

    /// The second half of [`Exec::read_once`], with the translation already in
    /// hand.
    ///
    /// Split out for [`Exec::reserve_then_read`], which has to claim the
    /// granule *between* the translation and the read — the global monitor is
    /// keyed on the physical address, because two harts contending for one
    /// lock reach it through their own page tables and a virtual key would not
    /// collide. Translating a second time instead would charge a second walk
    /// on a TLB miss.
    fn read_at(&mut self, vaddr: u64, phys: u64, width: Width, kind: Access) -> Result<u64, Trap> {
        if !self.paid {
            self.charge();
            // A Hazard3 instruction's one cycle is its fetch; what it reads
            // and writes after that is free (see the module documentation).
            self.paid = self.h3;
        }
        // The bus is told which of the two reasons for reading this is, so a
        // mapping without `Perms::EXEC` refuses a fetch and answers a load.
        // A fetch publishes only where it may reach a device
        // ([`Exec::read_fetched`]).
        let read = match kind {
            Access::Fetch => self.read_fetched(phys, width),
            _ => {
                self.publish_position();
                self.tlb.read_phys(self.space, phys, width, self.data_attrs)
            }
        };
        self.settle();
        match read {
            Ok(v) => Ok(v),
            Err(_) => {
                // A refused access is a bus fault, which RISC-V *does* have a
                // way to report — unlike the 6502, where it can only be open
                // bus. So it becomes an access-fault exception and the guest
                // gets to decide.
                self.st.faults = self.st.faults.wrapping_add(1);
                Err(Trap {
                    cause: Self::fault_cause(kind, mmu::Fault::Access),
                    tval: vaddr,
                })
            }
        }
    }

    /// [`Exec::write_once`] for an AMO: everything it does, with the store
    /// made as **one host atomic read-modify-write** of `apply` where the
    /// word is plain RAM (`SpaceView::update_ram`), returning the value the
    /// word held; elsewhere `value` is stored as `write_once` stores it, and
    /// `None` comes back.
    ///
    /// The bus lock the AMO holds excludes the other harts' AMOs and not
    /// their plain stores. Read, then written, an `AMOSWAP` on a spinlock
    /// that a sibling released with `sw zero` in between wrote the lock taken
    /// again over the release, and nobody ever freed it: under `parallel`
    /// threading, `rp2350a-riscv`'s pico-sdk queue stopped there.
    fn write_amo(
        &mut self,
        vaddr: u64,
        width: Width,
        value: u64,
        apply: impl FnMut(u64) -> u64,
    ) -> Result<Option<u64>, Trap> {
        let phys = self.translate(vaddr, Access::Store, width.bytes())?;
        let space = self.space;
        if let Some(t) = self.idle.as_deref_mut()
            && t.watching_stores()
        {
            let kind = space.store_kind(phys, width);
            t.store(phys, width.bytes() as u8, kind, space);
        }
        if !self.paid {
            self.charge();
        }
        self.publish_position();
        let atomic = space
            .try_view()
            .and_then(|view| view.update_ram(phys, width, apply));
        let wrote = match atomic {
            Some(done) => done.map(Some),
            None => space
                .write(phys, width, value, self.data_attrs)
                .map(|()| None),
        };
        self.settle();
        match wrote {
            Ok(old) => {
                self.note_write(phys);
                Ok(old)
            }
            Err(_) => {
                self.st.faults = self.st.faults.wrapping_add(1);
                Err(Trap {
                    cause: cause::STORE_ACCESS,
                    tval: vaddr,
                })
            }
        }
    }

    /// One write that does not cross a page boundary.
    fn write_once(&mut self, vaddr: u64, width: Width, value: u64) -> Result<(), Trap> {
        let phys = self.translate(vaddr, Access::Store, width.bytes())?;
        let space = self.space;
        if let Some(t) = self.idle.as_deref_mut()
            && t.watching_stores()
        {
            let kind = space.store_kind(phys, width);
            t.store(phys, width.bytes() as u8, kind, space);
        }
        if !self.paid {
            self.charge();
        }
        self.publish_position();
        let wrote = self
            .tlb
            .write_phys(space, phys, width, value, self.data_attrs);
        self.settle();
        match wrote {
            Ok(()) => {
                self.note_write(phys);
                Ok(())
            }
            Err(_) => {
                self.st.faults = self.st.faults.wrapping_add(1);
                Err(Trap {
                    cause: cause::STORE_ACCESS,
                    tval: vaddr,
                })
            }
        }
    }

    /// Reserve the word at virtual `vaddr`, whose translation is `phys`.
    ///
    /// Both monitors at once: the local one holds the virtual address an `SC`
    /// compares, the global one the physical granule a sibling's store has to
    /// break. Volume I's reservation set must contain at least the naturally
    /// aligned `XLEN`-bit word the `LR` read, which is the eight bytes
    /// `MIN_GRANULE_SHIFT` names.
    fn take_reservation(&mut self, vaddr: u64, phys: u64) {
        self.st.reservation = Some(vaddr);
        if let Some(monitor) = self.monitor {
            monitor.reserve(phys);
        }
    }

    /// An `LR`'s read, with the granule claimed **before** the bytes are
    /// fetched rather than after they come back.
    ///
    /// # Why the order matters
    ///
    /// The reservation set exists to answer "has anything written this word
    /// since I loaded it", and the word the `LR` loads is inside that set. A
    /// claim taken after the read cannot answer it for the load's own bytes: a
    /// sibling that stores in between clears no slot, because this hart's slot
    /// is not live yet, and the `SC` that follows commits against a value that
    /// is already stale. Claiming first makes
    /// [`ExclusiveMonitor`](crate::core::space::ExclusiveMonitor)'s own promise
    /// true of the load itself.
    ///
    /// This is necessary and it is not sufficient — the claim still lands after
    /// a sibling *already inside* its own committing `SC` has looked, which is
    /// why the caller holds [`Exec::lock_bus`] across both. Neither replaces
    /// the other.
    ///
    /// # What it changes on a fault
    ///
    /// An `LR` that translates and then takes a bus fault now leaves the
    /// reservation **cleared** rather than whatever stood before. Volume I
    /// licenses that outright: an `SC` may fail for reasons other than a
    /// store to the reservation set, and a guest's retry loop absorbs it. The
    /// alternative does not exist — leaving the *new* reservation standing
    /// after a read that never happened would let a later `SC` commit against
    /// a word this hart never loaded.
    fn reserve_then_read(&mut self, vaddr: u64, width: Width) -> Result<u64, Trap> {
        let phys = self.translate(vaddr, Access::Load, width.bytes())?;
        self.take_reservation(vaddr, phys);
        match self.read_at(vaddr, phys, width, Access::Load) {
            Ok(value) => Ok(value),
            Err(trap) => {
                self.drop_reservation();
                Err(trap)
            }
        }
    }

    /// Take the address space's bus lock for the rest of this instruction.
    ///
    /// # Which instructions take it, and why the monitor is not enough
    ///
    /// The `A` extension's two shapes need different things and both end up
    /// here.
    ///
    /// An **AMO** is pessimistic and unconditional. Volume I: the instruction
    /// "atomically" loads, applies the operator and stores the result — there
    /// is no status register with which to report a failure and no retry loop
    /// in the guest to catch one. Built on a reservation, which Volume I
    /// licenses to fail spuriously, an `amoadd.w` would not go round again; it
    /// would return and store a wrong answer. So the primitive has to be an
    /// exclusion held across the read and the write, which is what
    /// [`BusLock`](crate::core::space::BusLock) is and what the monitor
    /// deliberately is not.
    ///
    /// **`LR`/`SC`** is optimistic and does have a retry loop, so the monitor
    /// answers the architectural question. What it cannot answer is a question
    /// about this emulator: consulting the monitor and storing are two acts
    /// here, and so are claiming the granule and reading it. RVWMO's atomicity
    /// axiom forbids a store from another hart between an `LR`'s load and its
    /// paired `SC`'s store; two harts that both *ask* before either *stores*
    /// both see their reservation holding and both commit, which is that
    /// forbidden store. The bus lock is what makes each half one act.
    ///
    /// # The span is the whole instruction
    ///
    /// Taken before the instruction issues any data access and released when
    /// it ends, which is the invariant `BusLock`'s rank argument rests on —
    /// nothing below `LockRank::BUS_LOCK` is held at the moment it is taken,
    /// so the inversion the ladder exists to forbid has no second half. It is
    /// also why the guard is not opened around the read and the write
    /// separately: a bus lock fences at *both* ends, so a narrower guard would
    /// put the barrier inside the instruction it is meant to bracket.
    ///
    /// # What it does not cost: the eventuality guarantee
    ///
    /// Volume I promises a *constrained* `LR`/`SC` sequence eventual success,
    /// which is the one place a lock on the pair could do architectural harm.
    /// It does not, because nothing here changes when an `SC` fails: it fails
    /// exactly when something wrote the reservation set, as before. What the
    /// lock adds is exclusion between the two accesses of one instruction, and
    /// it is released before the instruction ends, so no hart can hold it
    /// across another hart's retry. The failure mode the guarantee is written
    /// against is a reservation set too *large* — unrelated traffic on the same
    /// cache line failing the sequence forever — which is why
    /// `RESERVATION_SHIFT` reserves exactly the word and says so.
    ///
    /// # `aq` and `rl`
    ///
    /// Nothing in this file reads them, and the two fences the guard carries
    /// are why: a `SeqCst` fence ahead of the read is earlier than `rl` asks
    /// for and one after the write is later than `aq` asks for, so both are
    /// subsumed. The cost is that a *relaxed* AMO gets ordering it did not
    /// order — the same over-approximation `cpu::x86::exec` makes for every
    /// `LOCK`-prefixed instruction, and the price of using one mechanism for
    /// indivisibility rather than two.
    ///
    /// # Cost
    ///
    /// One uncontended mutex and two fences, on the `A` extension alone.
    /// Nothing on the ordinary load and store path reads it, so a board that
    /// never executes an atomic pays nothing —
    /// `docs/platforms/riscv-virt.md` has the number.
    ///
    /// The return type is `BusLockGuard<'a>` rather than one borrowed from
    /// `&self`: [`Exec::space`](Exec) is a `&'a AddressSpace`, so copying it
    /// out borrows the *space* for `'a` and leaves `self` free to be borrowed
    /// mutably underneath the guard. `cpu::x86::exec` and `cpu::arm::a64::exec`
    /// do the same and say so.
    fn lock_bus(&self) -> BusLockGuard<'a> {
        let space: &'a AddressSpace = self.space;
        space.bus_lock().acquire()
    }

    /// Whether the reservation on `vaddr` still stands in **both** monitors.
    ///
    /// A hart with no slot in the space's monitor — the `usermode` core-count
    /// ceiling, and nothing else — falls back to the local half alone, which
    /// is what every hart did before the global monitor existed.
    fn reservation_holds(&self, vaddr: u64) -> bool {
        self.st.reservation == Some(vaddr) && self.monitor.is_none_or(MonitorSlot::holds)
    }

    /// Give up the reservation, in both monitors.
    fn drop_reservation(&mut self) {
        self.st.reservation = None;
        if let Some(monitor) = self.monitor {
            monitor.clear();
        }
    }

    /// The address space's topology generation, as the space itself counts it.
    ///
    /// Read at block entry and again after every store that reaches
    /// [`IrHost::store`](crate::ir::IrHost::store), because a store to a
    /// device that remaps retires the host pointers a backend took out of the
    /// shadow TLB once for the whole block. One relaxed atomic load.
    #[cfg(all(feature = "cpu-riscv-lift", feature = "jit"))]
    pub(super) fn topology(&self) -> u64 {
        self.space.generation()
    }

    /// Whether the reset pin has latched a request nobody has folded into
    /// the state yet.
    ///
    /// The interpreter folds it in before every instruction and a translated
    /// run once, before its chain, so an access that pulsed the pin has to
    /// end the run: see `engine`'s `IrHost::store`.
    #[cfg(all(feature = "cpu-riscv-lift", feature = "jit"))]
    pub(super) fn reset_requested(&self) -> bool {
        self.lines.reset_requested()
    }

    /// Remember the guest-physical page a write landed on.
    ///
    /// De-duplicated against what is already there, because a misaligned store
    /// makes up to eight writes into at most two pages.
    #[inline]
    fn note_write(&mut self, phys: u64) {
        let page = phys & !PAGE_MASK;
        if self.wrote[..self.wrote_n as usize].contains(&page) {
            return;
        }
        if self.wrote_n < 2 {
            self.wrote[self.wrote_n as usize] = page;
            self.wrote_n += 1;
        }
    }

    /// Load `bytes` bytes, splitting a misaligned access into bytes.
    ///
    /// Volume I leaves misaligned loads and stores to the implementation:
    /// either the hardware performs them or it raises a misaligned exception.
    /// This core performs them, byte by byte, because that is what lets code
    /// written for a hart that supports them run — and each byte is translated
    /// separately, so an access straddling a page boundary faults on the half
    /// that is actually unmapped.
    pub(super) fn load(&mut self, vaddr: u64, bytes: u64) -> Result<u64, Trap> {
        let width = Width::from_bytes(bytes).ok_or(Trap::bare(cause::LOAD_ACCESS))?;
        if vaddr.is_multiple_of(bytes) {
            // `read_once` open-coded, because the spin detector wants the
            // physical address as well as the virtual one: the virtual is what
            // goes in the report, because it is the number in the listing, and
            // the physical is what the topology can put a name to
            // (`core::spin`). The misaligned path below is not watched — it is
            // eight separate byte reads, and a poll loop is not misaligned.
            let phys = self.translate(vaddr, Access::Load, bytes)?;
            let space = self.space;
            let steady = match self.idle_recording() {
                Some(t) => {
                    let steady = space.steady_read(phys, width);
                    t.load(phys, steady);
                    Some(steady)
                }
                None => None,
            };
            let value = self.read_at(vaddr, phys, width, Access::Load)?;
            if steady == Some(true)
                && let Some(t) = self.idle_recording()
            {
                t.loaded_value(phys, bytes as u8, value);
            }
            let pc = self.this_pc;
            if let Some(watch) = self.spin.as_deref_mut() {
                watch.load(space, pc, vaddr, phys, value);
            }
            return Ok(value);
        }
        if !self.cfg.misaligned {
            return Err(Trap {
                cause: cause::LOAD_MISALIGNED,
                tval: vaddr,
            });
        }
        // Byte by byte, unwatched: no idle loop is misaligned.
        self.idle_taint();
        let mut value = 0u64;
        for i in 0..bytes {
            // In the guest's width: Volume I, "The memory address space is
            // circular, so that the byte at address 2^XLEN-1 is adjacent to
            // the byte at address zero. Accordingly, memory address
            // computations done by the hardware ignore overflow and instead
            // wrap around modulo 2^XLEN." On RV32 that is not where a `u64`
            // wraps.
            let at = self.cfg.xlen.trunc(vaddr.wrapping_add(i));
            let byte = self.read_once(at, Width::U8, Access::Load)?;
            value |= (byte & 0xff) << (8 * i);
        }
        Ok(value)
    }

    /// Store `bytes` bytes, splitting a misaligned access into bytes.
    pub(super) fn store(&mut self, vaddr: u64, bytes: u64, value: u64) -> Result<(), Trap> {
        // A store of this hart's ends any load streak (`core::spin`).
        if let Some(watch) = self.spin.as_deref_mut() {
            watch.store();
        }
        let width = Width::from_bytes(bytes).ok_or(Trap::bare(cause::STORE_ACCESS))?;
        // A store into the reservation set breaks it, which is what makes a
        // load-reserved/store-conditional pair fail when something else wrote
        // the location in between.
        if let Some(reserved) = self.st.reservation
            && reserved >> 3 == vaddr >> 3
        {
            self.st.reservation = None;
        }
        if vaddr.is_multiple_of(bytes) {
            return self.write_once(vaddr, width, value);
        }
        if !self.cfg.misaligned {
            return Err(Trap {
                cause: cause::STORE_MISALIGNED,
                tval: vaddr,
            });
        }
        for i in 0..bytes {
            // Modulo 2^XLEN, as the load above.
            let at = self.cfg.xlen.trunc(vaddr.wrapping_add(i));
            self.write_once(at, Width::U8, value >> (8 * i))?;
        }
        Ok(())
    }

    /// Fetch the instruction at `pc`.
    ///
    /// Returns the 32-bit encoding, the raw encoding for `mtval`, and the
    /// instruction's length. The two halves are fetched separately because
    /// they may lie on different pages and the second one may be the half that
    /// faults.
    ///
    /// The fourth part is the row the word decodes to, when fetching it
    /// already found that out: a compressed instruction's expansion and its
    /// decode are remembered together ([`isa::DecodeCache::expand_decoded`]).
    #[allow(clippy::type_complexity)]
    fn fetch(&mut self) -> Result<(u32, u64, u64, Option<Option<&'static isa::Insn>>), Trap> {
        let pc = self.st.pc;
        // Without C, an instruction address with bit 1 set is misaligned; the
        // check belongs on the *jump*, so by the time a fetch happens the
        // address is already known good.
        let (low, word) = match self.fetch_kept(pc) {
            Some(word) if isa::is_32bit(word as u16) => {
                return Ok((word, u64::from(word), 4, None));
            }
            Some(half) => (half as u16, None),
            None => match self.fetch_word(pc) {
                Some(word) => (word as u16, Some(word)),
                None => (self.fetch_half(pc)? as u16, None),
            },
        };
        if let Some(word) = word
            && isa::is_32bit(low)
        {
            return Ok((word, u64::from(word), 4, None));
        }
        if !isa::is_32bit(low) {
            if !self.cfg.ext.c {
                return Err(Trap::illegal(u64::from(low)));
            }
            let zc = self.cfg.ext.zc();
            return match self.decode.as_deref_mut() {
                Some(memo) => {
                    let (word, insn) = memo
                        .expand_decoded(low, self.cfg.xlen, zc)
                        .ok_or(Trap::illegal(u64::from(low)))?;
                    Ok((word, u64::from(low), 2, Some(insn)))
                }
                None => {
                    let word = isa::expand_with(low, self.cfg.xlen, zc)
                        .ok_or(Trap::illegal(u64::from(low)))?;
                    Ok((word, u64::from(low), 2, None))
                }
            };
        }
        // The second half is two bytes on in the guest's address space,
        // which on RV32 wraps at 4 GiB (see `load`).
        let next = self.cfg.xlen.trunc(pc.wrapping_add(2));
        let high = self.fetch_half(next)? as u16;
        let word = u32::from(low) | (u32::from(high) << 16);
        Ok((word, u64::from(word), 4, None))
    }

    /// A Hazard3's fetch of the word at a 32-bit-aligned `pc`, as one bus
    /// access: what the hardware's fetch is ("the instruction fetch is
    /// cracked into two naturally-aligned bus accesses" only when it is not
    /// aligned, datasheet §3.8.7.4), and half the work of two halfword reads
    /// on the path every instruction takes.
    ///
    /// `None` wherever that is not certainly the same as reading the
    /// halfwords one at a time, and the caller then does exactly that: a hart
    /// that counts bus accesses (the two halves are two cycles there, and the
    /// translated engines count them so), a `pc` that is 2 mod 4, and a word
    /// that PMP or the bus refuses whole — the instruction may be sixteen
    /// bits at the very end of what may be fetched. Nothing is charged twice:
    /// a Hazard3 pays for its fetch once ([`Exec::read_at`]).
    #[inline]
    fn fetch_word(&mut self, pc: u64) -> Option<u32> {
        if !self.h3 || pc & 3 != 0 {
            return None;
        }
        let phys = self.translate_fetch(pc, 4).ok()?;
        if !self.paid {
            self.charge();
            self.paid = true;
        }
        let read = self.read_fetched(phys, Width::U32);
        self.settle();
        read.ok().map(|word| word as u32)
    }

    /// The instruction at `pc` fetched as the halfword fetches
    /// [`Exec::fetch_half`] would make — two for a thirty-two-bit one, whose
    /// word this returns, and one for a sixteen-bit one, whose halfword it
    /// returns alone — where every one of them is certain to be served from
    /// the kept fetch page: `None`, with nothing charged or read, wherever
    /// that is not certain, and the caller fetches the slow way.
    ///
    /// Certain means: not a Hazard3 (whose fetch is one access, `fetch_word`),
    /// no idle-loop iteration being recorded (which asks of each fetch
    /// whether it is steady), four bytes at `pc` inside the fetch window
    /// (`Exec::translate_fetch`, which is then the address itself and nothing
    /// asked) and inside one page, and that page the kept one under the
    /// space's current generation (`Exec::read_fetched`). Then the two
    /// fetches are exactly this: a cycle charged, the position published if
    /// the step still owes it, the end of the budget asked about — once a
    /// halfword — and the halfwords read out of the store, which a read
    /// through the span cannot refuse. The halves are read before anything is charged
    /// only so that `None` can still mean nothing happened; between the two
    /// reads and the charges nothing runs that could store to them.
    ///
    /// The shape every instruction of a loop in RAM has, and what was left
    /// of a fetch after the borrow stopped being rebuilt per instruction:
    /// two calls through `fetch_half` and `read_at`, two window tests and two
    /// page tests for one word.
    #[inline]
    fn fetch_kept(&mut self, pc: u64) -> Option<u32> {
        if self.h3 || self.idle.as_deref().is_some_and(|t| t.recording()) {
            return None;
        }
        let at = pc & PAGE_MASK;
        let csrs = &self.st.csrs;
        let (lo, hi) = self.fetch_window;
        if at > PAGE_MASK - 3
            || pc < lo
            || pc.saturating_add(3) >= hi
            || pc & !PAGE_MASK != self.fetch_page
            || self.fetch_key != (csrs.pmp_gen, csrs.satp, csrs.priv_mode)
        {
            return None;
        }
        let span = self.fetch_span.as_ref()?;
        if span.generation() != self.space.generation() {
            return None;
        }
        let low = span.read_value(at, Width::U16)?;
        let (high, halves) = if isa::is_32bit(low as u16) {
            (span.read_value(at + 2, Width::U16)?, 2)
        } else {
            (0, 1)
        };
        for _ in 0..halves {
            self.charge();
            if self.fetch_owed {
                self.fetch_owed = false;
                self.publish_position();
            }
            self.settle();
        }
        Some((low as u32) | ((high as u32) << 16))
    }

    /// One instruction halfword at `pc`: [`Exec::read_once`] for a fetch,
    /// with the translation asked the short way where it can be.
    #[inline]
    fn fetch_half(&mut self, pc: u64) -> Result<u64, Trap> {
        let phys = self.translate_fetch(pc, 2)?;
        let space = self.space;
        if let Some(t) = self.idle_recording()
            && !space.steady_fetch(phys, Width::U16)
        {
            t.taint();
        }
        self.read_at(pc, phys, Width::U16, Access::Fetch)
    }

    /// [`Exec::translate`] of the `len` bytes at `pc` for a fetch.
    ///
    /// With translation off — every Hazard3, and M-mode everywhere — a
    /// fetch's translation is the address itself and one question to PMP,
    /// whose answer is the same for every access inside one span of its
    /// memo. That span is kept (`Exec::fetch_window`) with what it depends
    /// on (`Exec::fetch_key`), and a fetch inside it under the same PMP
    /// generation, `satp` and privilege mode is answered here: the address,
    /// which is what `translate` would have returned after finding the same
    /// span in the same memo. Anything else is `translate`'s to answer, and
    /// it re-establishes the window when it can.
    #[inline]
    fn translate_fetch(&mut self, pc: u64, len: u64) -> Result<u64, Trap> {
        let csrs = &self.st.csrs;
        let (lo, hi) = self.fetch_window;
        if pc >= lo
            && pc.saturating_add(len - 1) < hi
            && self.fetch_key == (csrs.pmp_gen, csrs.satp, csrs.priv_mode)
        {
            return Ok(pc);
        }
        self.translate_fetch_slow(pc, len)
    }

    /// [`Exec::translate_fetch`] outside the window.
    #[inline(never)]
    fn translate_fetch_slow(&mut self, pc: u64, len: u64) -> Result<u64, Trap> {
        self.fetch_window = (0, 0);
        let phys = self.translate(pc, Access::Fetch, len)?;
        let csrs = &self.st.csrs;
        let mode = csrs.priv_mode;
        if !mmu::translation_active(csrs, mode)
            && let Some(window) = self.tlb.pmp_fetch_span(csrs, phys, mode)
        {
            self.fetch_window = window;
            self.fetch_key = (csrs.pmp_gen, csrs.satp, mode);
        }
        Ok(phys)
    }

    /// The read of an instruction's bytes at physical `phys`:
    /// [`Tlb::read_phys`] with the fetch attributes.
    ///
    /// The page the last fetch came from is nearly always the page this one
    /// comes from: then the store is read where it was found
    /// (`Exec::fetch_span`), which is the read the cache would have made and
    /// the value it would have returned.
    #[inline]
    fn read_fetched(&mut self, phys: u64, width: Width) -> crate::core::space::MemResult<u64> {
        let kept = if phys & !PAGE_MASK == self.fetch_page
            && let Some(span) = &self.fetch_span
            && span.generation() == self.space.generation()
        {
            span.read_value(phys & PAGE_MASK, width)
        } else {
            None
        };
        match kept {
            Some(value) => {
                if self.fetch_owed {
                    self.fetch_owed = false;
                    self.publish_position();
                }
                Ok(value)
            }
            None => self.read_fetched_paged(phys, width),
        }
    }

    /// [`Exec::read_fetched`] from a page other than the last one's, under a
    /// new topology, or across the end of the page: through the hart's read
    /// cache, whose answer for the page is kept for the fetches that follow.
    ///
    /// The one fetch that publishes the hart's position
    /// ([`Exec::publish_position`]), because it is the one that can reach a
    /// device — flash behind its controller's device path, say — which is
    /// caught up to where the hart stands. A fetch from the kept page reads
    /// memory and nothing else, and publishes nothing, as `cpu::arm::v7m`'s
    /// fetches never have: what a position published there could do is
    /// reach a device's event a few instructions before the next data access
    /// or the end of the turn would, and the round is already bounded by
    /// every event a device had when it began. That is also what a
    /// translated block does, which fetches nothing at all.
    #[inline(never)]
    fn read_fetched_paged(
        &mut self,
        phys: u64,
        width: Width,
    ) -> crate::core::space::MemResult<u64> {
        self.fetch_owed = false;
        self.publish_position();
        let attrs = self.attrs.with_purpose(AccessPurpose::FETCH);
        self.fetch_span = self.tlb.span_phys(self.space, phys, attrs);
        self.fetch_page = if self.fetch_span.is_some() {
            phys & !PAGE_MASK
        } else {
            u64::MAX
        };
        self.tlb.read_phys(self.space, phys, width, attrs)
    }

    /// Whether an instruction's extension is present in this configuration.
    fn has(&self, ext: isa::Ext) -> bool {
        match ext {
            isa::Ext::I | isa::Ext::Priv | isa::Ext::Zicsr | isa::Ext::Zifencei => true,
            isa::Ext::M => self.cfg.ext.m,
            isa::Ext::A => self.cfg.ext.a,
            isa::Ext::F => self.cfg.ext.f,
            isa::Ext::D => self.cfg.ext.d,
            isa::Ext::C => self.cfg.ext.c,
            isa::Ext::Zba => self.cfg.ext.zba,
            isa::Ext::Zbb => self.cfg.ext.zbb,
            isa::Ext::ZbbZbkb => self.cfg.ext.zbb || self.cfg.ext.zbkb,
            isa::Ext::Zbs => self.cfg.ext.zbs,
            isa::Ext::Zbkb => self.cfg.ext.zbkb,
            isa::Ext::Zcmp => self.cfg.ext.zcmp,
            isa::Ext::Xh3bextm => self.cfg.ext.xh3bextm,
            // Always decoded: without the extension the two hints are the
            // `slt x0, x0, …` they are encoded as, which the instruction
            // itself sees to.
            isa::Ext::Xh3power => true,
        }
    }

    // -----------------------------------------------------------------
    // Traps
    // -----------------------------------------------------------------

    /// The highest-priority interrupt that may be taken right now.
    ///
    /// Volume II fixes both halves of this: the priority order (MEI, MSI, MTI,
    /// SEI, SSI, STI — not the numeric order) and the enable rule, which is
    /// that an interrupt destined for a *higher* privilege than the current
    /// one is always taken, one destined for the current privilege is taken
    /// only if that privilege's global enable is set, and one destined for a
    /// lower privilege is never taken.
    #[cfg(all(feature = "cpu-riscv-lift", feature = "jit"))]
    pub(super) fn pending_interrupt(&self) -> Option<u64> {
        self.interrupt_in(self.mip())
    }

    /// The highest-priority interrupt that may be taken right now, given the
    /// pending register: the rule above, which a step applies to the `mip` it
    /// has already computed.
    #[inline]
    fn interrupt_in(&self, mip: u64) -> Option<u64> {
        let ready = mip & self.st.csrs.mie;
        if ready == 0 {
            return None;
        }
        let current = self.st.csrs.priv_mode;
        for code in irq::PRIORITY {
            let bit = 1u64 << code;
            if ready & bit == 0 {
                continue;
            }
            let target = if self.st.csrs.mideleg & bit != 0 {
                Priv::Supervisor
            } else {
                Priv::Machine
            };
            let enabled = if current < target {
                true
            } else if current == target {
                let mask = if target == Priv::Machine {
                    status::MIE
                } else {
                    status::SIE
                };
                self.st.csrs.mstatus & mask != 0
            } else {
                false
            };
            if enabled {
                return Some(code);
            }
        }
        None
    }

    /// Enter a trap handler.
    ///
    /// Volume II, "Trap Entry": the previous interrupt-enable bit is saved
    /// into `xPIE`, interrupts are disabled, the previous privilege is saved
    /// into `xPP`, and the hart moves to the handling privilege. Delegation
    /// decides which of the two register sets is used.
    pub(super) fn enter_trap(&mut self, trap: Trap, interrupt: bool) {
        // An exception, synchronous or not, is no part of an idle loop here.
        self.idle_taint();
        // Taking a trap ends any load streak: a loop waiting on a handler that
        // is legitimately slow is not stuck (`core::spin`).
        if let Some(watch) = self.spin.as_deref_mut() {
            watch.interrupt();
        }
        // Every engine delivers through here — the interpreter's step and the
        // translated engines' `deliver` both — and a trap the exit mask sends
        // to the host never reaches it, so this is exactly one count per trap
        // the guest saw (`core::trace::Exceptions`).
        self.lines.count_trap(trap.cause, interrupt);
        let mut trap = trap;
        if self.h3 {
            // "Hazard3 hardwires mtval to zero" (RP2350 datasheet §3.8.4.1).
            trap.tval = 0;
            // An exception is three cycles, "for jumping to mtvec" (§3.8.7.5,
            // `ecall`), of which the fetch was one. What an interrupt's entry
            // costs the datasheet does not say; it is the one cycle every
            // step charges.
            if !interrupt {
                self.charge_n(2);
            }
            self.st.jumped = true;
            self.st.load_rd = 0;
        }
        if self.cfg.ext.xh3irq {
            // Entering the external interrupt vector pushes the preemption
            // priority stack; any other trap clears `MRETEIRQ` (§3.8.6.1.5).
            let external = interrupt && trap.cause == cause::IRQ_M_EXT;
            let levels = self.lines.irq();
            self.st.csrs.meicontext_enter(external, levels);
        }
        let csrs = &mut self.st.csrs;
        let bit = 1u64 << trap.cause;
        let delegated = if interrupt {
            csrs.mideleg & bit != 0
        } else {
            csrs.medeleg & bit != 0
        };
        let to_supervisor = delegated && csrs.ext.s && csrs.priv_mode <= Priv::Supervisor;
        let coded = trap.cause
            | if interrupt {
                1 << (csrs.xlen.bits() - 1)
            } else {
                0
            };
        let from = csrs.priv_mode;

        let tvec = if to_supervisor {
            csrs.sepc = self.this_pc;
            csrs.scause = coded;
            csrs.stval = trap.tval;
            let sie = csrs.mstatus & status::SIE != 0;
            csrs.mstatus &= !(status::SPIE | status::SIE | status::SPP);
            if sie {
                csrs.mstatus |= status::SPIE;
            }
            if from == Priv::Supervisor {
                csrs.mstatus |= status::SPP;
            }
            csrs.priv_mode = Priv::Supervisor;
            csrs.stvec
        } else {
            csrs.mepc = self.this_pc;
            csrs.mcause = coded;
            csrs.mtval = trap.tval;
            let mie = csrs.mstatus & status::MIE != 0;
            csrs.mstatus &= !(status::MPIE | status::MIE | status::MPP);
            if mie {
                csrs.mstatus |= status::MPIE;
            }
            csrs.mstatus |= from.bits() << status::MPP_SHIFT;
            csrs.priv_mode = Priv::Machine;
            csrs.mtvec
        };

        // A trap always breaks any outstanding reservation: the hart is about
        // to run code that has no idea one was held.
        self.drop_reservation();
        // Vectored mode sends *interrupts* to base + 4 * cause; exceptions
        // always go to the base, even in vectored mode.
        let base = tvec & !3;
        self.next_pc = if tvec & 3 == 1 && interrupt {
            base.wrapping_add(4 * trap.cause)
        } else {
            base
        };
        self.next_pc = self.cfg.xlen.trunc(self.next_pc);
    }

    /// Return from a trap: the `MRET`/`SRET` field shuffle.
    ///
    /// Volume II, "Trap Return": restore the saved interrupt enable, set the
    /// saved-enable bit, drop the saved privilege to the least privileged
    /// supported mode, and — because the new mode may be less privileged —
    /// clear `MPRV` unless returning to machine mode.
    fn trap_return(&mut self, machine: bool) {
        let csrs = &mut self.st.csrs;
        if machine && csrs.ext.xh3irq {
            csrs.meicontext_exit();
        }
        let lowest = if csrs.ext.u {
            Priv::User
        } else {
            Priv::Machine
        };
        let to = if machine {
            let mpp = Priv::from_bits((csrs.mstatus & status::MPP) >> status::MPP_SHIFT)
                .unwrap_or(Priv::Machine);
            let mpie = csrs.mstatus & status::MPIE != 0;
            csrs.mstatus &= !(status::MIE | status::MPP);
            if mpie {
                csrs.mstatus |= status::MIE;
            }
            csrs.mstatus |= status::MPIE;
            csrs.mstatus |= lowest.bits() << status::MPP_SHIFT;
            self.next_pc = csrs.mepc;
            mpp
        } else {
            let spp = if csrs.mstatus & status::SPP != 0 {
                Priv::Supervisor
            } else {
                Priv::User
            };
            let spie = csrs.mstatus & status::SPIE != 0;
            csrs.mstatus &= !(status::SIE | status::SPP);
            if spie {
                csrs.mstatus |= status::SIE;
            }
            csrs.mstatus |= status::SPIE;
            self.next_pc = csrs.sepc;
            spp
        };
        if to != Priv::Machine {
            csrs.mstatus &= !status::MPRV;
        }
        csrs.priv_mode = to;
        // The privilege is part of every TLB tag, so nothing has to be
        // flushed; but SUM, MXR and MPRV may have changed with it.
        csrs.bump_translation();
        self.next_pc = self.cfg.xlen.trunc(self.next_pc);
    }

    /// Check that a jump target is a legal instruction address.
    fn check_target(&self, target: u64) -> Result<(), Trap> {
        let mask = if self.cfg.ext.c { 1 } else { 3 };
        if target & mask != 0 {
            Err(Trap {
                cause: cause::INSN_MISALIGNED,
                tval: target,
            })
        } else {
            Ok(())
        }
    }

    // -----------------------------------------------------------------
    // Width-dependent arithmetic
    // -----------------------------------------------------------------

    /// A shift amount, masked to the register width.
    #[inline]
    fn shamt(&self, raw: u64) -> u32 {
        (raw & u64::from(self.cfg.xlen.bits() - 1)) as u32
    }

    /// Shift left, in the guest's width.
    fn sll(&self, a: u64, sh: u32) -> u64 {
        match self.cfg.xlen {
            Xlen::Rv32 => u64::from((a as u32) << sh),
            Xlen::Rv64 => a << sh,
        }
    }

    /// Shift right logical, in the guest's width.
    ///
    /// The width matters here in a way it does not for shifting left: on RV32
    /// the vacated bits must come from the 32-bit value, not from the
    /// sign-extended one held in the register.
    fn srl(&self, a: u64, sh: u32) -> u64 {
        match self.cfg.xlen {
            Xlen::Rv32 => u64::from((a as u32) >> sh),
            Xlen::Rv64 => a >> sh,
        }
    }

    /// Shift right arithmetic, in the guest's width.
    fn sra(&self, a: u64, sh: u32) -> u64 {
        match self.cfg.xlen {
            Xlen::Rv32 => ((a as u32 as i32) >> sh) as u64,
            Xlen::Rv64 => ((a as i64) >> sh) as u64,
        }
    }

    // -----------------------------------------------------------------
    // The instruction body
    // -----------------------------------------------------------------

    /// Fetch, decode and execute one instruction.
    #[allow(clippy::too_many_lines)]
    fn execute(&mut self) -> Result<(), Trap> {
        let (word, encoding, len, decoded) = self.fetch()?;
        self.next_pc = self.this_pc.wrapping_add(len);

        // A word that was expanded from sixteen bits may be one of the
        // `Zcmp` rows; one that was fetched as thirty-two may not. The
        // fetch of a sixteen-bit one has usually decoded it already.
        let insn = match decoded {
            Some(insn) => insn,
            None => match (self.decode.as_deref_mut(), len) {
                (Some(memo), 2) => memo.decode_expanded(word, self.cfg.xlen),
                (Some(memo), _) => memo.decode(word, self.cfg.xlen),
                (None, 2) => isa::decode_expanded(word, self.cfg.xlen),
                (None, _) => isa::decode(word, self.cfg.xlen),
            },
        }
        .ok_or(Trap::illegal(encoding))?;
        if !self.has(insn.ext) {
            return Err(Trap::illegal(encoding));
        }
        if self.h3 {
            self.h3_stall(insn, word, len);
        }
        // Every F and D instruction — including a plain load or store of a
        // float — is illegal while mstatus.FS says the unit is off.
        if matches!(insn.ext, isa::Ext::F | isa::Ext::D) && !self.st.csrs.fp_enabled() {
            return Err(Trap::illegal(encoding));
        }

        let rd = isa::rd(word);
        let rs1 = isa::rs1(word);
        let rs2 = isa::rs2(word);
        let a = self.x(rs1);
        let b = self.x(rs2);

        match insn.op {
            // -- integer computation ------------------------------------
            Op::Lui => self.set_x(rd, isa::imm_u(word) as u64),
            Op::Auipc => self.set_x(rd, self.this_pc.wrapping_add(isa::imm_u(word) as u64)),
            Op::Addi => self.set_x(rd, a.wrapping_add(isa::imm_i(word) as u64)),
            Op::Slti => self.set_x(rd, u64::from((a as i64) < isa::imm_i(word))),
            Op::Sltiu => {
                // The immediate is sign-extended first and *then* compared as
                // unsigned, which is what makes `sltiu rd, rs, 1` the standard
                // "is zero" idiom.
                self.set_x(
                    rd,
                    u64::from(a < self.cfg.xlen.sext(isa::imm_i(word) as u64)),
                );
            }
            Op::Xori => self.set_x(rd, a ^ (isa::imm_i(word) as u64)),
            Op::Ori => self.set_x(rd, a | (isa::imm_i(word) as u64)),
            Op::Andi => self.set_x(rd, a & (isa::imm_i(word) as u64)),
            Op::Slli | Op::Srli | Op::Srai => {
                let shamt = isa::shamt(word);
                if shamt >= self.cfg.xlen.bits() {
                    return Err(Trap::illegal(encoding));
                }
                let v = match insn.op {
                    Op::Slli => self.sll(a, shamt),
                    Op::Srli => self.srl(a, shamt),
                    _ => self.sra(a, shamt),
                };
                self.set_x(rd, v);
            }
            Op::Add => self.set_x(rd, a.wrapping_add(b)),
            Op::Sub => self.set_x(rd, a.wrapping_sub(b)),
            Op::Sll => {
                let sh = self.shamt(b);
                self.set_x(rd, self.sll(a, sh));
            }
            Op::Slt => self.set_x(rd, u64::from((a as i64) < (b as i64))),
            Op::Sltu => self.set_x(rd, u64::from(a < b)),
            Op::Xor => self.set_x(rd, a ^ b),
            Op::Srl => {
                let sh = self.shamt(b);
                self.set_x(rd, self.srl(a, sh));
            }
            Op::Sra => {
                let sh = self.shamt(b);
                self.set_x(rd, self.sra(a, sh));
            }
            Op::Or => self.set_x(rd, a | b),
            Op::And => self.set_x(rd, a & b),

            // -- RV64 word forms ----------------------------------------
            Op::Addiw => {
                self.set_x(
                    rd,
                    (a as u32).wrapping_add(isa::imm_i(word) as u32) as i32 as u64,
                );
            }
            Op::Slliw | Op::Srliw | Op::Sraiw => {
                let shamt = isa::shamt(word) & 31;
                let v = match insn.op {
                    Op::Slliw => (a as u32) << shamt,
                    Op::Srliw => (a as u32) >> shamt,
                    _ => ((a as i32) >> shamt) as u32,
                };
                self.set_x(rd, v as i32 as u64);
            }
            Op::Addw => self.set_x(rd, (a as u32).wrapping_add(b as u32) as i32 as u64),
            Op::Subw => self.set_x(rd, (a as u32).wrapping_sub(b as u32) as i32 as u64),
            Op::Sllw => self.set_x(rd, ((a as u32) << (b & 31)) as i32 as u64),
            Op::Srlw => self.set_x(rd, ((a as u32) >> (b & 31)) as i32 as u64),
            Op::Sraw => self.set_x(rd, ((a as i32) >> (b & 31)) as u64),

            // -- M -------------------------------------------------------
            Op::Mul => self.set_x(rd, a.wrapping_mul(b)),
            Op::Mulh => {
                let v = match self.cfg.xlen {
                    Xlen::Rv32 => ((i64::from(a as i32) * i64::from(b as i32)) >> 32) as u64,
                    Xlen::Rv64 => ((i128::from(a as i64) * i128::from(b as i64)) >> 64) as u64,
                };
                self.set_x(rd, v);
            }
            Op::Mulhsu => {
                let v = match self.cfg.xlen {
                    Xlen::Rv32 => ((i64::from(a as i32) * i64::from(b as u32)) >> 32) as u64,
                    Xlen::Rv64 => ((i128::from(a as i64) * i128::from(b)) >> 64) as u64,
                };
                self.set_x(rd, v);
            }
            Op::Mulhu => {
                let v = match self.cfg.xlen {
                    Xlen::Rv32 => (u64::from(a as u32) * u64::from(b as u32)) >> 32,
                    Xlen::Rv64 => ((u128::from(a) * u128::from(b)) >> 64) as u64,
                };
                self.set_x(rd, v);
            }
            Op::Div | Op::Divu | Op::Rem | Op::Remu => {
                if self.h3 {
                    // Eighteen cycles, and one more when the sequential
                    // divider has to negate a negative dividend first
                    // ("18 or 19, depending on sign correction", §3.8.7.2;
                    // which operand it is, from `hazard3_muldiv_seq.v`).
                    let negate = matches!(insn.op, Op::Div | Op::Rem) && (a as i64) < 0;
                    self.charge_n(17 + u64::from(negate));
                }
                let v = self.divide(insn.op, a, b, self.cfg.xlen.bits());
                self.set_x(rd, v);
            }
            Op::Mulw => self.set_x(rd, (a as u32).wrapping_mul(b as u32) as i32 as u64),
            Op::Divw | Op::Divuw | Op::Remw | Op::Remuw => {
                let op = match insn.op {
                    Op::Divw => Op::Div,
                    Op::Divuw => Op::Divu,
                    Op::Remw => Op::Rem,
                    _ => Op::Remu,
                };
                // Sign-extend the operands into the 32-bit domain first: the
                // word forms divide the low halves, and the *result* is then
                // sign-extended, which is not the same as truncating a 64-bit
                // division.
                let (a32, b32) = match op {
                    Op::Div | Op::Rem => (a as i32 as u64, b as i32 as u64),
                    _ => (u64::from(a as u32), u64::from(b as u32)),
                };
                let v = self.divide(op, a32, b32, 32);
                self.set_x(rd, v as i32 as u64);
            }

            // -- control flow --------------------------------------------
            Op::Jal => {
                let target = self
                    .cfg
                    .xlen
                    .trunc(self.this_pc.wrapping_add(isa::imm_j(word) as u64));
                self.check_target(target)?;
                self.set_x(rd, self.next_pc);
                self.next_pc = target;
                self.h3_jump();
            }
            Op::Jalr => {
                // The low bit of the computed target is cleared, not checked:
                // Volume I says so explicitly, which is what lets a linker set
                // it as a tag.
                let target = self.cfg.xlen.trunc(a.wrapping_add(isa::imm_i(word) as u64)) & !1;
                self.check_target(target)?;
                let link = self.next_pc;
                self.next_pc = target;
                self.set_x(rd, link);
                self.h3_jump();
            }
            Op::Beq | Op::Bne | Op::Blt | Op::Bge | Op::Bltu | Op::Bgeu => {
                let taken = match insn.op {
                    Op::Beq => a == b,
                    Op::Bne => a != b,
                    Op::Blt => (a as i64) < (b as i64),
                    Op::Bge => (a as i64) >= (b as i64),
                    Op::Bltu => a < b,
                    _ => a >= b,
                };
                let target = self
                    .cfg
                    .xlen
                    .trunc(self.this_pc.wrapping_add(isa::imm_b(word) as u64));
                if taken {
                    self.check_target(target)?;
                    self.next_pc = target;
                }
                if self.h3 {
                    self.h3_branch(taken, target);
                }
            }

            // -- loads and stores ----------------------------------------
            Op::Lb | Op::Lh | Op::Lw | Op::Ld | Op::Lbu | Op::Lhu | Op::Lwu => {
                let addr = self.cfg.xlen.trunc(a.wrapping_add(isa::imm_i(word) as u64));
                let (bytes, signed) = match insn.op {
                    Op::Lb => (1, true),
                    Op::Lbu => (1, false),
                    Op::Lh => (2, true),
                    Op::Lhu => (2, false),
                    Op::Lw => (4, true),
                    Op::Lwu => (4, false),
                    _ => (8, true),
                };
                let raw = self.load(addr, bytes)?;
                let v = if signed {
                    sign_extend(raw, bytes * 8)
                } else {
                    raw
                };
                self.set_x(rd, v);
                self.st.load_rd = rd as u8;
            }
            Op::Sb | Op::Sh | Op::Sw | Op::Sd => {
                let addr = self.cfg.xlen.trunc(a.wrapping_add(isa::imm_s(word) as u64));
                let bytes = match insn.op {
                    Op::Sb => 1,
                    Op::Sh => 2,
                    Op::Sw => 4,
                    _ => 8,
                };
                self.store(addr, bytes, b)?;
            }

            // -- fences ---------------------------------------------------
            // This core executes one instruction at a time in program order,
            // which settles the emulator's half of `FENCE` and not the host's:
            // every guest access became a *relaxed* host atomic, so the host
            // is still free to reorder them under us. `FENCE` is the guest
            // saying it must not, and one host fence is what makes that true.
            // RVWMO (RISC-V Unprivileged ISA, "RVWMO Memory Consistency
            // Model") defines the predecessor and successor sets this
            // encoding carries; a sequentially consistent host fence is
            // stronger than any of them, and the strongest set — `FENCE
            // rw,rw` — is what the guest usually writes anyway.
            //
            // FENCE.I is **not** in that arm. Zifencei orders *this hart's*
            // instruction fetch against *this hart's own* stores and, in the
            // specification's own words, orders nothing another hart can
            // observe — so there is no cross-observer ordering for a host
            // fence to supply. It additionally invalidates any decoded
            // instruction cache, and the translation cache
            // `cpu::riscv::engine` keeps is one — but it is invalidated by
            // *the pages this hart wrote*, not here: Linux issues a FENCE.I on
            // essentially every executable page it maps, and hooking it costs
            // the whole cache thousands of times a second. The measurement,
            // and the one case it leaves uncovered, are in that module's
            // documentation.
            Op::Fence => sync::fence(sync::Ordering::SeqCst),
            Op::FenceI => self.idle_taint(),

            // -- A ---------------------------------------------------------
            Op::LrW | Op::LrD => {
                self.idle_taint();
                // The load-reserved takes the bus, and the reason is not the
                // one a lock is usually taken for — there is no write here to
                // make indivisible. It is that *claiming the granule and
                // reading it* have to be one transaction against a sibling
                // that is committing, which is what hardware gives by
                // construction: the reservation is registered by the same
                // coherent access that returns the data.
                //
                // Split apart, they lose updates even with the reservation
                // taken first and the sibling's `SC` holding the bus, because
                // `SpaceView::write_span` breaks reservations **before** it
                // transfers (`core::space`, and deliberately: a store that
                // then faults has still broken them, which Volume I licenses
                // as a spurious `SC` failure). That leaves a window inside the
                // sibling's store:
                //
                // ```text
                // hart 0: sc.w [bus held]        hart 1: lr.w [no lock]
                //   reservation holds
                //   note_store: walks live
                //     slots — hart 1 has none
                //                                  reserve: slot goes live
                //                                  read [a0] -> 5 (not written
                //                                    yet)
                //   write [a0] <- 6
                // [bus released]
                //                                sc.w: nothing broke the
                //                                reservation, so it commits 6
                //                                and hart 0's update is gone
                // ```
                //
                // The AArch64 twin of this window was measured at one to three
                // lost of 120 000, on 33 runs of 60, and only on a loaded host.
                // `tests/riscv_amo_atomicity.rs` is the instrument here.
                let _bus = self.lock_bus();
                let bytes = if insn.op == Op::LrW { 4 } else { 8 };
                let a = self.cfg.xlen.trunc(a);
                if !a.is_multiple_of(bytes) {
                    return Err(Trap {
                        cause: cause::LOAD_MISALIGNED,
                        tval: a,
                    });
                }
                let width = Width::from_bytes(bytes).expect("4 or 8");
                // The reservation is claimed before the read issues:
                // `Exec::reserve_then_read` has the other half of the
                // argument, and neither half is enough on its own.
                let v = self.reserve_then_read(a, width)?;
                self.set_x(rd, sign_extend(v, bytes * 8));
                self.st.load_rd = rd as u8 | 0x80;
            }
            Op::ScW | Op::ScD => {
                self.idle_taint();
                // Consulting the reservation and storing are two acts, and the
                // bus lock is what makes them one. Without it two harts reserve
                // the same word, both read their monitors as still holding, and
                // only then does either store — so both report success and one
                // increment is lost, which is exactly the store RVWMO's
                // atomicity axiom forbids between a paired `LR` and `SC`. The
                // store *does* break the sibling's reservation on its way out
                // through `SpaceView::write_span`; it is simply too late for a
                // sibling that has already asked.
                let _bus = self.lock_bus();
                let bytes = if insn.op == Op::ScW { 4 } else { 8 };
                let a = self.cfg.xlen.trunc(a);
                if !a.is_multiple_of(bytes) {
                    return Err(Trap {
                        cause: cause::STORE_MISALIGNED,
                        tval: a,
                    });
                }
                // Both halves have to agree. The local one says *which*
                // address was reserved; the global one says whether anything —
                // this hart, a sibling, a DMA engine — has written the
                // reservation set since. An `SC` that ignored the second is
                // the lost update `usermode::proof` reproduces.
                let held = self.reservation_holds(a);
                // The reservation is given up whether the store succeeds or
                // not: Volume I requires an SC to end the reservation, which
                // is what stops a livelock of retries.
                self.drop_reservation();
                if held {
                    let width = Width::from_bytes(bytes).expect("4 or 8");
                    self.write_once(a, width, b)?;
                    self.set_x(rd, 0);
                } else {
                    self.set_x(rd, 1);
                }
                self.st.load_rd = rd as u8 | 0x80;
            }
            Op::AmoswapW
            | Op::AmoaddW
            | Op::AmoxorW
            | Op::AmoandW
            | Op::AmoorW
            | Op::AmominW
            | Op::AmomaxW
            | Op::AmominuW
            | Op::AmomaxuW
            | Op::AmoswapD
            | Op::AmoaddD
            | Op::AmoxorD
            | Op::AmoandD
            | Op::AmoorD
            | Op::AmominD
            | Op::AmomaxD
            | Op::AmominuD
            | Op::AmomaxuD => {
                self.idle_taint();
                if self.h3 {
                    // Four cycles an attempt (§3.8.7.3); this model's AMO
                    // never loses its reservation, so there is one.
                    self.charge_n(3);
                }
                self.amo(insn.op, rd, self.cfg.xlen.trunc(a), b)?;
            }

            // -- system ----------------------------------------------------
            Op::Ecall => {
                let code = match self.st.csrs.priv_mode {
                    Priv::User => cause::ECALL_U,
                    Priv::Supervisor => cause::ECALL_S,
                    Priv::Machine => cause::ECALL_M,
                };
                return Err(Trap::bare(code));
            }
            Op::Ebreak => {
                return Err(Trap {
                    cause: cause::BREAKPOINT,
                    tval: self.this_pc,
                });
            }
            Op::Mret => {
                self.idle_taint();
                if self.st.csrs.priv_mode != Priv::Machine {
                    return Err(Trap::illegal(encoding));
                }
                self.trap_return(true);
                self.h3_jump();
            }
            Op::Sret => {
                self.idle_taint();
                if self.st.csrs.priv_mode < Priv::Supervisor || !self.cfg.ext.s {
                    return Err(Trap::illegal(encoding));
                }
                // TSR lets machine-mode firmware intercept a supervisor's
                // return, which is how a hypervisor virtualises one.
                if self.st.csrs.priv_mode == Priv::Supervisor
                    && self.st.csrs.mstatus & status::TSR != 0
                {
                    return Err(Trap::illegal(encoding));
                }
                self.trap_return(false);
            }
            Op::Wfi => {
                self.idle_taint();
                if self.st.csrs.priv_mode != Priv::Machine && self.st.csrs.mstatus & status::TW != 0
                {
                    return Err(Trap::illegal(encoding));
                }
                self.st.wfi = true;
                self.h3_sleep();
            }
            // Each fence exists only on its own privileged specification:
            // `sfence.vm` is 1.9.1's (and so a K210's), `sfence.vma` the
            // current one's. On the other, either is an unassigned encoding.
            Op::SfenceVm => {
                self.idle_taint();
                if !self.st.csrs.is_k210() || self.st.csrs.priv_mode == Priv::User {
                    return Err(Trap::illegal(encoding));
                }
                // One address or all of them; over-invalidating is safe.
                self.st.csrs.bump_translation();
            }
            Op::SfenceVma if self.st.csrs.is_k210() => return Err(Trap::illegal(encoding)),
            Op::SfenceVma => {
                self.idle_taint();
                if self.st.csrs.priv_mode == Priv::User
                    || (self.st.csrs.priv_mode == Priv::Supervisor
                        && self.st.csrs.mstatus & status::TVM != 0)
                {
                    return Err(Trap::illegal(encoding));
                }
                // A generation bump invalidates the whole TLB at once. The
                // instruction can name one address and one ASID; honouring
                // that would be a refinement, and over-invalidating is always
                // architecturally safe.
                self.st.csrs.bump_translation();
            }
            Op::Csrrw | Op::Csrrs | Op::Csrrc | Op::Csrrwi | Op::Csrrsi | Op::Csrrci => {
                // A CSR may be a counter, a device's view or a mode: none of
                // it is in the snapshot an idle loop is checked against.
                self.idle_taint();
                self.csr_access(insn.op, word, encoding)?;
            }

            // -- Hazard3: Xh3power (RP2350 datasheet §3.8.6.3) -------------
            Op::H3Block | Op::H3Unblock => {
                // Without the extension these are `slt x0, x0, …`, which
                // does nothing.
                if self.cfg.ext.xh3power {
                    // "If mstatus.tw is set, attempting to execute this
                    // instruction in privilege modes lower than M-mode will
                    // generate an illegal instruction exception."
                    if self.st.csrs.priv_mode != Priv::Machine
                        && self.st.csrs.mstatus & status::TW != 0
                    {
                        return Err(Trap::illegal(encoding));
                    }
                    if insn.op == Op::H3Block {
                        // Asleep until an unblock signal or an interrupt
                        // that would end a `wfi`. One already latched ends
                        // it at the next step, after the one cycle the
                        // stall always takes.
                        self.st.blocked = true;
                        self.h3_sleep();
                    } else {
                        self.unblock = true;
                    }
                }
            }

            // -- Hazard3: Xh3bextm (§3.8.6.4) ------------------------------
            // `rd = (rs1 >> shamt) & ~(-1 << nbits)`, the shift amount from
            // `rs2[4:0]` or from the immediate in the same field.
            Op::H3Bextm | Op::H3Bextmi => {
                let sh = if insn.op == Op::H3Bextm {
                    (b & 31) as u32
                } else {
                    rs2
                };
                let mask = (1u64 << isa::h3_nbits(word)) - 1;
                self.set_x(rd, (self.cfg.xlen.trunc(a) >> sh) & mask);
            }

            // -- Zcmp ------------------------------------------------------
            Op::CmPush | Op::CmPop | Op::CmPopret | Op::CmPopretz => {
                self.zcmp(insn.op, word, encoding)?;
            }
            Op::CmMvsa01 | Op::CmMva01s => {
                let (r1, r2) = isa::zcmp_sregs(word);
                if insn.op == Op::CmMvsa01 {
                    let (a0, a1) = (self.x(10), self.x(11));
                    self.set_x(r1, a0);
                    self.set_x(r2, a1);
                } else {
                    let (s1, s2) = (self.x(r1), self.x(r2));
                    self.set_x(10, s1);
                    self.set_x(11, s2);
                }
                if self.h3 {
                    self.charge();
                }
            }

            // -- F and D, and the bit-manipulation extensions ---------------
            op => {
                if matches!(insn.ext, isa::Ext::F | isa::Ext::D) {
                    self.float(op, word, encoding)?;
                } else {
                    self.bitmanip(op, word, encoding)?;
                }
            }
        }
        Ok(())
    }

    // -----------------------------------------------------------------
    // Hazard3's pipeline (RP2350 datasheet §3.8.7)
    // -----------------------------------------------------------------

    /// The stalls an instruction pays before it executes, on a Hazard3: the
    /// second bus cycle of a misaligned 32-bit instruction that was jumped
    /// to (footnote 1), and the bubble after a load whose result this
    /// instruction needs in stage 2 (footnote 2).
    ///
    /// # What is inferred
    ///
    /// The datasheet states the rule and three examples: a load followed by
    /// an instruction that uses its result stalls; "a load data -> store data
    /// dependency is not an example of this", "load data -> load address
    /// would qualify, as would e.g. `sc.w` -> `beqz`". So a dependency is any
    /// register the next instruction *reads* — the fields [`Fmt`] says it has
    /// — except a store's data register. An `lr.w` or `sc.w` followed by
    /// another atomic stalls whatever the registers (footnote 4).
    #[inline]
    fn h3_stall(&mut self, insn: &isa::Insn, word: u32, len: u64) {
        if self.st.jumped {
            self.st.jumped = false;
            if len == 4 && self.this_pc & 2 != 0 {
                self.charge();
            }
        }
        let loaded = self.st.load_rd;
        if loaded == 0 {
            return;
        }
        self.st.load_rd = 0;
        let reg = u32::from(loaded & 31);
        let (first, second) = match insn.fmt {
            Fmt::R | Fmt::Branch | Fmt::Amo | Fmt::Bextm => (true, true),
            Fmt::I
            | Fmt::Shift
            | Fmt::Load
            | Fmt::Store
            | Fmt::Csr
            | Fmt::AmoLoad
            | Fmt::Unary
            | Fmt::Bextmi => (true, false),
            _ => (false, false),
        };
        let depends =
            reg != 0 && ((first && isa::rs1(word) == reg) || (second && isa::rs2(word) == reg));
        let exclusive = loaded & 0x80 != 0 && matches!(insn.ext, isa::Ext::A);
        if depends || exclusive {
            self.charge();
        }
    }

    /// A jump was taken: its second cycle, on a Hazard3, and the note that
    /// the next fetch is not sequential.
    #[inline]
    fn h3_jump(&mut self) {
        if self.h3 {
            self.charge();
            self.st.jumped = true;
        }
    }

    /// `wfi` and `h3.block` "always stall for one cycle" (§3.8.7.5), and a
    /// hart going to sleep may have to end a coupled stretch
    /// ([`Exec::park`]).
    #[inline]
    fn h3_sleep(&mut self) {
        if self.h3 {
            self.charge();
        }
        if self.stops.is_some() && self.sleeping() {
            self.park();
        }
    }

    /// What a conditional branch costs a Hazard3, and what it does to the
    /// predictor (§3.8.7.10): the single-entry branch target buffer
    /// remembers the last taken backward branch and predicts it taken; every
    /// other branch is predicted not taken; a predicted branch that is not
    /// taken clears the buffer. Right is free and wrong is one cycle.
    ///
    /// §3.8.7.10.1's caveat is here too: a loop whose body is one 16-bit
    /// instruction at a 32-bit-aligned address never gets predicted, because
    /// the fetch counter never holds the loop's address. The datasheet adds
    /// that such a loop does speed up once a fetch stalls; bus stalls are not
    /// modelled, so here it never does.
    fn h3_branch(&mut self, taken: bool, target: u64) {
        let pc = self.this_pc;
        let predicted = self.st.btb == pc;
        if taken == predicted {
            return;
        }
        self.charge();
        self.st.jumped = true;
        if !taken {
            self.st.btb = NO_BRANCH;
        } else if target < pc && !(target.wrapping_add(2) == pc && target & 3 == 0) {
            self.st.btb = pc;
        }
    }

    /// A `Zcmp` push or pop (Zc 1.0.4, "Zcmp").
    ///
    /// The registers `rlist` names are stored below the stack pointer,
    /// highest-numbered at the highest address, and the stack pointer then
    /// moves down by the adjustment; a pop is the reverse, and the two
    /// `popret` forms end with a return through the `ra` just loaded. Nothing
    /// but memory changes until every access has succeeded, so one that
    /// faults leaves the instruction to be run again from the start, which
    /// is what the specification asks.
    fn zcmp(&mut self, op: Op, word: u32, encoding: u64) -> Result<(), Trap> {
        let xlen = self.cfg.xlen;
        let rlist = isa::zcmp_rlist(word);
        let regs = isa::zcmp_registers(rlist).ok_or(Trap::illegal(encoding))?;
        let adj = isa::zcmp_stack_adj(rlist, isa::zcmp_spimm(word), xlen);
        let bytes = u64::from(xlen.bits() / 8);
        let sp = self.x(2);
        let n = regs.len() as u64;
        if op == Op::CmPush {
            let mut addr = sp;
            for &reg in regs.iter().rev() {
                addr = xlen.trunc(addr.wrapping_sub(bytes));
                let value = self.x(u32::from(reg));
                self.store(addr, bytes, value)?;
            }
            self.set_x(2, sp.wrapping_sub(adj));
            if self.h3 {
                // One cycle and one for each register (§3.8.7.8).
                self.charge_n(n);
            }
            return Ok(());
        }
        let top = sp.wrapping_add(adj);
        let mut values = [0u64; 13];
        let mut addr = top;
        for (slot, _) in values.iter_mut().zip(regs.iter()).rev() {
            addr = xlen.trunc(addr.wrapping_sub(bytes));
            *slot = sign_extend(self.load(addr, bytes)?, bytes * 8);
        }
        for (&reg, &value) in regs.iter().zip(values.iter()) {
            self.set_x(u32::from(reg), value);
        }
        self.set_x(2, top);
        // The loads above are not what the next instruction can depend on a
        // stage early: the stall inside a `popret` is in its own count.
        self.st.load_rd = 0;
        let extra = match op {
            Op::CmPop => n,
            // "4 (n = 1) or 2 + n (n >= 2)" and "5 (n = 1) or 3 + n":
            // the one-register forms take as long as the two-register ones.
            Op::CmPopret => n.max(2) + 1,
            _ => n.max(2) + 2,
        };
        if self.h3 {
            self.charge_n(extra);
        }
        if op != Op::CmPop {
            if op == Op::CmPopretz {
                self.set_x(10, 0);
            }
            let target = xlen.trunc(self.x(1)) & !1;
            self.check_target(target)?;
            self.next_pc = target;
            if self.h3 {
                self.st.jumped = true;
            }
        }
        Ok(())
    }

    /// Zba, Zbb, Zbs and Zbkb.
    ///
    /// *RISC-V Bit-Manipulation ISA-extensions* 1.0.0 and, for `pack`,
    /// `packh`, `brev8`, `zip` and `unzip`, *RISC-V Cryptography Extensions
    /// Volume I* 1.0.1. Each is a pure function of its operands; the register
    /// values arrive sign-extended on RV32, so anything that looks at bit
    /// positions takes the value in the guest's width first.
    #[allow(clippy::too_many_lines)]
    fn bitmanip(&mut self, op: Op, word: u32, encoding: u64) -> Result<(), Trap> {
        let xlen = self.cfg.xlen;
        let bits = xlen.bits();
        let rd = isa::rd(word);
        let a = self.x(isa::rs1(word));
        let b = self.x(isa::rs2(word));
        // The operand as an unsigned number of the guest's width.
        let u = xlen.trunc(a);
        let w = a as u32;
        // A register shift amount or bit index, and an immediate one, which
        // must fit the width.
        let index = (b & u64::from(bits - 1)) as u32;
        let shamt = isa::shamt(word);
        let imm_index = |trap: Trap| if shamt < bits { Ok(shamt) } else { Err(trap) };
        let illegal = Trap::illegal(encoding);
        let rotr = |v: u64, n: u32| match xlen {
            Xlen::Rv32 => u64::from((v as u32).rotate_right(n)),
            Xlen::Rv64 => v.rotate_right(n),
        };
        let v = match op {
            Op::Sh1add => (a << 1).wrapping_add(b),
            Op::Sh2add => (a << 2).wrapping_add(b),
            Op::Sh3add => (a << 3).wrapping_add(b),
            Op::AddUw => u64::from(w).wrapping_add(b),
            Op::Sh1addUw => (u64::from(w) << 1).wrapping_add(b),
            Op::Sh2addUw => (u64::from(w) << 2).wrapping_add(b),
            Op::Sh3addUw => (u64::from(w) << 3).wrapping_add(b),
            Op::SlliUw => u64::from(w) << imm_index(illegal)?,

            Op::Andn => a & !b,
            Op::Orn => a | !b,
            Op::Xnor => !(a ^ b),
            Op::Clz => u64::from(u.leading_zeros() - (64 - bits)),
            Op::Ctz => u64::from(u.trailing_zeros().min(bits)),
            Op::Cpop => u64::from(u.count_ones()),
            Op::Clzw => u64::from(w.leading_zeros()),
            Op::Ctzw => u64::from(w.trailing_zeros()),
            Op::Cpopw => u64::from(w.count_ones()),
            Op::Max => (a as i64).max(b as i64) as u64,
            Op::Min => (a as i64).min(b as i64) as u64,
            // Unsigned comparison of two sign-extended values orders them as
            // the originals (`Xlen::sext`).
            Op::Maxu => a.max(b),
            Op::Minu => a.min(b),
            Op::SextB => a as i8 as u64,
            Op::SextH => a as i16 as u64,
            Op::ZextH | Op::ZextHW => a & 0xffff,
            Op::Rol => rotr(u, (bits - index) % bits),
            Op::Ror => rotr(u, index),
            Op::Rori => rotr(u, imm_index(illegal)?),
            Op::Rolw => w.rotate_left(index & 31) as i32 as u64,
            Op::Rorw => w.rotate_right(index & 31) as i32 as u64,
            Op::Roriw => w.rotate_right(shamt & 31) as i32 as u64,
            Op::OrcB => {
                let mut out = 0u64;
                for byte in 0..bits / 8 {
                    if (u >> (8 * byte)) & 0xff != 0 {
                        out |= 0xff << (8 * byte);
                    }
                }
                out
            }
            Op::Rev8 => u64::from(w.swap_bytes()),
            Op::Rev8D => a.swap_bytes(),

            Op::Bclr => a & !(1 << index),
            Op::Bext => (u >> index) & 1,
            Op::Binv => a ^ (1 << index),
            Op::Bset => a | (1 << index),
            Op::Bclri => a & !(1 << imm_index(illegal)?),
            Op::Bexti => (u >> imm_index(illegal)?) & 1,
            Op::Binvi => a ^ (1 << imm_index(illegal)?),
            Op::Bseti => a | (1 << imm_index(illegal)?),

            // The low halves of the two operands, side by side.
            Op::Pack => {
                let half = bits / 2;
                let low = (1u64 << half) - 1;
                (u & low) | ((b & low) << half)
            }
            Op::Packh => (a & 0xff) | ((b & 0xff) << 8),
            Op::Packw => (((a & 0xffff) | ((b & 0xffff) << 16)) as u32) as i32 as u64,
            Op::Brev8 => {
                let mut out = 0u64;
                for byte in 0..bits / 8 {
                    let v = ((u >> (8 * byte)) as u8).reverse_bits();
                    out |= u64::from(v) << (8 * byte);
                }
                out
            }
            // RV32 only: bit `i` of the low half goes to bit `2i`, bit `i`
            // of the high half to bit `2i + 1`; `unzip` is the inverse.
            Op::Zip => {
                let mut out = 0u32;
                for i in 0..16 {
                    out |= ((w >> i) & 1) << (2 * i);
                    out |= ((w >> (i + 16)) & 1) << (2 * i + 1);
                }
                u64::from(out)
            }
            Op::Unzip => {
                let mut out = 0u32;
                for i in 0..16 {
                    out |= ((w >> (2 * i)) & 1) << i;
                    out |= ((w >> (2 * i + 1)) & 1) << (i + 16);
                }
                u64::from(out)
            }
            _ => return Err(illegal),
        };
        self.set_x(rd, v);
        Ok(())
    }

    /// The `M` extension's division rules.
    ///
    /// Volume I, "Division Operations", specifies exact results for the two
    /// cases that would otherwise be undefined, and specifies that **neither
    /// traps** — which is why there is no error return here.
    fn divide(&self, op: Op, a: u64, b: u64, bits: u32) -> u64 {
        let mask = if bits >= 64 {
            u64::MAX
        } else {
            (1u64 << bits) - 1
        };
        let min = 1u64 << (bits - 1);
        match op {
            Op::Div => {
                if b & mask == 0 {
                    u64::MAX
                } else if a & mask == min && b & mask == mask {
                    // The signed overflow case: the quotient is not
                    // representable, and the specification says the result is
                    // the dividend.
                    a
                } else {
                    ((a as i64).wrapping_div(b as i64)) as u64
                }
            }
            Op::Divu => {
                if b & mask == 0 {
                    u64::MAX
                } else if bits >= 64 {
                    a / b
                } else {
                    (a & mask) / (b & mask)
                }
            }
            Op::Rem => {
                if b & mask == 0 {
                    a
                } else if a & mask == min && b & mask == mask {
                    0
                } else {
                    ((a as i64).wrapping_rem(b as i64)) as u64
                }
            }
            _ => {
                if b & mask == 0 {
                    a
                } else if bits >= 64 {
                    a % b
                } else {
                    (a & mask) % (b & mask)
                }
            }
        }
    }

    /// One read-modify-write atomic.
    ///
    /// The `aq` and `rl` bits are decoded and not read here, and
    /// [`Exec::lock_bus`] says why: the guard taken below brackets the whole
    /// instruction with a `SeqCst` fence at each end, which subsumes both.
    fn amo(&mut self, op: Op, rd: u32, addr: u64, operand: u64) -> Result<(), Trap> {
        // Before anything else, and held to the end of the instruction:
        // `Exec::lock_bus` has why the read and the write have to be one
        // indivisible transaction and what a sibling hart saw while they were
        // not. Above the alignment check as well, so the one exit that takes
        // no access at all still gives the bus back the same way.
        let _bus = self.lock_bus();
        let bytes: u64 = if matches!(
            op,
            Op::AmoswapW
                | Op::AmoaddW
                | Op::AmoxorW
                | Op::AmoandW
                | Op::AmoorW
                | Op::AmominW
                | Op::AmomaxW
                | Op::AmominuW
                | Op::AmomaxuW
        ) {
            4
        } else {
            8
        };
        // Volume I requires an AMO's address to be naturally aligned.
        if !addr.is_multiple_of(bytes) {
            return Err(Trap {
                cause: cause::STORE_MISALIGNED,
                tval: addr,
            });
        }
        let width = Width::from_bytes(bytes).expect("4 or 8");
        // The whole access is a store, including its read. Volume II, "Machine
        // Cause Register": "store, store-conditional, and AMO instructions
        // generate store/AMO exceptions", and "Addressing and Memory
        // Protection": "AMOs never raise load page-fault exceptions. Since any
        // unreadable page is also unwritable, attempting to perform an AMO on
        // an unreadable page always raises a store page-fault exception."
        //
        // So the address is translated *as a store* before anything is read:
        // an unmapped or read-only page is refused here with the store's
        // cause, the leaf's accessed and dirty bits are set by this walk or
        // not at all, and PMP is asked about a write. Translating the read as
        // a load reported an AMO on a not-yet-faulted page as a load fault,
        // and marked a read-only page accessed on the way to refusing it.
        let phys = self.translate(addr, Access::Store, bytes)?;
        let old = self
            .read_at(addr, phys, width, Access::Load)
            .map_err(|_| Trap {
                cause: cause::STORE_ACCESS,
                tval: addr,
            })?;
        let bits = (bytes * 8) as u32;
        let apply = move |old: u64| -> u64 {
            let s_old = sign_extend(old, bytes * 8) as i64;
            let s_arg = sign_extend(operand, bytes * 8) as i64;
            let u_old = old & mask_bits(bits);
            let u_arg = operand & mask_bits(bits);
            match op {
                Op::AmoswapW | Op::AmoswapD => operand,
                Op::AmoaddW | Op::AmoaddD => old.wrapping_add(operand),
                Op::AmoxorW | Op::AmoxorD => old ^ operand,
                Op::AmoandW | Op::AmoandD => old & operand,
                Op::AmoorW | Op::AmoorD => old | operand,
                Op::AmominW | Op::AmominD => {
                    if s_old < s_arg {
                        old
                    } else {
                        operand
                    }
                }
                Op::AmomaxW | Op::AmomaxD => {
                    if s_old > s_arg {
                        old
                    } else {
                        operand
                    }
                }
                Op::AmominuW | Op::AmominuD => {
                    if u_old < u_arg {
                        old
                    } else {
                        operand
                    }
                }
                _ => {
                    if u_old > u_arg {
                        old
                    } else {
                        operand
                    }
                }
            }
        };
        // An AMO writes the reservation set, so it breaks any reservation
        // covering the same location.
        if let Some(reserved) = self.st.reservation
            && reserved >> 3 == addr >> 3
        {
            self.st.reservation = None;
        }
        // The write is the read-modify-write itself where the word is plain
        // RAM (`Exec::write_amo`): `old` above is what the bookkeeping read
        // saw, and the word's value when the write lands is what the AMO
        // returns.
        let old = self
            .write_amo(addr, width, apply(old), apply)?
            .unwrap_or(old);
        self.set_x(rd, sign_extend(old, bytes * 8));
        Ok(())
    }

    /// Bring `Csrs::mtime` to the platform timer's value at this hart's own
    /// position, for an instruction that is about to read `time`.
    ///
    /// A no-op without a counter (a board that wired only a cell, or none) or
    /// without a cursor (a hart nobody scheduled): the per-step sample is then
    /// all there is, exactly as before. See `core::sched::LiveCounter` for why
    /// the value can neither run ahead of the device's comparators nor behind
    /// an earlier read.
    fn refresh_time(&mut self) {
        if let (Some(counter), Some(cursor)) = (&self.timing.counter, &self.timing.cursor) {
            self.st.csrs.mtime = counter.read_at(cursor, self.here());
        }
    }

    /// A CSR read-modify-write.
    ///
    /// Volume I, "CSR Instructions": the *read* side effect is skipped when
    /// `rd` is `x0` for the write forms, and the *write* side effect is
    /// skipped when the source is `x0` or a zero immediate — which is what
    /// makes `csrr` and `csrw` safe on registers with read or write side
    /// effects.
    ///
    /// # Where `time` comes from
    ///
    /// `Csrs::mtime` is not a counter this hart owns. It is a copy of the cell
    /// the CLINT publishes — `mtime` at the CLINT's own tick — taken once per
    /// [`Hart::step`](super::Hart::step). That sample is only as fresh as the
    /// CLINT, which is caught up when somebody touches it and at a scheduler
    /// round's close, and on a crystal two harts share not even when this
    /// hart touches it. So on a board that wired a counter
    /// (`Hart::attach_counter`), an instruction that *reads* `time` first
    /// replaces the sample with `mtime` at this hart's own position
    /// ([`Exec::refresh_time`]), and only then reads the register. The
    /// position is `State::cycles`, which every engine agrees on at every
    /// instruction boundary, so the value is engine-independent as well as
    /// current.
    ///
    /// The sample is still taken per step, because a CSR instruction is
    /// outside the lifted subset (`super::lift` admits none, so a block always
    /// ends before one and `engine::advance` resamples on re-entry) — the
    /// refresh above is what keeps `time` moving *within* a round, the sample
    /// what keeps `csrs.mtime` level at a snapshot. Lift a CSR read one day and
    /// both have to move with it: a guest can observe a stale one by storing
    /// to the memory-mapped `mtime` and reading `time` in the next
    /// instruction, which is what
    /// `dev::riscv::tests::a_guest_write_to_mtime_is_visible_to_the_very_next_rdtime`
    /// asserts on every engine the build has.
    fn csr_access(&mut self, op: Op, word: u32, encoding: u64) -> Result<(), Trap> {
        let num = isa::csr(word);
        let rd = isa::rd(word);
        let rs1 = isa::rs1(word);
        let immediate = matches!(op, Op::Csrrwi | Op::Csrrsi | Op::Csrrci);
        let source = if immediate {
            u64::from(rs1)
        } else {
            self.x(rs1)
        };
        let write_form = matches!(op, Op::Csrrw | Op::Csrrwi);
        let will_write = write_form || rs1 != 0;
        let will_read = !write_form || rd != 0;

        if self.cfg.ext.xh3irq && (csr::num::MEIEA..=csr::num::MEICONTEXT).contains(&num) {
            // Machine-mode registers with side effects of their own, and
            // array registers indexed by the operand rather than by the
            // value written (`Csrs::h3_irq_access`).
            if self.st.csrs.priv_mode != Priv::Machine {
                return Err(Trap::illegal(encoding));
            }
            let levels = self.lines.irq();
            let clear = matches!(op, Op::Csrrc | Op::Csrrci);
            // The operand is zero when the instruction writes nothing: it is
            // `x0`, or a zero immediate.
            let old = self.st.csrs.h3_irq_access(
                num,
                source,
                |old| match op {
                    Op::Csrrw | Op::Csrrwi => source,
                    Op::Csrrs | Op::Csrrsi => old | source,
                    _ => old & !source,
                },
                will_write,
                will_read,
                clear,
                levels,
            );
            if will_read {
                self.set_x(rd, old);
            }
            return Ok(());
        }

        if will_read && matches!(num, csr::num::TIME | csr::num::TIMEH) {
            self.refresh_time();
        }
        let pending = self.mip();
        let old = if will_read {
            Some(
                self.st
                    .csrs
                    .read(num, pending)
                    .ok_or(Trap::illegal(encoding))?,
            )
        } else {
            // Still check the register exists and is reachable, so a bad
            // number is illegal even when nothing is read.
            self.st
                .csrs
                .read(num, pending)
                .ok_or(Trap::illegal(encoding))?;
            None
        };
        if will_write {
            let mut current = old.unwrap_or_else(|| self.st.csrs.read(num, pending).unwrap_or(0));
            if num == csr::num::MIP {
                // What was *read* has the controller's line ORed into SEIP;
                // what is modified does not. Volume II: "the signal from the
                // interrupt controller is not used to calculate the value
                // written to SEIP. Only the software-writable SEIP bit
                // participates in the read-modify-write sequence of a CSRRS
                // or CSRRC instruction."
                current = (current & !irq::SEI) | (self.lines.software() & irq::SEI);
            }
            let value = match op {
                Op::Csrrw | Op::Csrrwi => source,
                Op::Csrrs | Op::Csrrsi => current | source,
                _ => current & !source,
            };
            let updated = self
                .st
                .csrs
                .write(num, value)
                .ok_or(Trap::illegal(encoding))?;
            if let Some(write) = updated {
                // Only the bits the write owns, and atomically: `pending`
                // above is a read from before a sibling hart or an interrupt
                // controller may have moved a machine bit (`Lines::write`).
                self.lines.write(write);
            }
            if matches!(num, csr::num::MINSTRET | csr::num::MINSTRETH) {
                self.wrote_instret = true;
            }
        }
        if let Some(v) = old {
            self.set_x(rd, v);
        }
        Ok(())
    }

    /// Resolve an instruction's rounding mode against `fcsr.frm`, as this
    /// architecture's floating-point environment.
    ///
    /// An `rm` field of 7 means "dynamic"; a reserved mode in either place
    /// makes the instruction illegal, which is the only way a program finds
    /// out it wrote nonsense to `frm`. Everything else about how RISC-V wants
    /// arithmetic done — one canonical NaN, exact subnormals, tininess after
    /// rounding, saturating conversions — is [`Env::RISCV`], so the rounding
    /// direction is the only part an instruction chooses.
    fn rounding(&self, word: u32) -> Option<Env> {
        let field = isa::funct3(word);
        let mode = if field == 7 {
            ((self.st.csrs.fcsr >> 5) & 7) as u32
        } else {
            field
        };
        Round::from_riscv_rm(mode).map(|r| Env::RISCV.round(r))
    }

    /// Every `F` and `D` instruction.
    #[allow(clippy::too_many_lines)]
    fn float(&mut self, op: Op, word: u32, encoding: u64) -> Result<(), Trap> {
        let rd = isa::rd(word);
        let rs1 = isa::rs1(word);
        let rs2 = isa::rs2(word);
        let rs3 = isa::rs3(word);

        // The instructions whose funct3 is a rounding mode rather than an
        // opcode field resolve it up front, so a reserved mode is illegal
        // before anything is computed.
        let rm = || self.rounding(word).ok_or(Trap::illegal(encoding));

        match op {
            Op::Flw | Op::Fld => {
                let addr = self
                    .cfg
                    .xlen
                    .trunc(self.x(rs1).wrapping_add(isa::imm_i(word) as u64));
                if op == Op::Flw {
                    let v = self.load(addr, 4)?;
                    self.set_fs(rd, v);
                } else {
                    let v = self.load(addr, 8)?;
                    self.set_f(rd, v);
                }
            }
            Op::Fsw | Op::Fsd => {
                let addr = self
                    .cfg
                    .xlen
                    .trunc(self.x(rs1).wrapping_add(isa::imm_s(word) as u64));
                if op == Op::Fsw {
                    let v = self.f(rs2);
                    self.store(addr, 4, v)?;
                } else {
                    let v = self.f(rs2);
                    self.store(addr, 8, v)?;
                }
            }

            Op::FaddS | Op::FsubS | Op::FmulS | Op::FdivS => {
                let rm = rm()?;
                let (x, y) = (self.fs(rs1), self.fs(rs2));
                let (v, f) = match op {
                    Op::FaddS => float::add::<B32>(x, y, rm),
                    Op::FsubS => float::sub::<B32>(x, y, rm),
                    Op::FmulS => float::mul::<B32>(x, y, rm),
                    _ => float::div::<B32>(x, y, rm),
                };
                self.set_fs(rd, v);
                self.raise(f);
            }
            Op::FaddD | Op::FsubD | Op::FmulD | Op::FdivD => {
                let rm = rm()?;
                let (x, y) = (self.f(rs1), self.f(rs2));
                let (v, f) = match op {
                    Op::FaddD => float::add::<B64>(x, y, rm),
                    Op::FsubD => float::sub::<B64>(x, y, rm),
                    Op::FmulD => float::mul::<B64>(x, y, rm),
                    _ => float::div::<B64>(x, y, rm),
                };
                self.set_f(rd, v);
                self.raise(f);
            }
            Op::FsqrtS => {
                let rm = rm()?;
                let (v, f) = float::sqrt::<B32>(self.fs(rs1), rm);
                self.set_fs(rd, v);
                self.raise(f);
            }
            Op::FsqrtD => {
                let rm = rm()?;
                let (v, f) = float::sqrt::<B64>(self.f(rs1), rm);
                self.set_f(rd, v);
                self.raise(f);
            }

            Op::FmaddS | Op::FmsubS | Op::FnmsubS | Op::FnmaddS => {
                let rm = rm()?;
                // Volume I defines FNMSUB as -(a*b) + c and FNMADD as
                // -(a*b) - c, which is exactly a fused multiply-add with the
                // signs of the first multiplicand and of the addend flipped.
                let sign = B32::SIGN;
                let (x, y, z) = (self.fs(rs1), self.fs(rs2), self.fs(rs3));
                let (x, z) = match op {
                    Op::FmaddS => (x, z),
                    Op::FmsubS => (x, z ^ sign),
                    Op::FnmsubS => (x ^ sign, z),
                    _ => (x ^ sign, z ^ sign),
                };
                let (v, f) = float::fma::<B32>(x, y, z, rm);
                self.set_fs(rd, v);
                self.raise(f);
            }
            Op::FmaddD | Op::FmsubD | Op::FnmsubD | Op::FnmaddD => {
                let rm = rm()?;
                let sign = B64::SIGN;
                let (x, y, z) = (self.f(rs1), self.f(rs2), self.f(rs3));
                let (x, z) = match op {
                    Op::FmaddD => (x, z),
                    Op::FmsubD => (x, z ^ sign),
                    Op::FnmsubD => (x ^ sign, z),
                    _ => (x ^ sign, z ^ sign),
                };
                let (v, f) = float::fma::<B64>(x, y, z, rm);
                self.set_f(rd, v);
                self.raise(f);
            }

            Op::FsgnjS | Op::FsgnjnS | Op::FsgnjxS => {
                let (x, y) = (self.fs(rs1), self.fs(rs2));
                let sign = match op {
                    Op::FsgnjS => y & B32::SIGN,
                    Op::FsgnjnS => !y & B32::SIGN,
                    _ => (x ^ y) & B32::SIGN,
                };
                self.set_fs(rd, (x & !B32::SIGN) | sign);
            }
            Op::FsgnjD | Op::FsgnjnD | Op::FsgnjxD => {
                let (x, y) = (self.f(rs1), self.f(rs2));
                let sign = match op {
                    Op::FsgnjD => y & B64::SIGN,
                    Op::FsgnjnD => !y & B64::SIGN,
                    _ => (x ^ y) & B64::SIGN,
                };
                self.set_f(rd, (x & !B64::SIGN) | sign);
            }

            Op::FminS | Op::FmaxS => {
                let (x, y) = (self.fs(rs1), self.fs(rs2));
                let (v, f) = if op == Op::FminS {
                    float::min::<B32>(x, y, Env::RISCV)
                } else {
                    float::max::<B32>(x, y, Env::RISCV)
                };
                self.set_fs(rd, v);
                self.raise(f);
            }
            Op::FminD | Op::FmaxD => {
                let (x, y) = (self.f(rs1), self.f(rs2));
                let (v, f) = if op == Op::FminD {
                    float::min::<B64>(x, y, Env::RISCV)
                } else {
                    float::max::<B64>(x, y, Env::RISCV)
                };
                self.set_f(rd, v);
                self.raise(f);
            }

            Op::FeqS | Op::FltS | Op::FleS => {
                let (x, y) = (self.fs(rs1), self.fs(rs2));
                let (v, f) = match op {
                    Op::FeqS => float::eq::<B32>(x, y),
                    Op::FltS => float::lt::<B32>(x, y),
                    _ => float::le::<B32>(x, y),
                };
                self.set_x(rd, u64::from(v));
                self.raise(f);
            }
            Op::FeqD | Op::FltD | Op::FleD => {
                let (x, y) = (self.f(rs1), self.f(rs2));
                let (v, f) = match op {
                    Op::FeqD => float::eq::<B64>(x, y),
                    Op::FltD => float::lt::<B64>(x, y),
                    _ => float::le::<B64>(x, y),
                };
                self.set_x(rd, u64::from(v));
                self.raise(f);
            }

            Op::FclassS => self.set_x(rd, float::classify::<B32>(self.fs(rs1)).riscv_fclass()),
            Op::FclassD => self.set_x(rd, float::classify::<B64>(self.f(rs1)).riscv_fclass()),

            Op::FcvtSD => {
                let rm = rm()?;
                let (v, f) = float::convert::<B64, B32>(self.f(rs1), rm);
                self.set_fs(rd, v);
                self.raise(f);
            }
            Op::FcvtDS => {
                let rm = rm()?;
                let (v, f) = float::convert::<B32, B64>(self.fs(rs1), rm);
                self.set_f(rd, v);
                self.raise(f);
            }

            Op::FcvtWS | Op::FcvtWuS | Op::FcvtLS | Op::FcvtLuS => {
                let rm = rm()?;
                let x = self.fs(rs1);
                let (v, f) = match op {
                    Op::FcvtWS => {
                        let (v, f) = float::to_signed::<B32>(x, 32, rm);
                        (v as u64, f)
                    }
                    // Even the unsigned word conversions sign-extend their
                    // result to XLEN, which Volume I calls out because it is
                    // surprising.
                    Op::FcvtWuS => {
                        let (v, f) = float::to_unsigned::<B32>(x, 32, rm);
                        (v as u32 as i32 as u64, f)
                    }
                    Op::FcvtLS => {
                        let (v, f) = float::to_signed::<B32>(x, 64, rm);
                        (v as u64, f)
                    }
                    _ => float::to_unsigned::<B32>(x, 64, rm),
                };
                self.set_x(rd, v);
                self.raise(f);
            }
            Op::FcvtWD | Op::FcvtWuD | Op::FcvtLD | Op::FcvtLuD => {
                let rm = rm()?;
                let x = self.f(rs1);
                let (v, f) = match op {
                    Op::FcvtWD => {
                        let (v, f) = float::to_signed::<B64>(x, 32, rm);
                        (v as u64, f)
                    }
                    Op::FcvtWuD => {
                        let (v, f) = float::to_unsigned::<B64>(x, 32, rm);
                        (v as u32 as i32 as u64, f)
                    }
                    Op::FcvtLD => {
                        let (v, f) = float::to_signed::<B64>(x, 64, rm);
                        (v as u64, f)
                    }
                    _ => float::to_unsigned::<B64>(x, 64, rm),
                };
                self.set_x(rd, v);
                self.raise(f);
            }
            Op::FcvtSW | Op::FcvtSWu | Op::FcvtSL | Op::FcvtSLu => {
                let rm = rm()?;
                let x = self.x(rs1);
                let (v, f) = match op {
                    Op::FcvtSW => float::from_signed::<B32>(x as i64, 32, rm),
                    Op::FcvtSWu => float::from_unsigned::<B32>(x, 32, rm),
                    Op::FcvtSL => float::from_signed::<B32>(x as i64, 64, rm),
                    _ => float::from_unsigned::<B32>(x, 64, rm),
                };
                self.set_fs(rd, v);
                self.raise(f);
            }
            Op::FcvtDW | Op::FcvtDWu | Op::FcvtDL | Op::FcvtDLu => {
                let rm = rm()?;
                let x = self.x(rs1);
                let (v, f) = match op {
                    Op::FcvtDW => float::from_signed::<B64>(x as i64, 32, rm),
                    Op::FcvtDWu => float::from_unsigned::<B64>(x, 32, rm),
                    Op::FcvtDL => float::from_signed::<B64>(x as i64, 64, rm),
                    _ => float::from_unsigned::<B64>(x, 64, rm),
                };
                self.set_f(rd, v);
                self.raise(f);
            }

            // The moves are bit copies and raise nothing: they do not
            // interpret the value at all, which is why FMV.X.W of a signaling
            // NaN is silent.
            Op::FmvXW => self.set_x(rd, self.f(rs1) as u32 as i32 as u64),
            Op::FmvWX => self.set_fs(rd, self.x(rs1)),
            Op::FmvXD => self.set_x(rd, self.f(rs1)),
            Op::FmvDX => self.set_f(rd, self.x(rs1)),

            _ => return Err(Trap::illegal(encoding)),
        }
        Ok(())
    }
}

/// Sign-extend the low `bits` of a value to 64 bits.
#[inline]
fn sign_extend(value: u64, bits: u64) -> u64 {
    if bits >= 64 {
        value
    } else {
        let shift = 64 - bits as u32;
        (((value << shift) as i64) >> shift) as u64
    }
}

/// A mask of the low `bits` bits.
#[inline]
fn mask_bits(bits: u32) -> u64 {
    if bits >= 64 {
        u64::MAX
    } else {
        (1u64 << bits) - 1
    }
}
