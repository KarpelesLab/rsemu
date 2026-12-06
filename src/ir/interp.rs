//! The portable IR interpreter backend.
//!
//! `ROADMAP.md` §9 lists this alongside the host code generators, "so an
//! unsupported host degrades in speed rather than failing to run", and §11's
//! target table has a bare-metal row whose engine it is. It is therefore the
//! one backend that must build wherever the IR does — `no_std + alloc`, and
//! with **no `unsafe` at all**: the crate's six sanctioned opt-ins
//! (CLAUDE.md, "`unsafe`") include the JIT's code buffer, which is in `jit/`,
//! and nothing here needs one.
//!
//! It is also the JIT's oracle. CLAUDE.md's "CPU cores" rule makes the guest
//! interpreter the oracle for its own frontend; one level down, this backend
//! is the oracle for every host backend, because a block executed here and the
//! same block executed as generated code must agree on temporaries, on guest
//! memory, and — decision 2 in the module docs — on the tick count, or the
//! phase-5 state-hash gate fails.
//!
//! # Shape
//!
//! [`Interp::run`] takes a [`Block`] and something that owns guest state, and
//! returns why the block stopped ([`Outcome`]). Everything the IR cannot do
//! itself goes through [`IrHost`]: the guest register file, guest memory, the
//! tick counter, and helper calls. The interpreter holds only the temporaries.
//!
//! Values live as `u128` masked to their temporary's type, always — an `i32`
//! temporary is never allowed to carry bits above 32, so every op may assume
//! canonical inputs and each one masks its own output exactly once.
//!
//! # The two decisions this backend has to honour
//!
//! * **[`Opcode::CHARGE`] charges exactly.** The immediate is handed to
//!   [`IrHost::charge`] unrounded and unbatched, at the point it appears.
//! * **[`Opcode::INSN_START`] is a barrier, and it is *lazy*.** The boundary
//!   is announced, and the live `(slot, temp)` mapping is remembered rather
//!   than written out. Architectural state is materialized through
//!   [`IrHost::write_slot`] only when something can observe it — see
//!   "Materializing guest state" below. That is `ROADMAP.md` §9's design
//!   verbatim (*"on a fault, the runtime … materializes the architectural
//!   state from the recorded mapping"*), and it is what lets a guest register
//!   stay in a temporary across a whole superblock instead of being written
//!   back once per guest instruction.
//!
//! # Materializing guest state
//!
//! Between boundaries the host's slot storage is **stale**: the truth is in
//! the temporaries the current [`InsnStart::live`] mapping names. The
//! interpreter publishes that mapping — exactly once, whatever happens
//! afterwards — immediately before any of:
//!
//! * returning an [`Outcome`] or an [`Error`] from [`Interp::run`], which
//!   covers every exit, every fault and every unsupported op;
//! * [`IrHost::call_helper`], because a helper is arbitrary Rust that may read
//!   the guest's registers;
//! * [`IrHost::read_slot`] for a slot the current mapping binds, so a
//!   [`Opcode::GET_SLOT`] can never read a value a temporary has superseded.
//!
//! Nothing else can see guest state. [`IrHost::load`], [`IrHost::store`] and
//! [`IrHost::rmw`] reach guest *memory*, which no design in this crate lets a
//! device use to read a CPU's register file, and [`IrHost::insn_start`] is
//! told the boundary's PC and tick column directly.
//!
//! The saving is the point: a 64-instruction trace with fifteen live registers
//! wrote roughly nine hundred slots eagerly and writes fifteen now.
//!
//! # Leaving a block part-way through
//!
//! [`IrHost::spent`] is asked at every boundary but the block's first, and a
//! `true` stops the block with [`Outcome::Spent`]. That is the answer to the
//! oldest complaint against this design: a caller with a tick budget used to
//! have to prove a block's **worst case** fitted before the block could start,
//! because once started it ran to a terminator — and on a real x86 guest that
//! guard, not the unlifted encodings, was the dominant reason the interpreter
//! ran at all.
//!
//! Nothing new has to be reconstructed to stop here, which is why the boundary
//! is the boundary rather than "wherever the count runs out". Everything a
//! mid-block stop needs is what a mid-block **fault** already needed:
//!
//! * the live mapping publishes the architectural registers;
//! * [`InsnStart::pc`] is the guest PC of an instruction that has not started;
//! * the ticks charged are the ticks its predecessors spent, because
//!   [`Opcode::CHARGE`] charges where it is written.
//!
//! So the two engines stop at the same guest instruction with the same state,
//! and a caller can hand a block a budget it might not fit instead of refusing
//! it one it probably would have.
//!
//! What it is *not* is free of a precondition, and the precondition is not the
//! one [`InsnStart::live`] states. That invariant is about monotonicity — once
//! a boundary names a slot every later boundary names it too — and a frontend
//! can keep it while leaving a boundary from which the guest cannot be
//! resumed, because a slot **no** boundary has named yet may still be stale in
//! the host. `cpu::x86::lift` under `Flags::Elide` does exactly that with the
//! arithmetic flags. [`IrHost::spent`] states it in full; a frontend whose
//! guest stops booting when a core adopts this should read it first.
//!
//! # Where this backend has to *choose*
//!
//! Two things the IR deliberately leaves open, decided here and only here:
//!
//! * **Out-of-range shifts.** [`Opcode::SHL`], [`Opcode::SHR`] and
//!   [`Opcode::SAR`] are documented as undefined when the amount is at least
//!   the type's width, because every guest disagrees and each frontend emits
//!   its own guard. This backend takes the *mathematical* result — zero, or an
//!   all-ones sign fill for [`Opcode::SAR`] — rather than the mask-the-count
//!   behaviour x86-64 and aarch64 give for free. That is the useful choice for
//!   an oracle: a frontend that forgot its guard then **diverges** from the
//!   masking host backends and the differential test reports it, where copying
//!   x86's masking would hide the same bug until it reached a host that does
//!   not mask.
//! * **Where the bitfield ops keep their position and length.** An `Inst` has
//!   one immediate and one `aux` word, and [`Opcode::DEPOSIT`] and
//!   [`Opcode::EXTRACT`] need two numbers, so they are packed into `aux` by
//!   [`bitfield_aux`](crate::ir::bitfield_aux). A backend-local convention is
//!   not where this belongs;
//!   it is recorded here until the first frontend says what it wants.

use crate::core::error::{BusError, Error, Result};
use crate::core::space::MemResult;
use crate::core::sync::Ordering;
use crate::core::value::Width;
use crate::ir::block::{Block, InsnStart, Inst, RegSlot};
use crate::ir::op::{
    AccessKind, Cond, MemOp, Opcode, Sign, bitfield_parts, helper_id, helper_is_pure,
};
use crate::ir::types::{Temp, Type};
use alloc::format;
use alloc::vec::Vec;

/// A run of guest instruction boundaries and the charges between them, as
/// [`IrHost::stretch`] is handed one.
///
/// What a backend that defers its bookkeeping knows statically about the
/// events between two points the host can observe: at least one boundary,
/// nothing but charges around them. See [`IrHost::headroom`] for when one is
/// used and what a host promises by accepting it.
#[derive(Debug, Clone, Copy)]
#[non_exhaustive]
pub struct Stretch<'a> {
    /// The ticks charged ahead of [`Stretch::last`], summed.
    pub before: u64,
    /// The boundary announced immediately ahead of [`Stretch::last`], when the
    /// stretch holds two or more.
    pub prev: Option<&'a InsnStart>,
    /// The last boundary of the stretch: the guest instruction the host is
    /// standing in when the stretch ends.
    pub last: &'a InsnStart,
    /// The ticks charged after [`Stretch::last`], summed.
    pub after: u64,
    /// How many boundaries the stretch passes, [`Stretch::last`] among them:
    /// at least one. A host whose boundaries keep nothing but the last two
    /// needs no more than that; one that counts its boundaries — a core
    /// whose every instruction closes a step of its own — needs this too.
    pub count: u64,
}

/// Everything the IR cannot do for itself.
///
/// Deliberately small: the guest register file, guest memory, the tick
/// counter, and a way out to code written in Rust. A host implements it over
/// whatever it already has — a CPU core's registers plus an address space, a
/// differential test's scratch arrays — and the interpreter never looks inside
/// any of it.
///
/// `&mut self` throughout, because this is per-CPU execution state reached
/// from one thread at a time, not a device shared between them.
pub trait IrHost {
    /// Read a slot of guest architectural state.
    ///
    /// A [`RegSlot`] is an opaque index into the *host's* slot space: the
    /// frontend numbers it and the backend never interprets the numbering.
    ///
    /// Called for [`Opcode::GET_SLOT`], which is how a block names a guest
    /// register it did not compute — a frontend materializes the state it
    /// reads into temporaries and publishes it back at each boundary, and this
    /// is the materializing half.
    ///
    /// Two other consumers read the same slot space through the same trait,
    /// and should: the fault handler that reconstructs architectural state
    /// from an [`InsnStart`], and the differential harness that compares this
    /// backend against another. The first of those is
    /// `cpu::riscv::differential`, which runs a lifted RISC-V block here and
    /// against the guest's own interpreter.
    fn read_slot(&mut self, slot: RegSlot) -> u128;

    /// Write a slot of guest architectural state.
    ///
    /// Called for every live pair at an [`Opcode::INSN_START`], before the
    /// boundary is announced.
    fn write_slot(&mut self, slot: RegSlot, value: u128);

    /// Perform a guest load.
    ///
    /// The value comes back zero-extended in the low [`MemOp::size`] bits; the
    /// interpreter applies [`MemOp::sign`] and widens to the destination type,
    /// so a host implements one width-driven read and nothing else.
    ///
    /// # Errors
    ///
    /// Whatever the bus said. The interpreter stops the block and reports it.
    fn load(&mut self, mem: &MemOp, addr: u64) -> MemResult<u64>;

    /// Perform a guest store. `value` is already truncated to [`MemOp::size`].
    ///
    /// # Errors
    ///
    /// Whatever the bus said.
    fn store(&mut self, mem: &MemOp, addr: u64, value: u64) -> MemResult;

    /// Charge guest ticks.
    ///
    /// Exactly what [`Opcode::CHARGE`] said, where it said it. The count is a
    /// hashed output rather than a budget (module docs, decision 2), so a host
    /// that rounds or batches produces a different state hash from the
    /// interpreter for the same guest.
    ///
    /// A *backend* may sum the charges of several guest instructions into one
    /// call, but only for a host that has said its counter can take it — see
    /// [`IrHost::headroom`] — and never across a point where the host could
    /// observe the difference.
    fn charge(&mut self, ticks: u64);

    /// A guest instruction boundary has been reached.
    ///
    /// The live slots have **not** been published: they are materialized
    /// lazily, at the points the module docs list, so a host may not read its
    /// own slot storage from here and expect the boundary's state. What it may
    /// read is what it is handed — [`InsnStart::pc`] and [`InsnStart::ticks`]
    /// — which is what a host records so that a fault taken before the next
    /// boundary is delivered at the architecturally correct place.
    fn insn_start(&mut self, mark: &InsnStart);

    /// Whether this host's tick allowance is spent, asked at a guest
    /// instruction boundary.
    ///
    /// **The seam that lets a block leave part-way through.** A backend asks
    /// it immediately after [`IrHost::insn_start`], at every boundary but the
    /// block's first, and stops the block with [`Outcome::Spent`] when the
    /// answer is `true` — architectural state materialized from that
    /// boundary's mapping, the guest standing at [`InsnStart::pc`], and the
    /// ticks charged being exactly the ones that instruction's predecessors
    /// spent.
    ///
    /// The default is `false`: a host with no allowance of its own never
    /// stops a block part-way, which is the behaviour every host had before
    /// this method existed. It is `&self` — alone in this trait — because it
    /// is an observation and not an action: a boundary is not a place where a
    /// host may do anything, and the two backends ask it a different number of
    /// times on paths that must stay indistinguishable.
    ///
    /// # What a host that overrides it owes
    ///
    /// The answer must be a function of ticks this host has already charged,
    /// and monotone: once `true`, `true` until the run ends. A host that
    /// answered `true` and then `false` again would stop a block at a boundary
    /// its own interpreter would have run through, and the two engines would
    /// part company about where the quantum ended — which is the whole thing
    /// the mechanism exists to keep exact.
    ///
    /// It is asked at a boundary and nowhere else, so it costs a host nothing
    /// to make it a comparison of two fields; a host that has to compute
    /// something here is on the hot path and will feel it.
    ///
    /// # And what its *frontend* owes, which is the trap
    ///
    /// **Every boundary's live mapping must be architecturally complete**, not
    /// merely monotone. [`InsnStart::live`]'s stated invariant — once a
    /// boundary names a slot, every later boundary reachable from it names it
    /// too — is weaker than that, and a frontend can satisfy it while leaving
    /// a boundary unresumable.
    ///
    /// `cpu::x86::lift` is the worked example and it cost a Linux guest a boot
    /// to find. Under `Flags::Elide` a boundary **omits** the flags the
    /// instruction it begins is about to write, on the grounds that nothing
    /// between here and the overwrite can observe them — and the dead-code
    /// pass then deletes the arithmetic that would have produced them. That is
    /// sound for a block that runs to its terminator, and sound for a fault
    /// (elision is refused for any instruction that can take one). It is
    /// **not** sound for a block that leaves: the guest resumes with an
    /// interrupt able to push a stale `EFLAGS`, and the interpreter and the
    /// JIT end the quantum with different flags. Measured, the elision is
    /// worth 2.8% of host instructions and this seam is worth 9.4%, so the
    /// frontend goes eager — but the choice is the frontend's and it has to be
    /// made deliberately, because nothing here can check it.
    ///
    /// The one incompleteness the backends handle themselves is the **exit**
    /// boundary, whose [`InsnStart::pc`] is a placeholder when the successor
    /// is computed. Neither backend leaves at one.
    #[inline]
    fn spent(&self) -> bool {
        false
    }

    /// How many more ticks this host can be charged before [`IrHost::spent`]
    /// turns `true`, or `None` for a host that does not say.
    ///
    /// **The batched half of the boundary seam.** A backend that defers its
    /// bookkeeping replays a *stretch* of it at a time — the boundaries and
    /// charges of the guest instructions between two points where the host
    /// could observe anything — and without this it has to ask
    /// [`IrHost::spent`] after every one, because that is the only way to
    /// learn where the allowance ran out. With it the question is asked once:
    /// the charges of a stretch are static, so a stretch that needs fewer
    /// ticks than the headroom cannot stop at any boundary inside it, and the
    /// whole of it is handed over in one [`IrHost::stretch`] call. A stretch
    /// that might stop is replayed event by event exactly as before, so where
    /// a block leaves — and with what charged — does not depend on which path
    /// was taken. `ir`'s module docs, decision 2, have what this is worth.
    ///
    /// The default is `None`, and a host that returns it is replayed one
    /// event at a time: [`IrHost::charge`] once per [`Opcode::CHARGE`],
    /// [`IrHost::insn_start`] once per boundary. That is still the contract
    /// [`Interp`] runs every host under, which is why it stays the oracle.
    ///
    /// # What a host that answers `Some` promises
    ///
    /// Three things, none of which a backend can check:
    ///
    /// * **`spent()` is exactly `headroom() == Some(0)`**, and a
    ///   `charge(n)` lowers the headroom by exactly `n`, saturating at zero.
    ///   Nothing else that happens inside a stretch moves it — a stretch
    ///   contains boundaries and charges and no access.
    /// * **Charging is additive**: `charge(a)` then `charge(b)` leaves the
    ///   host where `charge(a + b)` does, and `charge(0)` changes nothing.
    /// * **[`IrHost::insn_start`] keeps nothing older than the last two
    ///   boundaries**, and reads no tick count but the one current when the
    ///   *last* of a run is announced. So a run of boundaries with only
    ///   charges between them may be announced as its last two.
    ///
    /// A host may also answer **less** than its distance to `spent` — never
    /// more. A backend compares the headroom with what a stretch needs and
    /// nothing else, so an understated one only ever sends a stretch to the
    /// event loop that could have been taken whole; it is how a host says a
    /// stretch past some point would be one it cannot take in one call
    /// (`cpu::arm::v7m`'s, whose every instruction closes a step of its own,
    /// bounds it by where SysTick would wrap). And a host whose boundaries
    /// keep more than the last two — that one closes a step at every
    /// boundary — owes the third promise only for its own
    /// [`IrHost::stretch`], which it then overrides, reading
    /// [`Stretch::count`].
    ///
    /// All four engines in `cpu/` satisfy these by construction — a tick
    /// counter that only adds, and a boundary record that is one or two PCs —
    /// and each says so where it overrides this.
    #[inline]
    fn headroom(&self) -> Option<u64> {
        None
    }

    /// Take a whole [`Stretch`] of deferred bookkeeping in one call.
    ///
    /// Called only on a host whose [`IrHost::headroom`] answered `Some` and
    /// only for a stretch that fits inside it, so no boundary in it could
    /// have stopped the block. The default is the stretch spelled out through
    /// the per-event methods, under exactly the equivalences that method's
    /// documentation promises; a host overrides it only to do less.
    #[inline]
    fn stretch(&mut self, stretch: &Stretch<'_>) {
        if stretch.before != 0 {
            self.charge(stretch.before);
        }
        if let Some(prev) = stretch.prev {
            self.insn_start(prev);
        }
        self.insn_start(stretch.last);
        if stretch.after != 0 {
            self.charge(stretch.after);
        }
    }

    /// Perform an atomic read-modify-write, returning the value the location
    /// held before it.
    ///
    /// One method for the whole family, selected by `op`, because eleven trait
    /// methods that differ only in an operator is not a small trait. The
    /// conventions:
    ///
    /// * [`Opcode::CMPXCHG`] — swap in `arg` if the location holds `compare`;
    ///   return the previous value either way.
    /// * [`Opcode::XCHG`] and the `FETCH_*` family — combine `arg` into the
    ///   location, return the previous value. `compare` is unused.
    /// * [`Opcode::LD_EXCL`] — take a reservation and return the value.
    /// * [`Opcode::ST_EXCL`] — store `arg` if the reservation still holds;
    ///   return `1` if the store happened and `0` if it did not. Frontends
    ///   invert as their ISA requires: ARM's `STREX` and RISC-V's `SC` both
    ///   write **zero** on success.
    ///
    /// # Errors
    ///
    /// Whatever the bus said. Defaulted to [`BusError::BadAccess`] so a host
    /// with no atomics — a single-core 8-bit machine, most of our guests —
    /// implements nothing.
    fn rmw(
        &mut self,
        op: Opcode,
        mem: &MemOp,
        addr: u64,
        arg: u64,
        compare: u64,
    ) -> MemResult<u64> {
        let _ = (op, mem, addr, arg, compare);
        Err(BusError::BadAccess)
    }

    /// A memory fence: the guest asked for ordering stronger than its own
    /// baseline, and this is where the host is made to give it.
    ///
    /// The default is a real [`SeqCst`](Ordering::SeqCst) fence rather than
    /// nothing, and the difference is the *host*, not this interpreter. A
    /// guest instruction's accesses do leave in program order — they are
    /// separate calls through `SpaceView::write_span` and nothing here
    /// reorders them — but each one becomes a **relaxed** host atomic, so the
    /// host's own model applies underneath. On an x86-64 host that leaves
    /// store-then-load visible, which is exactly the reordering a guest
    /// `MFENCE`, `DMB` or `FENCE` was executed to defeat; on an AArch64 host
    /// store-store and load-load go as well. Dropping the guest's barrier
    /// therefore hands it back the relaxation it just paid to remove.
    ///
    /// `SeqCst` because it is the only ordering that also forbids the
    /// store-load case: an `AcqRel` fence does not. It costs one host fence on
    /// a path a guest reaches only by executing a barrier, and nothing at all
    /// anywhere else. `core::sync`'s "The ladder is about deadlock, not about
    /// the guest's memory model" has the measurement behind the choice, and
    /// `tests/memory_model_litmus.rs` is the reproducer.
    ///
    /// A host with genuinely one thread of guest execution pays for a fence it
    /// does not need. That is deliberate: the alternative is a per-host
    /// decision about the machine's threading mode made in the one place that
    /// cannot see it, and the fence is a handful of nanoseconds on an
    /// instruction a real guest executes in the low permille of its stream.
    fn fence(&mut self) {
        crate::core::sync::fence(Ordering::SeqCst);
    }

    /// Call a helper by id, with the block's arguments, returning its one or
    /// two results.
    ///
    /// Two results because every soft-float entry point returns a value *and*
    /// its accrued exception flags (`ROADMAP.md` §9.1); a helper with one
    /// result returns anything for the second and the block ignores it.
    ///
    /// # Errors
    ///
    /// [`Error`] rather than [`BusError`]: a helper is arbitrary Rust and its
    /// failures are not all bus faults. A helper that takes a guest
    /// *exception* does not fail — it returns normally, having recorded the
    /// exception in the host's own state.
    fn call_helper(&mut self, id: u32, args: &[u128]) -> Result<(u128, u128)> {
        let _ = (id, args);
        Err(Error::Unimplemented("an IR helper call"))
    }
}

/// Why a block stopped.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Outcome {
    /// [`Opcode::EXIT_TB`]: back to the dispatcher.
    Exit,
    /// [`Opcode::GOTO_TB`]: on to a statically known successor.
    Goto {
        /// The successor's guest PC.
        pc: u64,
    },
    /// [`Opcode::LOOKUP_AND_GOTO`]: the successor is named by a computed PC.
    Lookup {
        /// The computed guest PC to look up.
        pc: u64,
    },
    /// [`IrHost::spent`] said so at a boundary: the block left part-way
    /// through, at a guest instruction boundary, having retired everything
    /// before it and nothing after.
    ///
    /// Not a fault and not an error — the guest is mid-flight and every
    /// engine's answer here is the same one, which is the point. The
    /// architectural state is materialized from that boundary's mapping,
    /// exactly as at a fault, and `pc` is the boundary's own
    /// [`InsnStart::pc`]: the guest instruction that has **not** started.
    Spent {
        /// The guest PC to resume at — the boundary the block left at.
        pc: u64,
    },
    /// A guest access faulted, and the block stopped where it faulted.
    Fault(Fault),
    /// An opcode this backend does not implement.
    ///
    /// Not an error: [`Opcode`] is an extensible enumeration precisely so a
    /// block can carry an op that predates a given backend, and the caller's
    /// answer is to run the guest's own interpreter for that instruction.
    Unsupported {
        /// The op.
        op: Opcode,
        /// Its index in the block.
        at: usize,
    },
}

/// Where and how a guest access faulted.
///
/// Carries what a fault handler needs to deliver the exception without
/// re-deriving it: which guest instruction was executing, at what PC, and how
/// many ticks had retired when it started.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Fault {
    /// What the bus said.
    pub error: BusError,
    /// The index of the faulting instruction within the block.
    pub at: usize,
    /// The index into [`Block::marks`] of the boundary being executed, or
    /// `None` if the block faulted before its first [`Opcode::INSN_START`].
    pub mark: Option<u32>,
    /// The guest PC of that boundary — the block's entry PC when there is
    /// none, which is the same answer.
    pub pc: u64,
    /// Ticks retired at that boundary, counted from block entry.
    ///
    /// The architectural count: what the guest's cycle counter must read if
    /// the faulting instruction is treated as not having started.
    ///
    /// **Measured, not read off the boundary.** [`InsnStart::ticks`] is the
    /// *static* column — the charges a frontend could know at lift time — and
    /// a block that has already performed a data-dependent access (a
    /// misaligned load splitting into bytes, a page-table walk) has spent more
    /// than that. This is the number actually charged when the boundary was
    /// reached, so it stays exact however many accesses a superblock made
    /// before the faulting instruction.
    pub retired_ticks: u64,
    /// Ticks actually charged to the host when the access faulted.
    ///
    /// At or after [`Fault::retired_ticks`], and the difference is exactly the
    /// charges the faulting instruction had already made. A core that restarts
    /// a faulting instruction must reconcile the two; one that resumes it need
    /// not. `ROADMAP.md` §9 makes restart-versus-resume a per-architecture
    /// policy, so this backend reports both numbers and decides neither.
    pub charged_ticks: u64,
    /// Whether nothing has been committed since the boundary.
    ///
    /// [`BusError::Retry`] is only legal while this holds — a retry that
    /// re-runs a half-completed guest instruction is a correctness bug — so a
    /// host that answers `Retry` once it is false gets that answer rejected
    /// rather than delivered.
    pub restartable: bool,
}

/// The portable IR interpreter.
///
/// Holds the temporary file across a run so a differential harness can compare
/// it against a host backend's registers, and reuses its allocations across
/// blocks — a translator that allocates per block pays for it on every block.
#[derive(Debug, Default)]
pub struct Interp {
    temps: Vec<u128>,
    args: Vec<u128>,
    ticks: u64,
    mark: Option<u32>,
    /// Whether [`Interp::mark`]'s live mapping has been written out yet.
    ///
    /// The whole of the lazy-publication scheme (module docs): `false` means
    /// the host's slot storage is behind the temporaries.
    published: bool,
    boundaries: u64,
    boundary_pc: u64,
    retired: u64,
    committed: bool,
}

/// What executing one instruction decided about the next.
enum Step {
    Next,
    Jump(usize),
    Done(Outcome),
}

impl Interp {
    /// A budget on executed instructions, so a malformed backward
    /// [`Opcode::BRCOND`] fails a fuzz case instead of hanging it.
    ///
    /// Generous: real blocks are tens of instructions and the branches within
    /// one are forward, so nothing well-formed comes near this.
    const STEP_LIMIT: u64 = 1 << 24;

    /// A fresh interpreter.
    #[must_use]
    pub fn new() -> Interp {
        Interp::default()
    }

    /// Execute `block` against `host`, and say why it stopped.
    ///
    /// The block is expected to have passed [`verify`](crate::ir::verify)
    /// first; it is not required to, and an unverified block that is malformed
    /// yields [`Error::Ir`] rather than a panic, because the fuzz targets run
    /// this path.
    ///
    /// # Errors
    ///
    /// [`Error::Ir`] for a malformed block, whatever a helper returned, and
    /// [`Error::Bus`] carrying [`BusError::Retry`] when a host asks to retry an
    /// access that can no longer be retried (see [`Fault::restartable`]).
    pub fn run<H: IrHost + ?Sized>(&mut self, block: &Block, host: &mut H) -> Result<Outcome> {
        self.temps.clear();
        self.temps.resize(block.temp_count(), 0);
        self.args.clear();
        self.ticks = 0;
        self.mark = None;
        self.published = true;
        self.boundaries = 0;
        self.boundary_pc = block.entry_pc;
        self.retired = 0;
        self.committed = false;

        let outcome = self.execute(block, host);
        // Whatever happened — an exit, a fault, a malformed block — the guest's
        // architectural state is materialized before the caller can look at it.
        // One place rather than eight, because a path that forgot would leave
        // registers in temporaries nobody can reach (module docs).
        self.publish(block, host);
        outcome
    }

    fn execute<H: IrHost + ?Sized>(&mut self, block: &Block, host: &mut H) -> Result<Outcome> {
        let insts = block.insts();
        let mut at = 0usize;
        let mut steps = 0u64;
        while let Some(inst) = insts.get(at) {
            steps += 1;
            if steps > Self::STEP_LIMIT {
                return Err(Error::Ir(format!(
                    "block {:#x} did not terminate within {} instructions",
                    block.entry_pc,
                    Self::STEP_LIMIT
                )));
            }
            match self.step(block, inst, at, host)? {
                Step::Next => at += 1,
                Step::Jump(target) => {
                    if target >= insts.len() {
                        return Err(ir_err(
                            at,
                            inst.op,
                            "the branch target is outside the block",
                        ));
                    }
                    at = target;
                }
                Step::Done(outcome) => return Ok(outcome),
            }
        }
        Err(Error::Ir(format!(
            "block {:#x} ran off the end without reaching a terminator",
            block.entry_pc
        )))
    }

    /// Ticks charged during the run so far.
    ///
    /// The number a differential test compares against the host backend's, and
    /// against the boundary [`Interp::mark`] names — its [`InsnStart::ticks`]
    /// is the *static* column, and the difference is exactly what the block's
    /// accesses spent.
    #[inline]
    #[must_use]
    pub fn ticks(&self) -> u64 {
        self.ticks
    }

    /// The value a temporary holds, masked to its type.
    #[inline]
    #[must_use]
    pub fn temp_value(&self, temp: Temp) -> Option<u128> {
        self.temps.get(temp.index()).copied()
    }

    /// How many [`Opcode::INSN_START`] boundaries the run passed.
    ///
    /// The **dynamic** instruction count, and the only honest one once a block
    /// has more than one exit: a superblock's static instruction count says how
    /// many guest instructions it *covers*, and a run that leaves through a
    /// side exit retires fewer than that. Every frontend in the tree closes a
    /// block with one boundary that begins no instruction — the exit boundary
    /// carrying the outgoing register map — and exactly one of those is reached
    /// on any path, so **`boundaries() - 1` is the number of guest instructions
    /// that retired**. At a fault the same expression is still right, and for
    /// the same reason: the faulting instruction opened its boundary and did
    /// not retire.
    #[inline]
    #[must_use]
    pub fn boundaries(&self) -> u64 {
        self.boundaries
    }

    /// The index into [`Block::marks`](crate::ir::Block::marks) of the boundary
    /// the run last reached, or `None` if it reached none.
    ///
    /// What a caller reads the *static* tick column off, which is the column
    /// a differential harness cross-checks against the ticks actually charged.
    #[inline]
    #[must_use]
    pub fn mark(&self) -> Option<u32> {
        self.mark
    }

    /// Materialize the pending boundary's live mapping into guest state.
    ///
    /// Idempotent, and a no-op when there is nothing pending, so every caller
    /// can be unconditional. See the module docs for where it is called from
    /// and why nowhere else needs it.
    fn publish<H: IrHost + ?Sized>(&mut self, block: &Block, host: &mut H) {
        if self.published {
            return;
        }
        self.published = true;
        let Some(mark) = self.mark.and_then(|m| block.marks().get(m as usize)) else {
            return;
        };
        for &(slot, temp) in &mark.live {
            // A temporary the block never allocated is a malformed block, which
            // the verifier rejects; publishing nothing for it is better than
            // failing here, because this runs on the way out of an error.
            if let Some(value) = self.temps.get(temp.index()).copied() {
                host.write_slot(slot, value);
            }
        }
    }

    /// Whether the pending boundary binds `slot` to a temporary.
    ///
    /// The guard on [`Opcode::GET_SLOT`]: a read of a slot a temporary shadows
    /// has to see the temporary. A linear scan over a mapping that is at most a
    /// register file wide, and one the first frontend never triggers — it emits
    /// a slot read only for a register nothing has bound.
    fn shadowed(&self, block: &Block, slot: RegSlot) -> bool {
        !self.published
            && self
                .mark
                .and_then(|m| block.marks().get(m as usize))
                .is_some_and(|mark| mark.live.iter().any(|&(s, _)| s == slot))
    }

    #[inline]
    fn get(&self, temp: Temp, at: usize, op: Opcode) -> Result<u128> {
        self.temps
            .get(temp.index())
            .copied()
            .ok_or_else(|| ir_err(at, op, "an operand was never allocated in this block"))
    }

    #[inline]
    fn set(&mut self, block: &Block, temp: Temp, value: u128, at: usize, op: Opcode) -> Result<()> {
        let ty = block
            .type_of(temp)
            .ok_or_else(|| ir_err(at, op, "a result was never allocated in this block"))?;
        let slot = self
            .temps
            .get_mut(temp.index())
            .ok_or_else(|| ir_err(at, op, "a result was never allocated in this block"))?;
        *slot = value & mask_bits(ty.bits());
        Ok(())
    }

    /// Report a bus fault, or reject it if it is a retry that cannot be one.
    fn fault(&self, at: usize, error: BusError) -> Result<Step> {
        if error == BusError::Retry && self.committed {
            // The guest instruction has already changed something the world can
            // see, so there is nothing left to restart from. Rejected here
            // rather than passed on, because a consumer that acted on it would
            // re-run the committed half.
            return Err(Error::Bus(BusError::Retry));
        }
        Ok(Step::Done(Outcome::Fault(Fault {
            error,
            at,
            mark: self.mark,
            pc: self.boundary_pc,
            retired_ticks: self.retired,
            charged_ticks: self.ticks,
            restartable: !self.committed,
        })))
    }

    fn step<H: IrHost + ?Sized>(
        &mut self,
        block: &Block,
        inst: &Inst,
        at: usize,
        host: &mut H,
    ) -> Result<Step> {
        let op = inst.op;
        let ty = inst.ty;
        let srcs = block.srcs(at);
        let w = ty.bits();
        let m = mask_bits(w);

        // Fetching a source is common enough to deserve a name; the arity check
        // is what turns a malformed block into a message instead of a panic.
        let src = |i: usize| -> Result<Temp> {
            srcs.get(i)
                .copied()
                .ok_or_else(|| ir_err(at, op, "too few source operands"))
        };

        match op {
            // ---- Data movement -------------------------------------------
            Opcode::MOV => {
                let value = match (srcs.first(), inst.imm) {
                    (Some(&s), _) => self.get(s, at, op)?,
                    (None, Some(c)) => c.bits(),
                    (None, None) => {
                        return Err(ir_err(at, op, "a mov needs a source or an immediate"));
                    }
                };
                self.write(block, inst, value, at)?;
            }
            Opcode::GET_SLOT => {
                // The slot rides in `aux`; the verifier has already rejected a
                // slot read that carries operands.
                // `set` canonicalises to the temporary's width, so a host
                // that hands back a wider value cannot smuggle bits in.
                let slot = RegSlot(inst.aux as u16);
                if self.shadowed(block, slot) {
                    // Guest state is published lazily, so a slot the current
                    // boundary binds is stale in the host until it is written
                    // out. Reading it without this would hand back the value
                    // from before the temporary took over.
                    self.publish(block, host);
                }
                let value = host.read_slot(slot);
                self.write(block, inst, value, at)?;
            }
            Opcode::EXT_S => {
                let s = src(0)?;
                let from = block.type_of(s).ok_or_else(|| {
                    ir_err(at, op, "the source was never allocated in this block")
                })?;
                let value = sext(self.get(s, at, op)?, from.bits()) as u128;
                self.write(block, inst, value, at)?;
            }
            Opcode::EXT_Z | Opcode::TRUNC => {
                // Both are a mask to the destination's width: values are held
                // canonically masked, so a zero-extend has nothing to add and a
                // truncation has only to drop what the wider type carried.
                let value = self.get(src(0)?, at, op)?;
                self.write(block, inst, value, at)?;
            }
            Opcode::BSWAP => {
                let lane = match inst.imm {
                    Some(c) => u32::try_from(c.bits())
                        .map_err(|_| ir_err(at, op, "the lane width is absurd"))?,
                    None => w,
                };
                if lane < 8 || !lane.is_multiple_of(8) || !w.is_multiple_of(lane) {
                    return Err(ir_err(
                        at,
                        op,
                        "the lane width must be whole bytes and divide the type",
                    ));
                }
                let value = bswap(self.get(src(0)?, at, op)?, w, lane);
                self.write(block, inst, value, at)?;
            }
            Opcode::DEPOSIT => {
                let (pos, len) = bitfield_parts(inst.aux);
                let field = field_mask(pos, len, w)
                    .ok_or_else(|| ir_err(at, op, "the bitfield does not fit within the type"))?;
                let into = self.get(src(0)?, at, op)?;
                let what = self.get(src(1)?, at, op)?;
                let value = (into & !field) | ((what << pos) & field);
                self.write(block, inst, value, at)?;
            }
            Opcode::EXTRACT => {
                // Unsigned. A signed field is this followed by an `ext_s`,
                // which is one op rather than a second opcode.
                let (pos, len) = bitfield_parts(inst.aux);
                let field = field_mask(pos, len, w)
                    .ok_or_else(|| ir_err(at, op, "the bitfield does not fit within the type"))?;
                let value = (self.get(src(0)?, at, op)? & field) >> pos;
                self.write(block, inst, value, at)?;
            }

            // ---- Arithmetic ----------------------------------------------
            Opcode::ADD | Opcode::SUB | Opcode::MUL | Opcode::NEG => {
                require_int(ty, at, op)?;
                let a = self.get(src(0)?, at, op)?;
                // Wrapping, deliberately (CLAUDE.md, "Arithmetic"): guest
                // arithmetic wraps by definition, and the mask makes the wrap
                // happen at the *guest's* width rather than at u128's.
                let value = match op {
                    Opcode::NEG => 0u128.wrapping_sub(a),
                    _ => {
                        let b = self.get(src(1)?, at, op)?;
                        match op {
                            Opcode::ADD => a.wrapping_add(b),
                            Opcode::SUB => a.wrapping_sub(b),
                            _ => a.wrapping_mul(b),
                        }
                    }
                } & m;
                self.write(block, inst, value, at)?;
            }
            Opcode::DIV_S | Opcode::DIV_U | Opcode::REM_S | Opcode::REM_U => {
                require_int(ty, at, op)?;
                let a = self.get(src(0)?, at, op)?;
                let b = self.get(src(1)?, at, op)?;
                if b == 0 {
                    // Every guest defines this differently and none of them the
                    // way the host does, which is why the op's own docs say a
                    // frontend guards it. Reaching here is that missing guard.
                    return Err(ir_err(at, op, "divide by zero; the frontend owes a guard"));
                }
                let value = match op {
                    // `wrapping_div` rather than `/`, so the one signed overflow
                    // case (MIN / -1) yields MIN instead of panicking in a debug
                    // build and wrapping in a release one.
                    Opcode::DIV_S => sext(a, w).wrapping_div(sext(b, w)) as u128,
                    Opcode::REM_S => sext(a, w).wrapping_rem(sext(b, w)) as u128,
                    Opcode::DIV_U => a / b,
                    _ => a % b,
                } & m;
                self.write(block, inst, value, at)?;
            }
            Opcode::ADDC | Opcode::SUBB => {
                require_int(ty, at, op)?;
                let a = self.get(src(0)?, at, op)?;
                let b = self.get(src(1)?, at, op)?;
                let c = self.get(src(2)?, at, op)? & 1;
                let (value, out) = if op == Opcode::ADDC {
                    let (s1, o1) = a.overflowing_add(b);
                    let (s2, o2) = s1.overflowing_add(c);
                    // Below 128 bits the carry is the bit that fell off the top
                    // of the guest's width; at 128 it is u128's own overflow.
                    let out = if w >= 128 {
                        o1 || o2
                    } else {
                        (s2 >> w) & 1 == 1
                    };
                    (s2 & m, out)
                } else {
                    // Borrow convention, as the op documents: a one in means one
                    // was owed. ARM and the 6502 carry the complement, and their
                    // frontends invert.
                    let (t, o) = b.overflowing_add(c);
                    (a.wrapping_sub(b).wrapping_sub(c) & m, o || a < t)
                };
                self.write(block, inst, value, at)?;
                let carry = inst
                    .dst2
                    .ok_or_else(|| ir_err(at, op, "a carry op must produce its carry out"))?;
                self.set(block, carry, u128::from(out), at, op)?;
            }
            Opcode::MULU2 | Opcode::MULS2 | Opcode::MULHSU => {
                require_int(ty, at, op)?;
                if w > 64 {
                    // A 128-bit widening multiply needs a 256-bit product and no
                    // guest asks for one; when one does it is a helper call, not
                    // a wider accumulator here.
                    return Ok(Step::Done(Outcome::Unsupported { op, at }));
                }
                let a = self.get(src(0)?, at, op)?;
                let b = self.get(src(1)?, at, op)?;
                let product = match op {
                    Opcode::MULU2 => a.wrapping_mul(b),
                    Opcode::MULS2 => sext(a, w).wrapping_mul(sext(b, w)) as u128,
                    // Signed by unsigned: RISC-V's `mulhsu`, which neither of
                    // the others expresses.
                    _ => sext(a, w).wrapping_mul(b as i128) as u128,
                };
                let high = (product >> w) & m;
                if op == Opcode::MULHSU {
                    self.write(block, inst, high, at)?;
                } else {
                    self.write(block, inst, product & m, at)?;
                    let hi = inst.dst2.ok_or_else(|| {
                        ir_err(at, op, "a widening multiply must produce its high half")
                    })?;
                    self.set(block, hi, high, at, op)?;
                }
            }

            // ---- Logic and shifts ----------------------------------------
            Opcode::AND | Opcode::OR | Opcode::XOR | Opcode::ANDC | Opcode::NOT => {
                let a = self.get(src(0)?, at, op)?;
                let value = match op {
                    Opcode::NOT => !a,
                    _ => {
                        let b = self.get(src(1)?, at, op)?;
                        match op {
                            Opcode::AND => a & b,
                            Opcode::OR => a | b,
                            Opcode::XOR => a ^ b,
                            _ => a & !b,
                        }
                    }
                } & m;
                self.write(block, inst, value, at)?;
            }
            Opcode::SHL | Opcode::SHR | Opcode::SAR => {
                require_int(ty, at, op)?;
                let a = self.get(src(0)?, at, op)?;
                let amount = self.get(src(1)?, at, op)?;
                // Out of range is undefined in the IR; this backend takes the
                // mathematical answer. See the module docs for why not x86's.
                let value = if amount >= u128::from(w) {
                    match op {
                        Opcode::SAR if sext(a, w) < 0 => m,
                        _ => 0,
                    }
                } else {
                    let n = amount as u32;
                    match op {
                        Opcode::SHL => a << n,
                        Opcode::SHR => a >> n,
                        _ => (sext(a, w) >> n) as u128,
                    }
                } & m;
                self.write(block, inst, value, at)?;
            }
            Opcode::ROTL | Opcode::ROTR => {
                require_int(ty, at, op)?;
                let a = self.get(src(0)?, at, op)?;
                // A rotate is defined for every amount, so unlike the shifts
                // this reduces rather than saturating.
                let n = (self.get(src(1)?, at, op)? % u128::from(w)) as u32;
                let n = if op == Opcode::ROTL { n } else { (w - n) % w };
                let value = if n == 0 {
                    a
                } else {
                    ((a << n) | (a >> (w - n))) & m
                };
                self.write(block, inst, value, at)?;
            }
            Opcode::ROTLC | Opcode::ROTRC => {
                require_int(ty, at, op)?;
                let a = self.get(src(0)?, at, op)?;
                let c = self.get(src(1)?, at, op)? & 1;
                // An (N+1)-bit rotate by one: the carry is the extra bit.
                let (value, out) = if op == Opcode::ROTLC {
                    (((a << 1) | c) & m, (a >> (w - 1)) & 1)
                } else {
                    (((a >> 1) | (c << (w - 1))) & m, a & 1)
                };
                self.write(block, inst, value, at)?;
                let carry = inst
                    .dst2
                    .ok_or_else(|| ir_err(at, op, "a carry op must produce its carry out"))?;
                self.set(block, carry, out, at, op)?;
            }

            // ---- Bit counting --------------------------------------------
            Opcode::CLZ | Opcode::CTZ | Opcode::POPCOUNT => {
                require_int(ty, at, op)?;
                let a = self.get(src(0)?, at, op)?;
                let value = u128::from(match op {
                    // Counted within the guest's width, not u128's: a value is
                    // held masked, so the leading zeros above the width are ours
                    // and have to come off.
                    //
                    // **Saturating, and that is a fix rather than a nicety.**
                    // The IR does not oblige an operand to carry the
                    // instruction's type, so `clz.i32` over an `i64` temporary
                    // holding a value above `2^32` sees fewer than `128 - 32`
                    // leading zeros and this subtraction used to underflow —
                    // a debug-build panic, on a block `verify` accepted.
                    // `verify` now rejects that shape (its `CLZ` arm says so),
                    // which makes this unreachable through the supported path;
                    // it saturates anyway, because `Interp` is reachable
                    // without the verifier and a panic in the oracle is worse
                    // than a wrong answer on a block nothing should have built.
                    Opcode::CLZ => a.leading_zeros().saturating_sub(128 - w),
                    Opcode::CTZ => a.trailing_zeros().min(w),
                    _ => a.count_ones(),
                });
                self.write(block, inst, value, at)?;
            }

            // ---- Compare and branch ---------------------------------------
            Opcode::SETCOND => {
                let cond = inst
                    .cond
                    .ok_or_else(|| ir_err(at, op, "a comparison needs a condition"))?;
                let a = self.get(src(0)?, at, op)?;
                let b = self.get(src(1)?, at, op)?;
                self.write(block, inst, u128::from(compare(cond, w, a, b)), at)?;
            }
            Opcode::MOVCOND => {
                // Two shapes, because both are natural and neither is more
                // correct: select on a one-bit temporary, or compare a pair and
                // select — which is what an ISA's conditional move actually is.
                let (taken, t, f) = match (inst.cond, srcs.len()) {
                    (Some(cond), 4) => {
                        let a = self.get(src(0)?, at, op)?;
                        let b = self.get(src(1)?, at, op)?;
                        (compare(cond, w, a, b), src(2)?, src(3)?)
                    }
                    (_, 3) => (self.get(src(0)?, at, op)? & 1 == 1, src(1)?, src(2)?),
                    _ => {
                        return Err(ir_err(
                            at,
                            op,
                            "a movcond takes a selector and two values, or a condition and four",
                        ));
                    }
                };
                let value = self.get(if taken { t } else { f }, at, op)?;
                self.write(block, inst, value, at)?;
            }
            Opcode::BRCOND => {
                let taken = match (inst.cond, srcs.len()) {
                    (Some(cond), 2) => {
                        let a = self.get(src(0)?, at, op)?;
                        let b = self.get(src(1)?, at, op)?;
                        compare(cond, w, a, b)
                    }
                    (_, 1) => self.get(src(0)?, at, op)? & 1 == 1,
                    _ => {
                        return Err(ir_err(
                            at,
                            op,
                            "a brcond takes a selector, or a condition and two values",
                        ));
                    }
                };
                // The target is an instruction index within this block — the
                // "label" the `aux` field's documentation names.
                if taken {
                    return Ok(Step::Jump(inst.aux as usize));
                }
            }

            // ---- Memory ---------------------------------------------------
            Opcode::LD => {
                let mem = inst
                    .mem
                    .ok_or_else(|| ir_err(at, op, "a memory op needs a MemOp descriptor"))?;
                let addr = self.get(src(0)?, at, op)? as u64;
                // A volatile load is a bus cycle whose occurrence the guest can
                // observe even when its value is discarded, so it commits.
                if mem.volatile {
                    self.committed = true;
                }
                let raw = match host.load(&mem, addr) {
                    Ok(v) => v,
                    Err(e) => return self.fault(at, e),
                };
                let bits = mem.size.bits();
                let value = match mem.sign {
                    Sign::Unsigned => u128::from(raw) & mask_bits(bits),
                    Sign::Signed => sext(u128::from(raw) & mask_bits(bits), bits) as u128,
                };
                self.write(block, inst, value, at)?;
            }
            Opcode::ST => {
                let mem = inst
                    .mem
                    .ok_or_else(|| ir_err(at, op, "a memory op needs a MemOp descriptor"))?;
                let addr = self.get(src(0)?, at, op)? as u64;
                let value = (self.get(src(1)?, at, op)? as u64) & mem.size.mask();
                self.committed = true;
                if let Err(e) = host.store(&mem, addr, value) {
                    return self.fault(at, e);
                }
            }

            // ---- Atomics --------------------------------------------------
            Opcode::FENCE => {
                self.committed = true;
                host.fence();
            }
            Opcode::CMPXCHG | Opcode::XCHG | Opcode::LD_EXCL | Opcode::ST_EXCL => {
                return self.atomic(block, inst, at, host);
            }
            other if is_fetch(other) => {
                return self.atomic(block, inst, at, host);
            }

            // ---- Control and side effects ---------------------------------
            Opcode::GOTO_TB => {
                let pc = inst
                    .imm
                    .ok_or_else(|| ir_err(at, op, "a goto_tb needs its successor's PC"))?;
                return Ok(Step::Done(Outcome::Goto {
                    pc: pc.bits() as u64,
                }));
            }
            Opcode::EXIT_TB => return Ok(Step::Done(Outcome::Exit)),
            Opcode::LOOKUP_AND_GOTO => {
                let pc = self.get(src(0)?, at, op)? as u64;
                return Ok(Step::Done(Outcome::Lookup { pc }));
            }
            Opcode::CALL_HELPER => {
                self.args.clear();
                for i in 0..srcs.len() {
                    let v = self.get(src(i)?, at, op)?;
                    self.args.push(v);
                }
                // A helper is arbitrary Rust and may read the guest's registers
                // — a mode change is a helper call and a barrier for exactly
                // this reason (the `ir` module docs, decision 4) — so the
                // pending boundary is written out before it runs. A pure one
                // reads nothing but its operands and changes nothing the world
                // sees, so it neither publishes nor commits
                // (`crate::ir::HELPER_PURE`).
                if !helper_is_pure(inst.aux) {
                    self.committed = true;
                    self.publish(block, host);
                }
                let (first, second) = host.call_helper(helper_id(inst.aux), &self.args)?;
                if let Some(dst) = inst.dst {
                    self.set(block, dst, first, at, op)?;
                }
                if let Some(dst2) = inst.dst2 {
                    self.set(block, dst2, second, at, op)?;
                }
            }
            Opcode::CHARGE => {
                let ticks = inst
                    .imm
                    .ok_or_else(|| ir_err(at, op, "a charge needs a tick count"))?
                    .bits() as u64;
                // Exactly, where it was written: the count is hashed output.
                self.ticks = self.ticks.wrapping_add(ticks);
                self.committed = true;
                host.charge(ticks);
            }
            Opcode::INSN_START => {
                let mark = block
                    .marks()
                    .get(inst.aux as usize)
                    .ok_or_else(|| ir_err(at, op, "the boundary marker points at no record"))?;
                // The mapping is *remembered*, not written out: the previous
                // boundary's is superseded here, so publishing it would be work
                // thrown away, and the new one is only needed if something can
                // observe guest state before the next boundary (module docs).
                // Every live temporary named here is already assigned — the
                // verifier checks that — so nothing is lost by deferring.
                self.mark = Some(inst.aux);
                self.published = false;
                self.boundaries = self.boundaries.wrapping_add(1);
                self.boundary_pc = mark.pc;
                // The charged count rather than `mark.ticks`, which is the
                // static column and undercounts once an access in this block
                // has spent a data-dependent tick.
                self.retired = self.ticks;
                // Restart granularity is the guest instruction, so the previous
                // one's commits stop blocking a retry here.
                self.committed = false;
                host.insn_start(mark);
                // The tick allowance, asked here and nowhere else. Two
                // boundaries are never asked at, and both exclusions are
                // load-bearing rather than tidy.
                //
                // **The block's first**, because a run that retired nothing
                // would leave the guest exactly where it found it, and the
                // interpreter this must agree with always retires one guest
                // instruction before it looks at a budget again.
                //
                // **An exit boundary** — one a terminator follows — because
                // [`InsnStart::pc`] is *static* and a block whose successor is
                // computed does not know it at lift time: `cpu::x86::lift`
                // closes a `RET` with a boundary carrying the program-order
                // EIP and the real target in the [`RegSlot`] the map names, so
                // leaving there and believing `mark.pc` resumes the guest one
                // instruction past the end of the block. Nothing is lost by
                // skipping it: the terminator is the next instruction, the
                // block ends of its own accord with the PC its map published,
                // and the caller stops the chain at the block boundary
                // instead. See [`IrHost::spent`].
                if self.boundaries > 1
                    && host.spent()
                    && !block
                        .insts()
                        .get(at + 1)
                        .is_some_and(|next| next.op.is_terminator())
                {
                    return Ok(Step::Done(Outcome::Spent { pc: mark.pc }));
                }
            }

            _ => return Ok(Step::Done(Outcome::Unsupported { op, at })),
        }
        Ok(Step::Next)
    }

    /// The atomic family, which shares an address, an argument and a result.
    fn atomic<H: IrHost + ?Sized>(
        &mut self,
        block: &Block,
        inst: &Inst,
        at: usize,
        host: &mut H,
    ) -> Result<Step> {
        let op = inst.op;
        let srcs = block.srcs(at);
        let width = match inst.ty {
            Type::I32 => Width::U32,
            Type::I64 => Width::U64,
            // The IR has no i8 or i16, so a byte-wide `lock xadd` has no type to
            // name here. It is a helper call until the IR grows one.
            _ => return Err(ir_err(at, op, "an atomic must be i32 or i64")),
        };
        let mut mem = MemOp::load(width);
        mem.kind = if op == Opcode::LD_EXCL {
            AccessKind::Load
        } else {
            AccessKind::Store
        };
        // An atomic is never eliminable, whatever its value is used for.
        mem.volatile = true;

        let fetch = |i: usize| -> Result<Temp> {
            srcs.get(i)
                .copied()
                .ok_or_else(|| ir_err(at, op, "too few source operands"))
        };
        let addr = self.get(fetch(0)?, at, op)? as u64;
        let (arg, compare_with) = match op {
            Opcode::LD_EXCL => (0, 0),
            Opcode::CMPXCHG => (
                self.get(fetch(2)?, at, op)? as u64,
                self.get(fetch(1)?, at, op)? as u64,
            ),
            _ => (self.get(fetch(1)?, at, op)? as u64, 0),
        };

        self.committed = true;
        let previous = match host.rmw(op, &mem, addr, arg, compare_with) {
            Ok(v) => v,
            Err(e) => return self.fault(at, e),
        };
        if let Some(dst) = inst.dst {
            self.set(block, dst, u128::from(previous), at, op)?;
        }
        if op == Opcode::CMPXCHG
            && let Some(dst2) = inst.dst2
        {
            // The second result is "did it swap", which the caller cannot always
            // derive: a location that already held the desired value returns the
            // same previous value either way.
            self.set(block, dst2, u128::from(previous == compare_with), at, op)?;
        }
        Ok(Step::Next)
    }

    /// Write an instruction's primary result, where it has one.
    #[inline]
    fn write(&mut self, block: &Block, inst: &Inst, value: u128, at: usize) -> Result<()> {
        match inst.dst {
            Some(dst) => self.set(block, dst, value, at, inst.op),
            None => Err(ir_err(at, inst.op, "this op must have a destination")),
        }
    }
}

/// A mask with `bits` low bits set, saturating at 128.
#[inline]
const fn mask_bits(bits: u32) -> u128 {
    if bits >= 128 {
        u128::MAX
    } else {
        (1u128 << bits) - 1
    }
}

/// Sign-extend the low `bits` of `value` to a full `i128`.
#[inline]
const fn sext(value: u128, bits: u32) -> i128 {
    if bits >= 128 {
        value as i128
    } else {
        let shift = 128 - bits;
        ((value << shift) as i128) >> shift
    }
}

/// The mask of a `len`-bit field at `pos`, or `None` if it leaves the type.
#[inline]
const fn field_mask(pos: u32, len: u32, width: u32) -> Option<u128> {
    if len == 0 || pos + len > width {
        return None;
    }
    Some(mask_bits(len) << pos)
}

/// Reverse the byte order within each `lane`-bit lane of a `width`-bit value.
fn bswap(value: u128, width: u32, lane: u32) -> u128 {
    let bytes = lane / 8;
    let lane_mask = mask_bits(lane);
    let mut out = 0u128;
    let mut base = 0;
    while base < width {
        let piece = (value >> base) & lane_mask;
        let mut swapped = 0u128;
        for i in 0..bytes {
            let byte = (piece >> (8 * i)) & 0xff;
            swapped |= byte << (8 * (bytes - 1 - i));
        }
        out |= swapped << base;
        base += lane;
    }
    out
}

/// Evaluate a comparison at `width` bits.
fn compare(cond: Cond, width: u32, a: u128, b: u128) -> bool {
    match cond {
        Cond::Eq => a == b,
        Cond::Ne => a != b,
        Cond::LtU => a < b,
        Cond::LeU => a <= b,
        Cond::GtU => a > b,
        Cond::GeU => a >= b,
        Cond::LtS => sext(a, width) < sext(b, width),
        Cond::LeS => sext(a, width) <= sext(b, width),
        Cond::GtS => sext(a, width) > sext(b, width),
        Cond::GeS => sext(a, width) >= sext(b, width),
    }
}

/// Whether an opcode is one of the atomic read-modify-writes.
#[inline]
fn is_fetch(op: Opcode) -> bool {
    op.0 >= Opcode::FETCH_ADD.0 && op.0 <= Opcode::FETCH_UMAX.0
}

/// Reject a non-integer type where arithmetic is being asked for.
///
/// The IR never performs float arithmetic — tier-1 floating point is a helper
/// call into soft-float — so an `f64` reaching an `add` is a frontend bug and
/// not a missing feature.
#[inline]
fn require_int(ty: Type, at: usize, op: Opcode) -> Result<()> {
    if ty.is_int() {
        Ok(())
    } else {
        Err(ir_err(at, op, "arithmetic on a non-integer type"))
    }
}

/// An error naming the instruction, in the shape the verifier uses.
fn ir_err(at: usize, op: Opcode, what: &str) -> Error {
    Error::Ir(format!("instruction {at} ({op}): {what}"))
}

#[cfg(test)]
mod tests;
