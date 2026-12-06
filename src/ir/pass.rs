//! Liveness, and the dead-code elimination it pays for.
//!
//! The module docs' first decision — flags are ordinary temporaries — states
//! its own cost plainly: *"this design is strictly worse than eager packing
//! until liveness and DCE exist."* This is that pass pair, and the debt it
//! settles is concrete. x86 computes `PF` as a popcount on nearly every ALU
//! instruction and reads it almost never; the Z80 computes `P/V` and the
//! undocumented `XF`/`YF` on nearly every one and reads them less often still;
//! ARM's cores already return `(result, n, z, c, v)` from every ALU helper and
//! let the caller decide whether to commit. Lifted literally, all of those
//! become temporaries nothing consumes, and every one of them would be real
//! host instructions in the translation. Removing them is what makes the
//! flags-as-temporaries decision cheaper than eager packing rather than dearer.
//!
//! # What may be removed, and what may not
//!
//! The pass is conservative in four separate ways, and every one of them is a
//! defect that would not show up as a crash:
//!
//! * **[`Opcode::has_side_effect`] is absolute.** Stores, atomics, fences,
//!   helper calls, [`Opcode::CHARGE`] and [`Opcode::INSN_START`] stay whatever
//!   the liveness says. A charge is a *hashed output* rather than a budget
//!   (module docs, decision 2), so an eliminated one is a state-hash mismatch
//!   against the interpreter, not a lost optimisation.
//! * **A load is eliminable only when [`MemOp::volatile`] is false.** That flag
//!   exists for the reads whose value is discarded but whose bus cycle is not:
//!   the 6502's dummy reads — the internal cycle `PLA`, `RTS`, `RTI` and `JSR`
//!   spend — and its index fix-up read, which on the NMOS part lands on the
//!   *unfixed* address, which is why `STA $20ff,X` touches `$2000`-page
//!   hardware. Eliminating one changes what the guest's hardware sees, which
//!   no amount of "nothing reads the value" makes safe.
//! * **A temporary named in any [`InsnStart::live`] mapping is live by
//!   definition.** That mapping is what a mid-block fault reconstructs
//!   architectural state from, and nothing in the block *consumes* it — it is
//!   read by the exception path, from outside the IR. Treating "no consumer"
//!   as "dead" here deletes the value a fault was going to report, and every
//!   test that does not fault still passes.
//! * **An instruction with no result is never removed.** [`Opcode::BRCOND`]
//!   has no destination and no side-effect flag, because its effect *is* the
//!   branch; a rule phrased as "no `dst` means dead" would quietly delete
//!   control flow. So elimination requires at least one result and every
//!   result dead — which is also the exact wording of the rule: remove what
//!   nothing consumes, and only that.
//!
//! # Why one backward pass is enough
//!
//! Textbook liveness is a fixpoint over a control-flow graph, and the interval
//! form below is the one a linear-scan allocator wants (Poletto and Sarkar,
//! *Linear scan register allocation*, ACM TOPLAS 21(5), 1999). A translation
//! block needs neither the graph nor the fixpoint: it is SSA in a single
//! linear order, every definition precedes its uses, and the only control flow
//! inside it is forward — a [`Opcode::BRCOND`] over instructions ahead of it.
//! Walking the instructions in reverse and unioning every later use therefore
//! computes a *superset* of the true live set at each point, which is the safe
//! direction: it keeps too much, never too little. A block with a backward
//! branch in it would need the fixpoint, and no frontend can build one today —
//! the IR has no label-defining op.

use crate::ir::block::{Block, InsnStart, RegSlot};
use crate::ir::op::{MemOp, Opcode, helper_is_pure};
use crate::ir::types::Temp;
use alloc::vec;
use alloc::vec::Vec;

/// What a block does with one temporary.
///
/// Keyed by [`Temp`] number in a flat [`Vec`] rather than held in a map: a
/// block's temporaries are `0..temp_count()` with no holes, so an index-keyed
/// vector is both the fastest shape and the only *deterministic* one
/// (CLAUDE.md, "Determinism" — no hashed iteration order in anything that
/// decides guest-visible state, and register assignment decides it).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct TempLife {
    /// The index of the instruction that assigns this temporary.
    ///
    /// `None` for one that was allocated and never assigned — which
    /// [`BlockBuilder::temp`](crate::ir::BlockBuilder::temp) permits, and
    /// which dead-code elimination leaves behind wherever it removed a
    /// definition.
    pub def: Option<u32>,
    /// The index of the last instruction that reads it, if any.
    ///
    /// A boundary marker counts as a read: see [`TempLife::at_boundary`].
    pub last_use: Option<u32>,
    /// How many operand slots across the block name it.
    ///
    /// A count rather than a flag because a spill or rematerialization
    /// heuristic wants the number, and it is free to keep here.
    pub uses: u32,
    /// Whether an [`InsnStart`] names it as live guest state.
    ///
    /// Liveness for the exception path rather than for a consumer inside the
    /// block, and the reason this is its own field: `uses == 0` with this set
    /// is exactly the value dead-code elimination must not touch.
    pub at_boundary: bool,
}

impl TempLife {
    /// Whether anything at all needs this temporary's value.
    #[inline]
    #[must_use]
    pub const fn is_live(self) -> bool {
        self.uses > 0 || self.at_boundary
    }

    /// The instruction range this temporary occupies, as `(def, last_use)`,
    /// both ends inclusive.
    ///
    /// `None` when it was never assigned. A temporary with a definition and no
    /// reader yields `(def, def)` rather than nothing: it is still assigned,
    /// and an allocator handed a block that has not been through dead-code
    /// elimination still owes it a register for that one instruction.
    #[must_use]
    pub fn interval(self) -> Option<(u32, u32)> {
        let def = self.def?;
        Some((def, self.last_use.unwrap_or(def).max(def)))
    }
}

/// Liveness for every temporary in a block.
///
/// Syntactic: it counts the operand slots that name a temporary, whether or
/// not the instruction holding that slot is itself dead. That is deliberate —
/// it describes the block *as it stands*, which is what a register allocator
/// needs. Run [`eliminate_dead_code`] first and the two agree.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Liveness {
    lives: Vec<TempLife>,
}

impl Liveness {
    /// Compute liveness for `block`.
    #[must_use]
    pub fn compute(block: &Block) -> Liveness {
        let mut lives = vec![TempLife::default(); block.temp_count()];

        for (i, inst) in block.insts().iter().enumerate() {
            let at = i as u32;

            // Reads before writes, because an instruction reads its operands
            // before it assigns its results. An SSA block cannot name the same
            // temporary on both sides anyway; the order is for the reader.
            for src in block.srcs(i) {
                if let Some(life) = lives.get_mut(src.index()) {
                    life.uses += 1;
                    life.last_use = Some(at);
                }
            }
            for dst in [inst.dst, inst.dst2].into_iter().flatten() {
                if let Some(life) = lives.get_mut(dst.index())
                    && life.def.is_none()
                {
                    life.def = Some(at);
                }
            }

            // A boundary extends a temporary's range to the marker even though
            // no operand slot names it, because the exception path
            // materializes architectural state from exactly there.
            if inst.op == Opcode::INSN_START
                && let Some(mark) = block.marks().get(inst.aux as usize)
            {
                for (_, temp) in &mark.live {
                    if let Some(life) = lives.get_mut(temp.index()) {
                        life.at_boundary = true;
                        life.last_use = Some(match life.last_use {
                            Some(prev) => prev.max(at),
                            None => at,
                        });
                    }
                }
            }
        }

        Liveness { lives }
    }

    /// What the block does with `temp`, or `None` if it was never allocated.
    #[inline]
    #[must_use]
    pub fn life(&self, temp: Temp) -> Option<TempLife> {
        self.lives.get(temp.index()).copied()
    }

    /// Whether anything needs `temp`'s value. False for an unknown temporary.
    #[inline]
    #[must_use]
    pub fn is_live(&self, temp: Temp) -> bool {
        self.life(temp).is_some_and(TempLife::is_live)
    }

    /// Every temporary, in numbering order, with what the block does with it.
    pub fn iter(&self) -> impl Iterator<Item = (Temp, TempLife)> + '_ {
        self.lives
            .iter()
            .enumerate()
            .map(|(i, life)| (Temp(i as u32), *life))
    }

    /// Every assigned temporary's live interval, ordered by start point.
    ///
    /// The input a linear-scan allocator takes: intervals sorted by increasing
    /// start. Ties break on temporary number, so the order is total and the
    /// allocation that follows from it is reproducible — the same block must
    /// always translate to the same host code, or a state hash stops being an
    /// identity.
    #[must_use]
    pub fn intervals(&self) -> Vec<(Temp, u32, u32)> {
        let mut out: Vec<(Temp, u32, u32)> = self
            .iter()
            .filter_map(|(temp, life)| life.interval().map(|(lo, hi)| (temp, lo, hi)))
            .collect();
        // Nearly sorted already — definitions come in instruction order — but
        // only nearly, because a second result is allocated before the first
        // on the ops that have one. Sort rather than assume.
        out.sort_by_key(|(temp, lo, _)| (*lo, *temp));
        out
    }
}

/// Whether an instruction's *effect* obliges it to stay, whatever consumes it.
///
/// Split out from [`eliminate_dead_code`] because it is the rule that has to
/// be right, and a rule that reads as one expression can be checked by eye.
fn must_keep(op: Opcode, mem: Option<MemOp>, has_result: bool) -> bool {
    // A terminator is the block's exit and a result-free instruction is all
    // effect (BRCOND); neither is expressible as a dead value.
    !has_result
        || op.is_terminator()
        || op.has_side_effect()
        // Only a load reaches here carrying a descriptor — a store is already
        // a side effect — and a volatile one is a bus cycle the guest's
        // hardware observes even though the value is thrown away.
        || mem.is_some_and(|m| m.volatile)
}

/// Remove the instructions whose results nothing consumes.
///
/// Returns a new block; the input is untouched. Temporary numbering and the
/// boundary records survive unchanged, so a [`Temp`] taken from the input
/// still names the same value in the output, and the result passes
/// [`verify`](crate::ir::verify) whenever the input did.
///
/// One backward walk suffices, chains included — the popcount feeding the mask
/// feeding the parity flag all go together — because a definition always
/// precedes its uses in the block's linear order, so by the time the walk
/// reaches an instruction it has already decided every instruction that could
/// have consumed it. See the module docs for what is never removed.
#[must_use]
pub fn eliminate_dead_code(block: &Block) -> Block {
    let insts = block.insts();
    let mut needed = vec![false; block.temp_count()];

    // Seed: every temporary any boundary names is live before the walk starts.
    // Seeded rather than discovered, because the consumer is the exception
    // path and it is not an instruction in this block.
    for mark in block.marks() {
        seed_boundary(mark, &mut needed);
    }

    let mut keep = vec![false; insts.len()];
    for (i, inst) in insts.iter().enumerate().rev() {
        let results = [inst.dst, inst.dst2];
        let has_result = results.iter().any(Option::is_some);
        // A destination outside the type table cannot be looked up; a block
        // holding one is malformed and the verifier says so by name. Call it
        // live, so a pass run ahead of the verifier — the fuzz target does
        // exactly that — deletes nothing on the strength of a number it could
        // not resolve.
        let result_live = results
            .into_iter()
            .flatten()
            .any(|t| needed.get(t.index()).copied().unwrap_or(true));

        if !must_keep(inst.op, inst.mem, has_result) && !result_live {
            continue;
        }
        keep[i] = true;
        for src in block.srcs(i) {
            if let Some(slot) = needed.get_mut(src.index()) {
                *slot = true;
            }
        }
    }

    block.retain(&keep)
}

/// Mark every temporary a boundary names as needed.
fn seed_boundary(mark: &InsnStart, needed: &mut [bool]) {
    for (_, temp) in &mark.live {
        if let Some(slot) = needed.get_mut(temp.index()) {
            *slot = true;
        }
    }
}

// ---------------------------------------------------------------------------
// Hoisting slot reads
// ---------------------------------------------------------------------------

/// Move every [`Opcode::GET_SLOT`] as early in the block as it may legally go.
///
/// # What this is for, and the measurement that asked for it
///
/// A backend that defers [`Opcode::CHARGE`] and [`Opcode::INSN_START`] — which
/// is what `jit::x86` does, and what the portable interpreter's own laziness
/// amounts to — has to **replay** the deferred bookkeeping before anything the
/// host can observe. A slot read is one of those things: `IrHost::read_slot`
/// is a call into the guest's register file, so every charge and every
/// boundary since the last replay has to have happened first.
///
/// The frontends in this tree emit, per guest instruction, an `insn_start`,
/// then a `charge`, then a `get_slot` for each guest register the instruction
/// reads for the first time in this block, then the arithmetic. That ordering
/// puts a replay point one or two instructions after every boundary, so the
/// deferral buys almost nothing: the replay happens per *guest instruction*
/// rather than per region, which is the cost it exists to avoid.
///
/// Measured on `machines/arm64-virt.machine` booting Linux 6.12.94 `arm64`
/// under `engine = "jit-host"`, twenty guest seconds, host instructions by
/// callgrind: **4.64 replays per block against 3.38 slot reads per block**, on
/// blocks that retire 6.44 guest instructions each. The replay was 19.3% of
/// the whole profile and the slot-read thunk another 7.8%; the code the JIT
/// generated was 7.7%. `benches/a64_linux_boot.rs` is where those numbers come
/// from, and its docs say how to take them again.
///
/// A `get_slot` moved above its own instruction's boundary joins the region
/// its predecessors are already in, and a run of them collapses to one replay
/// point — or to none, where the whole run reaches the top of the block and
/// there is nothing before it to replay.
///
/// # What it bought, and the half of it that was not predicted
///
/// The same twenty seconds, the same binary but for this pass, the same
/// 154 233 793 guest instructions retired in the same 23 935 619 blocks and
/// the same state hash — so the two columns are the same guest work, and every
/// number below is host cost alone.
///
/// | | before | after |
/// | --- | --- | --- |
/// | **host instructions** | **53 930 067 136** | **51 375 584 369** (−4.74%) |
/// | replays (`flush_thunk`) | 111 176 345 calls, 10.42 G | 73 205 074 calls, 9.89 G |
/// | slot reads (`get_slot_thunk`) | 80 988 884 calls, 4.21 G | 81 018 450 calls, **1.90 G** |
/// | the generated code itself | 4.13 G | 3.89 G |
/// | this pass | — | 0.33 G |
/// | `Cpu::advance` | 12 646 625 187 | 12 646 625 221 |
///
/// **The replay is the smaller half of the saving.** A third of the calls went
/// away and only 0.53 G with them, because what a replay costs is mostly the
/// events in it and hoisting moves events between regions rather than removing
/// them; the calls it saves are worth about 14 host instructions each.
///
/// **The slot read is the larger half, and it is not what was aimed at.** Its
/// thunk got 55% cheaper *per call* — 52.0 host instructions to 23.4 — because
/// a read has to ask whether the pending boundary's mapping binds the slot it
/// is about to read, and a read hoisted above every boundary in its region
/// finds no pending boundary and answers in three instructions. That is 2.31 G
/// of the 2.55 G. It is recorded here because the reasoning that produced this
/// pass would not have predicted it, and the next person estimating a change
/// like this one should know that the estimate was right about the direction
/// and wrong about the mechanism.
///
/// The extra 29 566 slot reads are the cost side, and they are the reason
/// rule 2 exists: a read hoisted above a side exit runs on a path that was
/// leaving the block. Bounding it to *within* the region — never above a
/// `brcond` — held it to 0.04% of the reads rather than to whatever a
/// superblock's exit rate happens to be.
///
/// # What it is worth on the other two frontends
///
/// The pass is frontend-agnostic and all three of them call it. It landed on
/// A64 alone, and the other two were **measured separately rather than assumed
/// to follow** — the frontends differ in how many slot reads they emit and
/// where, and it shows:
///
/// | frontend | workload | host instructions | | insns/block then |
/// | --- | --- | --- | --- | --- |
/// | `cpu::arm::a64::lift` | `arm64-virt`, a Debian arm64 `Image` | 53 930 067 136 → 51 375 584 369 | **−4.74%** | 6.44 |
/// | `cpu::x86::lift` | `pc64`, a stock `bzImage` | 28 567 216 644 → 27 832 228 449 | **−2.57%** | 4.79 |
/// | `cpu::riscv::lift` | `riscv-virt`, OpenSBI `fw_jump` | 66 624 299 149 → 66 138 469 427 | **−0.73%** | 3.18 |
///
/// Twenty guest seconds each, `engine = "jit-host"`, under callgrind with
/// `--cache-sim=no`. The first row is `benches/a64_linux_boot.rs` and the
/// other two are `rsemu run … --for 20s --trace cpu`, which prints the block
/// count the last column is derived from. Every pair reached the same
/// `Machine::state_hash`, so the two host-instruction columns are the same
/// guest work and the difference is host cost alone.
///
/// **The spread is block length**, and that is worth writing down because it
/// is what a fourth frontend should estimate from. What this removes is a
/// replay point per *guest instruction*, and how much of that it can remove is
/// bounded by how many boundaries a read is able to move above — which is
/// bounded by how many boundaries a block has at all. The three workloads
/// order by instructions per block and the saving orders with them. A frontend
/// whose blocks are two instructions long has almost nothing here — and a
/// frontend whose blocks get *longer* has more, which is why the last column
/// says what a block was at the time rather than what it is now:
/// `cpu::arm::a64::lift::Smc` has since taken that row's 6.44 to 10.80.
///
/// # Why it is safe, stated as five rules
///
/// A slot read is *pure*: it writes a temporary and touches nothing else. So
/// the only questions are what it reads and when it is reached, and each rule
/// below answers one of them.
///
/// 1. **Never above an instruction a branch targets.** A block is
///    straight-line SSA with forward branches, so an instruction after a
///    branch target is reachable without executing what precedes that target.
///    Moving a definition above one leaves the taken path reading a temporary
///    nothing assigned.
/// 2. **Never above a [`Opcode::BRCOND`] or a terminator.** Not for the value
///    — the value is the same — but for the *count*: a superblock's side exit
///    is an inline sequence the trace branches over, so an instruction moved
///    above one runs on a path that was about to leave the block, and the
///    saved replay is paid back as a call the guest did not need.
/// 3. **Never above a [`Opcode::CALL_HELPER`].** A helper is arbitrary Rust
///    that may write the guest's registers (`ir`'s decision 4), so the slot's
///    value is not the same on both sides of one. A pure helper
///    ([`HELPER_PURE`](crate::ir::HELPER_PURE)) touches no guest state, and
///    is crossed like arithmetic.
/// 4. **Never at all when an earlier boundary binds the same slot.** Reading a
///    slot some boundary's [`InsnStart::live`] mapping names is what makes a
///    backend *publish*, and a publish at an earlier boundary writes an
///    earlier mapping. That is a different sequence of writes to guest state
///    even where it ends in the same place, so the read stays where the
///    frontend put it. A frontend that keeps the mapping invariant never emits
///    such a read anyway — it has the temporary — which is why this rule costs
///    nothing and is checked rather than assumed.
/// 5. **Everything else is crossable, and crossing it is the point.** A
///    boundary that binds other slots, a charge, and every arithmetic
///    instruction: none of them can be observed by a slot read and none of them
///    reads its result.
///
/// The relative order of two hoisted reads is their original one, and every
/// choice is made from instruction indices, so the same block always produces
/// the same block (`ROADMAP.md` §0).
///
/// Returns a new block; the input is untouched. Temporary numbering and the
/// boundary records survive unchanged, and the result passes
/// [`verify`](crate::ir::verify) whenever the input did.
#[must_use]
pub fn hoist_slot_reads(block: &Block) -> Block {
    let insts = block.insts();
    let n = insts.len();

    // Which instructions a branch can land on. Rule 1.
    let mut targeted = vec![false; n];
    for inst in insts {
        if inst.op == Opcode::BRCOND
            && let Some(slot) = targeted.get_mut(inst.aux as usize)
        {
            *slot = true;
        }
    }

    // The slots some boundary has already bound, in first-bound order. Rule 4.
    // A flat `Vec` rather than a set: a block binds a handful of slots, and a
    // linear scan over a handful beats a hash nobody may iterate anyway
    // (`ROADMAP.md` §0 — no hashed order in anything that decides guest-visible
    // state, and where a slot read happens decides it).
    let mut bound: Vec<RegSlot> = Vec::new();

    // `(where it lands, where it came from)` for every read that moves.
    //
    // One flat vector rather than a bucket per instruction, and it needs no
    // sort: the floor only ever moves forward and the scan only ever moves
    // forward, so the pairs come out already ordered by `(lands, came from)`,
    // which is exactly the order they have to be emitted in. It is also *not*
    // expressible as a sort key over the instructions, because the answer has
    // to be stable under a second run — a read already sitting at its landing
    // point must be left there, and a key that cannot tell "at the floor" from
    // "hoisted to the floor" swaps two of them every time the pass runs again.
    let mut hoists: Vec<(u32, u32)> = Vec::new();
    let mut hoisted = vec![false; n];
    // The lowest index nothing may move above: one past the last barrier.
    let mut floor = 0usize;
    let mut moved = false;

    for (i, inst) in insts.iter().enumerate() {
        if targeted[i]
            || inst.op == Opcode::BRCOND
            || (inst.op == Opcode::CALL_HELPER && !helper_is_pure(inst.aux))
            || inst.op.is_terminator()
        {
            floor = i + 1;
        }
        if inst.op == Opcode::INSN_START {
            if let Some(mark) = block.marks().get(inst.aux as usize) {
                for (slot, _) in &mark.live {
                    if !bound.contains(slot) {
                        bound.push(*slot);
                    }
                }
            }
            continue;
        }
        if inst.op != Opcode::GET_SLOT {
            continue;
        }
        // `aux` is the slot, and a verified block takes it from nowhere else.
        let slot = RegSlot(inst.aux as u16);
        if targeted[i] || bound.contains(&slot) {
            continue;
        }
        if i <= floor {
            // Already where it would be moved to. Nothing to do, and the next
            // read to arrive belongs *after* it rather than in front of it —
            // which is the whole of what makes a second pass a no-op.
            floor = i + 1;
            continue;
        }
        hoists.push((floor as u32, i as u32));
        hoisted[i] = true;
        moved = true;
    }

    if !moved {
        return block.clone();
    }

    let mut order: Vec<usize> = Vec::with_capacity(n);
    let mut next = 0usize;
    for (i, &moved_here) in hoisted.iter().enumerate() {
        while let Some(&(lands, from)) = hoists.get(next)
            && lands as usize == i
        {
            order.push(from as usize);
            next += 1;
        }
        if !moved_here {
            order.push(i);
        }
    }
    block.reorder(&order)
}

#[cfg(test)]
mod tests;
