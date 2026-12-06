use super::*;
use crate::core::value::Width;
use crate::ir::block::{BlockBuilder, RegSlot};
use crate::ir::op::Cond;
use crate::ir::types::{Const, Type};
use crate::ir::verify;

fn mark(pc: u64, ticks: u64, live: &[(RegSlot, Temp)]) -> InsnStart {
    InsnStart {
        pc,
        next_pc: pc + 2,
        ticks,
        live: live.to_vec(),
    }
}

fn count(block: &Block, op: Opcode) -> usize {
    block.insts().iter().filter(|i| i.op == op).count()
}

/// The x86 `PF` / Z80 `P/V` shape: an `XOR` whose *result* is stored, and
/// a parity flag computed off it by popcount that nothing reads.
///
/// `name_parity_live` is the single difference between the two blocks:
/// whether the second guest instruction boundary names the parity flag as
/// live guest state. That is the whole test — the flag is dead in exactly
/// one of them, and nothing in the IR's *shape* says which.
fn parity_block(name_parity_live: bool) -> Block {
    let mut b = BlockBuilder::new(0x1000, 0);
    b.insn_start(mark(0x1000, 0, &[]));
    b.charge(4);

    let a = b.imm(Type::I32, Const::Int(0x5a));
    let v = b.imm(Type::I32, Const::Int(0x0f));
    let result = b.binary(Opcode::XOR, Type::I32, a, v);

    // PF: set when the number of one bits is even, which is a popcount and
    // a test of its low bit.
    let ones = b.unary(Opcode::POPCOUNT, Type::I32, result);
    let one = b.imm(Type::I32, Const::Int(1));
    let odd = b.binary(Opcode::AND, Type::I32, ones, one);
    let zero = b.imm(Type::I32, Const::Int(0));
    let parity = b.setcond(Cond::Eq, Type::I32, odd, zero);

    // The result itself is architectural: it goes to memory.
    let addr = b.imm(Type::I64, Const::Int(0x2000));
    b.store(Type::I32, addr, result, MemOp::store(Width::U32));

    let live: Vec<(RegSlot, Temp)> = if name_parity_live {
        vec![(RegSlot(0), parity)]
    } else {
        Vec::new()
    };
    b.insn_start(mark(0x1002, 4, &live));
    b.charge(4);
    b.exit_tb();
    b.finish()
}

#[test]
fn a_parity_flag_nothing_reads_is_removed() {
    let block = parity_block(false);
    verify(&block).expect("the input block is well formed");
    let before = block.insts().len();

    let out = eliminate_dead_code(&block);
    verify(&out).expect("dead-code elimination must not break the block");

    // The whole parity chain — the popcount, the constant 1, the mask, the
    // constant 0 and the comparison — goes transitively, in one backward
    // pass.
    assert_eq!(count(&out, Opcode::POPCOUNT), 0, "{out}");
    assert_eq!(count(&out, Opcode::SETCOND), 0, "{out}");
    assert_eq!(count(&out, Opcode::AND), 0, "{out}");
    assert_eq!(out.insts().len(), before - 5, "{out}");

    // What must survive: the value that is stored, the store, both
    // charges, both boundaries and the terminator.
    assert_eq!(count(&out, Opcode::XOR), 1);
    assert_eq!(count(&out, Opcode::ST), 1);
    assert_eq!(count(&out, Opcode::CHARGE), 2);
    assert_eq!(count(&out, Opcode::INSN_START), 2);
    assert_eq!(count(&out, Opcode::EXIT_TB), 1);
    assert_eq!(out.marks(), block.marks(), "the records must be untouched");
}

#[test]
fn the_same_flag_named_live_at_a_boundary_stays() {
    // The subtle bug this pass could have: nothing in the block consumes
    // the parity flag in *either* version. The only difference is the
    // boundary mapping, which is read from outside the IR by the exception
    // path — so a liveness that counts only operand slots deletes the
    // value a mid-block fault was going to report, and no test that does
    // not fault notices.
    let block = parity_block(true);
    verify(&block).expect("the input block is well formed");

    let out = eliminate_dead_code(&block);
    verify(&out).expect("dead-code elimination must not break the block");

    assert_eq!(out.insts(), block.insts(), "nothing here is dead:\n{out}");
    assert_eq!(count(&out, Opcode::POPCOUNT), 1);
    assert_eq!(count(&out, Opcode::SETCOND), 1);
}

#[test]
fn a_volatile_load_survives_and_a_plain_one_does_not() {
    // The 6502 dummy read: the value is discarded by construction, and the
    // bus cycle is the entire point of the access.
    let mut b = BlockBuilder::new(0x1000, 0);
    b.insn_start(mark(0x1000, 0, &[]));
    b.charge(1);
    let addr = b.imm(Type::I64, Const::Int(0x20ff));
    let mut dummy = MemOp::load(Width::U8);
    dummy.volatile = true;
    let _ = b.load(Type::I32, addr, dummy);
    let _ = b.load(Type::I32, addr, MemOp::load(Width::U8));
    b.exit_tb();
    let block = b.finish();
    verify(&block).expect("well formed");

    let out = eliminate_dead_code(&block);
    verify(&out).expect("still well formed");
    assert_eq!(count(&out, Opcode::LD), 1, "{out}");
    let ld = out
        .insts()
        .iter()
        .find(|i| i.op == Opcode::LD)
        .expect("the volatile load is the one that stayed");
    assert!(ld.mem.expect("a load carries its descriptor").volatile);
}

#[test]
fn effects_and_control_flow_are_never_removed() {
    let mut b = BlockBuilder::new(0x1000, 0);
    b.insn_start(mark(0x1000, 0, &[]));
    b.charge(1);
    let flag = b.imm(Type::I1, Const::Int(1));
    // No result, not a terminator, not flagged as a side effect: the case
    // a "no dst means dead" rule would delete, taking the control flow
    // with it. Its target is patched once the instructions it jumps over
    // exist, because a branch is forward or the verifier rejects it.
    let branch = b.emit_raw(Opcode::BRCOND, Type::I1, None, None, &[flag], None, None, 0);
    // A helper's return value is unused here, and a helper may do
    // anything — a mode change, a device access, a trap.
    let _ = b.emit(Opcode::CALL_HELPER, Type::I64, &[]);
    // An atomic read-modify-write, likewise: the memory changed.
    let addr = b.imm(Type::I64, Const::Int(0x40));
    let one = b.imm(Type::I64, Const::Int(1));
    let _ = b.emit(Opcode::FETCH_ADD, Type::I64, &[addr, one]);
    b.patch_aux(branch, b.next_index() as u32);
    b.exit_tb();
    let block = b.finish();
    verify(&block).expect("well formed");

    let out = eliminate_dead_code(&block);
    verify(&out).expect("still well formed");
    assert_eq!(out.insts(), block.insts(), "nothing here may go:\n{out}");
}

#[test]
fn eliminating_dead_code_repoints_a_forward_branch_at_what_is_left() {
    // A `brcond`'s target is an *instruction index*, so dropping anything
    // ahead of it slides the target — a superblock's side exit would land
    // in the middle of the trace it was meant to skip. Latent until
    // traces: the first frontend emitted no branch at all.
    let mut b = BlockBuilder::new(0x1000, 0);
    b.insn_start(mark(0x1000, 0, &[]));
    b.charge(1);
    let flag = b.imm(Type::I1, Const::Int(0));
    let branch = b.emit_raw(Opcode::BRCOND, Type::I1, None, None, &[flag], None, None, 0);
    // Three dead instructions between the branch and its target, all of
    // which elimination removes.
    let a = b.imm(Type::I64, Const::Int(3));
    let n = b.unary(Opcode::NEG, Type::I64, a);
    let _ = b.unary(Opcode::NOT, Type::I64, n);
    b.patch_aux(branch, b.next_index() as u32);
    b.charge(2);
    b.exit_tb();
    let block = b.finish();
    verify(&block).expect("well formed");

    let out = eliminate_dead_code(&block);
    verify(&out).expect("still well formed");
    let (at, brcond) = out
        .insts()
        .iter()
        .enumerate()
        .find(|(_, i)| i.op == Opcode::BRCOND)
        .expect("the branch stayed");
    // It still jumps to the charge, which is now three instructions
    // earlier than it was.
    assert_eq!(
        out.insts()[brcond.aux as usize].op,
        Opcode::CHARGE,
        "the branch lost its target:\n{out}"
    );
    assert_eq!(brcond.aux as usize, at + 1, "{out}");
}

#[test]
fn a_dead_chain_goes_all_the_way_down() {
    let mut b = BlockBuilder::new(0x1000, 0);
    b.insn_start(mark(0x1000, 0, &[]));
    b.charge(1);
    let a = b.imm(Type::I64, Const::Int(3));
    let x = b.unary(Opcode::NEG, Type::I64, a);
    let y = b.unary(Opcode::NOT, Type::I64, x);
    let _ = b.binary(Opcode::MUL, Type::I64, y, y);
    b.exit_tb();
    let block = b.finish();
    verify(&block).expect("well formed");

    let out = eliminate_dead_code(&block);
    verify(&out).expect("still well formed");
    assert_eq!(out.insts().len(), 3, "only the frame survives:\n{out}");
    assert_eq!(count(&out, Opcode::MOV), 0);
}

#[test]
fn eliminating_twice_changes_nothing_the_first_pass_left() {
    let block = parity_block(false);
    let once = eliminate_dead_code(&block);
    let twice = eliminate_dead_code(&once);
    assert_eq!(once.insts(), twice.insts(), "the pass is not idempotent");
}

#[test]
fn liveness_reports_uses_and_intervals() {
    let block = parity_block(true);
    let live = Liveness::compute(&block);

    // t0 and t1 are the XOR's operands, defined at 2 and 3 and read by the
    // XOR at 4.
    let a = live.life(Temp(0)).expect("t0 is allocated");
    assert_eq!(a.def, Some(2));
    assert_eq!(a.uses, 1);
    assert_eq!(a.interval(), Some((2, 4)));
    assert!(!a.at_boundary);

    // The XOR's result is read twice: by the popcount and by the store.
    let result = live.life(Temp(2)).expect("t2 is allocated");
    assert_eq!(result.uses, 2);
    assert!(result.is_live());

    // The parity flag has no consumer at all and is live anyway, its range
    // reaching the boundary that names it.
    let parity = live.life(Temp(7)).expect("t7 is the parity flag");
    assert_eq!(parity.uses, 0);
    assert!(parity.at_boundary);
    assert!(parity.is_live());
    let (def, end) = parity.interval().expect("it is assigned");
    assert!(end > def, "the range must reach the boundary");

    // Intervals come back in start order, which is what linear scan wants.
    let intervals = live.intervals();
    assert!(
        intervals.windows(2).all(|w| w[0].1 <= w[1].1),
        "{intervals:?}"
    );
    assert_eq!(intervals.len(), block.temp_count());
}

#[test]
fn liveness_after_elimination_has_no_dead_temporaries_left() {
    let out = eliminate_dead_code(&parity_block(false));
    let live = Liveness::compute(&out);
    for (temp, life) in live.iter() {
        assert!(
            life.def.is_none() || life.is_live(),
            "{temp} is still assigned and still dead:\n{out}"
        );
    }
}

// -----------------------------------------------------------------------
// Hoisting slot reads
// -----------------------------------------------------------------------

const X0: RegSlot = RegSlot(0);
const X1: RegSlot = RegSlot(1);
const X2: RegSlot = RegSlot(2);

/// Where the slot reads ended up, as `(instruction index, slot)`.
fn slot_reads(block: &Block) -> Vec<(usize, u32)> {
    block
        .insts()
        .iter()
        .enumerate()
        .filter(|(_, i)| i.op == Opcode::GET_SLOT)
        .map(|(n, i)| (n, i.aux))
        .collect()
}

/// Everything a block can be observed to do, in order.
///
/// The oracle a reordering has to leave alone: the outcome, the guest
/// state, the ticks, and the exact sequence of host calls. Anything a
/// backend can see is in here; anything else is not observable.
#[derive(Debug, PartialEq, Eq)]
struct Trace {
    state: Vec<(RegSlot, u128)>,
    ticks: u64,
    log: Vec<alloc::string::String>,
}

impl Trace {
    fn new(slots: &[(RegSlot, u64)]) -> Trace {
        Trace {
            state: slots.iter().map(|&(s, v)| (s, u128::from(v))).collect(),
            ticks: 0,
            log: Vec::new(),
        }
    }
}

impl crate::ir::IrHost for Trace {
    fn read_slot(&mut self, slot: RegSlot) -> u128 {
        let v = self
            .state
            .iter()
            .find(|(s, _)| *s == slot)
            .map_or(0, |(_, v)| *v);
        self.log.push(alloc::format!("read {} = {v}", slot.0));
        v
    }
    fn write_slot(&mut self, slot: RegSlot, value: u128) {
        self.log.push(alloc::format!("write {} = {value}", slot.0));
        match self.state.iter_mut().find(|(s, _)| *s == slot) {
            Some(entry) => entry.1 = value,
            None => self.state.push((slot, value)),
        }
    }
    fn charge(&mut self, ticks: u64) {
        self.log.push(alloc::format!("charge {ticks}"));
        self.ticks += ticks;
    }
    fn insn_start(&mut self, mark: &InsnStart) {
        self.log.push(alloc::format!("boundary {:#x}", mark.pc));
    }
    // No block here touches memory: the pass moves slot reads, and a slot
    // read is not an access. A block that did would be a different test.
    fn load(&mut self, _mem: &MemOp, _addr: u64) -> crate::core::space::MemResult<u64> {
        crate::core::space::MemResult::Ok(0)
    }
    fn store(&mut self, _mem: &MemOp, _addr: u64, _value: u64) -> crate::core::space::MemResult {
        crate::core::space::MemResult::Ok(())
    }
}

/// The log with the slot reads taken out: everything the guest can tell
/// apart, in order.
fn effects(t: &Trace) -> Vec<&str> {
    t.log
        .iter()
        .map(alloc::string::String::as_str)
        .filter(|line| !line.starts_with("read "))
        .collect()
}

/// The slot reads and what they returned, in order.
fn reads(t: &Trace) -> Vec<&str> {
    t.log
        .iter()
        .map(alloc::string::String::as_str)
        .filter(|line| line.starts_with("read "))
        .collect()
}

fn observe(block: &Block, slots: &[(RegSlot, u64)]) -> (crate::ir::Outcome, Trace) {
    let mut host = Trace::new(slots);
    let out = crate::ir::Interp::new()
        .run(block, &mut host)
        .expect("the block runs");
    (out, host)
}

/// Two guest instructions, each reading a register for the first time.
///
/// The shape every frontend in this tree emits and the one the pass exists
/// for: `insn_start`, `charge`, `get_slot`, arithmetic, repeat. Neither
/// slot is bound by an earlier boundary, so both reads may travel.
fn two_reads() -> Block {
    let mut b = BlockBuilder::new(0x1000, 0);
    b.insn_start(mark(0x1000, 0, &[]));
    b.charge(1);
    let x0 = b.get_slot(Type::I64, X0);
    let one = b.imm(Type::I64, Const::Int(1));
    let sum = b.binary(Opcode::ADD, Type::I64, x0, one);

    b.insn_start(mark(0x1002, 1, &[(X2, sum)]));
    b.charge(1);
    let x1 = b.get_slot(Type::I64, X1);
    let both = b.binary(Opcode::ADD, Type::I64, sum, x1);

    b.insn_start(mark(0x1004, 2, &[(X2, both)]));
    b.exit_tb();
    b.finish()
}

#[test]
fn a_slot_read_travels_to_the_top_of_the_block() {
    let block = two_reads();
    verify(&block).expect("the input block is well formed");
    assert_eq!(slot_reads(&block), vec![(2, 0), (7, 1)]);

    let out = hoist_slot_reads(&block);
    verify(&out).expect("hoisting must not break the block");

    // Both reads are now ahead of the block's first boundary, so a backend
    // that defers its bookkeeping has nothing at all to replay before
    // either of them — which is the whole saving.
    assert_eq!(slot_reads(&out), vec![(0, 0), (1, 1)], "{out}");
    assert_eq!(out.insts().len(), block.insts().len());
}

#[test]
fn hoisting_changes_nothing_the_interpreter_can_see() {
    let slots = [(X0, 7), (X1, 30)];
    let (want_out, want) = observe(&two_reads(), &slots);
    let (got_out, got) = observe(&hoist_slot_reads(&two_reads()), &slots);
    assert_eq!(want_out, got_out);
    assert_eq!(want.state, got.state, "the guest's registers differ");
    assert_eq!(want.ticks, got.ticks, "the tick count differs");
    // Not merely the same end state: the same sequence of everything the
    // guest can tell apart, which is the claim `ROADMAP.md` §0 makes about
    // two engines and the one a reordering is most likely to break. The
    // slot *reads* are what moved and are therefore filtered out of the
    // sequence — and checked separately, because moving one that returned
    // a different value is exactly the defect this pass could have.
    assert_eq!(
        effects(&want),
        effects(&got),
        "the host saw a different sequence"
    );
    assert_eq!(
        reads(&want),
        reads(&got),
        "a moved read returned something else"
    );
}

#[test]
fn a_read_of_a_slot_an_earlier_boundary_binds_stays_put() {
    // Rule 4. `X0` is bound by the first boundary, so reading it is what
    // makes a backend publish, and a read moved above that boundary would
    // publish a different mapping.
    let mut b = BlockBuilder::new(0x1000, 0);
    let seed = b.imm(Type::I64, Const::Int(9));
    b.insn_start(mark(0x1000, 0, &[(X0, seed)]));
    b.charge(1);
    let again = b.get_slot(Type::I64, X0);
    b.insn_start(mark(0x1002, 1, &[(X0, again)]));
    b.exit_tb();
    let block = b.finish();
    verify(&block).expect("well formed");

    let out = hoist_slot_reads(&block);
    assert_eq!(slot_reads(&out), slot_reads(&block), "{out}");
}

#[test]
fn a_read_below_a_branch_stays_below_it() {
    // Rules 1 and 2 together, in the shape a superblock's side exit has: a
    // `brcond` that jumps over an inline exit sequence, and a read after
    // the target. Above the branch it would run on a path that was leaving
    // the block; above the target it would leave the taken path reading a
    // temporary nothing assigned.
    let mut b = BlockBuilder::new(0x1000, 0);
    b.insn_start(mark(0x1000, 0, &[]));
    b.charge(1);
    let cond = b.imm(Type::I1, Const::Int(1));
    let branch = b.emit_raw(
        Opcode::BRCOND,
        Type::I64,
        None,
        None,
        &[cond],
        None,
        None,
        0,
    );
    b.exit_tb();
    let target = b.next_index();
    b.patch_aux(branch, target as u32);
    let x1 = b.get_slot(Type::I64, X1);
    b.insn_start(mark(0x1002, 1, &[(X2, x1)]));
    b.exit_tb();
    let block = b.finish();
    verify(&block).expect("well formed");

    let out = hoist_slot_reads(&block);
    verify(&out).expect("hoisting must not break the block");
    assert_eq!(slot_reads(&out), slot_reads(&block), "{out}");
}

#[test]
fn a_read_after_a_branch_target_hoists_only_as_far_as_the_target() {
    // The same block with a guest instruction after the target, so there
    // *is* somewhere legal to go: the read may join the region the target
    // opened, and no further.
    let mut b = BlockBuilder::new(0x1000, 0);
    b.insn_start(mark(0x1000, 0, &[]));
    b.charge(1);
    let cond = b.imm(Type::I1, Const::Int(1));
    let branch = b.emit_raw(
        Opcode::BRCOND,
        Type::I64,
        None,
        None,
        &[cond],
        None,
        None,
        0,
    );
    b.exit_tb();
    let target = b.next_index();
    b.patch_aux(branch, target as u32);
    b.insn_start(mark(0x1002, 1, &[]));
    b.charge(1);
    let x1 = b.get_slot(Type::I64, X1);
    b.insn_start(mark(0x1004, 2, &[(X2, x1)]));
    b.exit_tb();
    let block = b.finish();
    verify(&block).expect("well formed");

    let out = hoist_slot_reads(&block);
    verify(&out).expect("hoisting must not break the block");
    // One past the target: the target instruction is a landing site
    // nothing may move above (rule 1), so the read joins the region it
    // opened rather than displacing it, and the charge below it is what
    // the read no longer has to wait for.
    assert_eq!(slot_reads(&out), vec![(target + 1, 1)], "{out}");
    // And the branch still names the instruction it used to.
    let landed = out.insts()[branch].aux as usize;
    assert_eq!(landed, target, "the branch was repointed wrongly:\n{out}");
    assert_eq!(out.insts()[landed].op, Opcode::INSN_START, "{out}");
}

#[test]
fn a_read_below_a_helper_call_stays_below_it() {
    // Rule 3: a helper may write the guest's registers, so the value on
    // the two sides of one is not the same value.
    let mut b = BlockBuilder::new(0x1000, 0);
    b.insn_start(mark(0x1000, 0, &[]));
    b.charge(1);
    b.emit_raw(
        Opcode::CALL_HELPER,
        Type::I64,
        None,
        None,
        &[],
        None,
        None,
        0,
    );
    let x1 = b.get_slot(Type::I64, X1);
    b.insn_start(mark(0x1002, 1, &[(X2, x1)]));
    b.exit_tb();
    let block = b.finish();
    verify(&block).expect("well formed");

    let out = hoist_slot_reads(&block);
    assert_eq!(slot_reads(&out), slot_reads(&block), "{out}");
}

#[test]
fn a_read_below_a_pure_helper_call_moves_above_it() {
    // A pure helper touches no guest state, so it is crossed like
    // arithmetic.
    let mut b = BlockBuilder::new(0x1000, 0);
    b.insn_start(mark(0x1000, 0, &[]));
    b.charge(1);
    let _ = b.call_pure(Type::I64, None, 7, &[]);
    let x1 = b.get_slot(Type::I64, X1);
    b.insn_start(mark(0x1002, 1, &[(X2, x1)]));
    b.exit_tb();
    let block = b.finish();
    verify(&block).expect("well formed");

    let out = hoist_slot_reads(&block);
    let read = |block: &Block| {
        block
            .insts()
            .iter()
            .position(|i| i.op == Opcode::GET_SLOT)
            .expect("a read")
    };
    let helper = |block: &Block| {
        block
            .insts()
            .iter()
            .position(|i| i.op == Opcode::CALL_HELPER)
            .expect("a helper")
    };
    assert!(read(&out) < helper(&out), "{out}");
}

#[test]
fn a_block_with_nothing_to_hoist_is_returned_unchanged() {
    let block = parity_block(false);
    assert_eq!(hoist_slot_reads(&block), block);
}

#[test]
fn hoisting_is_idempotent_and_deterministic() {
    let once = hoist_slot_reads(&two_reads());
    let twice = hoist_slot_reads(&once);
    assert_eq!(once, twice, "a second pass moved something");
    assert_eq!(once, hoist_slot_reads(&two_reads()), "not deterministic");
}

#[test]
fn hoisting_composes_with_dead_code_elimination_either_way_round() {
    // The two passes are independent — one drops instructions and repoints
    // branches, the other moves them and repoints branches — and a
    // frontend may run them in either order. They must agree, or the block
    // a backend sees depends on a pipeline order nothing writes down.
    let block = two_reads();
    let a = eliminate_dead_code(&hoist_slot_reads(&block));
    let b = hoist_slot_reads(&eliminate_dead_code(&block));
    verify(&a).expect("well formed");
    verify(&b).expect("well formed");
    let slots = [(X0, 7), (X1, 30)];
    assert_eq!(observe(&a, &slots).1, observe(&b, &slots).1);
}
