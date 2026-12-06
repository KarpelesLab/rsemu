use super::*;
use crate::ir::block::{BlockBuilder, InsnStart, RegSlot};
use crate::ir::op::Opcode;
use crate::ir::types::{Const, Type};
use alloc::vec;

const SAVED: [u8; 2] = [0, 1];
const VOLATILE: [u8; 2] = [2, 3];

fn banks() -> RegBanks<'static> {
    RegBanks {
        saved: &SAVED,
        volatile: &VOLATILE,
    }
}

fn mark(pc: u64, live: &[(RegSlot, Temp)]) -> InsnStart {
    InsnStart {
        pc,
        next_pc: pc + 4,
        ticks: 0,
        live: live.to_vec(),
    }
}

fn run(block: &Block, calls: &[bool]) -> Allocation {
    run_with(block, calls, &[])
}

fn run_with(block: &Block, inside: &[bool], before: &[bool]) -> Allocation {
    let live = Liveness::compute(block);
    linear_scan(block, &live, &banks(), &CallSites { inside, before })
}

#[test]
fn a_short_chain_gets_registers_and_reuses_them() {
    let mut b = BlockBuilder::new(0, 0);
    b.insn_start(mark(0, &[]));
    let x = b.imm(Type::I64, Const::Int(1));
    let y = b.unary(Opcode::NEG, Type::I64, x);
    let z = b.unary(Opcode::NOT, Type::I64, y);
    b.insn_start(mark(4, &[(RegSlot(0), z)]));
    b.exit_tb();
    let block = b.finish();
    let calls = vec![true, false, false, false, true, false];
    let alloc = run(&block, &calls);

    // No call falls between any definition and its use, so all three take
    // the volatile bank — and there are only two of those, so the third
    // reuses the first's register.
    assert!(matches!(alloc.home(x), Home::Reg(_)), "{alloc:?}");
    assert!(matches!(alloc.home(y), Home::Reg(_)));
    assert!(matches!(alloc.home(z), Home::Reg(_)));
    assert_eq!(alloc.home(x), alloc.home(z), "the register was not reused");

    // and `z` is named at a boundary, so its frame slot is written too.
    assert!(alloc.frame_backed(z));
    assert!(!alloc.frame_backed(x));
}

#[test]
fn a_value_that_outlives_a_call_takes_a_saved_register() {
    let mut b = BlockBuilder::new(0, 0);
    b.insn_start(mark(0, &[]));
    let x = b.imm(Type::I64, Const::Int(1));
    // A call between the definition and the use.
    b.charge(1);
    let y = b.unary(Opcode::NEG, Type::I64, x);
    b.insn_start(mark(4, &[(RegSlot(0), y)]));
    b.exit_tb();
    let block = b.finish();
    let calls = vec![true, false, true, false, true, false];
    let alloc = run(&block, &calls);

    let Home::Reg(r) = alloc.home(x) else {
        panic!("x should have a register: {alloc:?}");
    };
    assert!(SAVED.contains(&r), "a value that crosses a call took r{r}");
}

#[test]
fn a_definition_a_branch_jumps_over_never_reaches_a_register() {
    // The rule the textbook does not have: on the taken path the register
    // holds the previous owner's value and the frame holds zero, and the
    // interpreter reads zero.
    let mut b = BlockBuilder::new(0, 0);
    b.insn_start(mark(0, &[]));
    let sel = b.imm(Type::I1, Const::Int(1));
    let branch = b.emit_raw(Opcode::BRCOND, Type::I1, None, None, &[sel], None, None, 0);
    let skipped = b.imm(Type::I64, Const::Int(7));
    b.patch_aux(branch, b.next_index() as u32);
    // Read after the branch target: undefined when the branch was taken.
    let _ = b.unary(Opcode::NEG, Type::I64, skipped);
    b.insn_start(mark(4, &[]));
    b.exit_tb();
    let block = b.finish();
    let alloc = run(&block, &vec![false; block.insts().len()]);
    assert_eq!(alloc.home(skipped), Home::Frame, "{alloc:?}");
    // The selector is defined before the branch, so it is unaffected.
    assert!(matches!(alloc.home(sel), Home::Reg(_)));
}

#[test]
fn running_out_of_registers_spills_the_longest_lived() {
    // Five values all live at once over four registers: the one whose last
    // use is furthest away loses, which is the textbook rule.
    let mut b = BlockBuilder::new(0, 0);
    b.insn_start(mark(0, &[]));
    let mut temps = Vec::new();
    for i in 0..5u128 {
        temps.push(b.imm(Type::I64, Const::Int(i)));
    }
    // Consume them in reverse, so the first-defined is the last-used.
    let mut acc = temps[4];
    for t in temps.iter().rev().skip(1) {
        acc = b.binary(Opcode::ADD, Type::I64, acc, *t);
    }
    b.insn_start(mark(4, &[(RegSlot(0), acc)]));
    b.exit_tb();
    let block = b.finish();
    let alloc = run(&block, &vec![false; block.insts().len()]);

    let spilled: Vec<Temp> = temps
        .iter()
        .copied()
        .filter(|t| alloc.home(*t) == Home::Frame)
        .collect();
    assert_eq!(spilled, vec![temps[0]], "{alloc:?}");
    assert_eq!(alloc.in_registers() + alloc.in_frame(), block.temp_count());
}

#[test]
fn two_results_of_one_instruction_never_share_a_register() {
    // A widening multiply whose low half nothing reads: its interval is
    // the single point where both results are defined, and expiring it
    // there would give the high half the low half's register — which the
    // backend then writes the high half into after it has already written
    // the low one.
    let mut b = BlockBuilder::new(0, 0);
    b.insn_start(mark(0, &[]));
    let x = b.imm(Type::I64, Const::Int(7));
    let y = b.imm(Type::I64, Const::Int(9));
    let lo = b.temp(Type::I64);
    let hi = b.temp(Type::I64);
    b.emit_raw(
        Opcode::MULU2,
        Type::I64,
        Some(lo),
        Some(hi),
        &[x, y],
        None,
        None,
        0,
    );
    b.insn_start(mark(4, &[(RegSlot(0), hi)]));
    b.exit_tb();
    let block = b.finish();
    let alloc = run(&block, &vec![false; block.insts().len()]);
    assert!(matches!(alloc.home(hi), Home::Reg(_)), "{alloc:?}");
    assert_ne!(
        alloc.home(lo),
        alloc.home(hi),
        "both results of one instruction took the same register: {alloc:?}"
    );
}

#[test]
fn a_value_read_at_an_instruction_a_call_runs_ahead_of_takes_a_saved_register() {
    // The asymmetry rule 2 states, in the one shape that separates the two
    // arrays: `x` is defined at one instruction and *read* at the next, and
    // a call runs in the gap between them. Recorded as `inside` the reader
    // it would not cross — an operand is read before its instruction's own
    // call — so the volatile bank would look safe and the callee would
    // destroy the value. Recorded as `before`, it crosses.
    let mut b = BlockBuilder::new(0, 0);
    b.insn_start(mark(0, &[]));
    let x = b.imm(Type::I64, Const::Int(1));
    let y = b.unary(Opcode::NEG, Type::I64, x);
    b.insn_start(mark(4, &[(RegSlot(0), y)]));
    b.exit_tb();
    let block = b.finish();
    let n = block.insts().len();

    // The reader is instruction 2. As an `inside` call it does not reach
    // `x`, whose interval ends there.
    let mut inside = vec![false; n];
    inside[2] = true;
    let Home::Reg(r) = run_with(&block, &inside, &[]).home(x) else {
        panic!("x should have a register");
    };
    assert!(VOLATILE.contains(&r), "r{r} was not the volatile bank");

    // The same call in the gap ahead of instruction 2 does reach it.
    let mut before = vec![false; n];
    before[2] = true;
    let Home::Reg(r) = run_with(&block, &[], &before).home(x) else {
        panic!("x should still have a register");
    };
    assert!(SAVED.contains(&r), "a value a gap call crosses took r{r}");
}

#[test]
fn the_allocation_is_the_same_every_time() {
    let mut b = BlockBuilder::new(0, 0);
    b.insn_start(mark(0, &[]));
    let mut acc = b.imm(Type::I64, Const::Int(1));
    for i in 0..12u128 {
        let k = b.imm(Type::I64, Const::Int(i));
        acc = b.binary(Opcode::ADD, Type::I64, acc, k);
    }
    b.insn_start(mark(4, &[(RegSlot(0), acc)]));
    b.exit_tb();
    let block = b.finish();
    let calls = vec![false; block.insts().len()];
    assert_eq!(run(&block, &calls), run(&block, &calls));
}

#[test]
fn the_control_allocation_gives_nothing_a_register() {
    let mut b = BlockBuilder::new(0, 0);
    b.insn_start(mark(0, &[]));
    let x = b.imm(Type::I64, Const::Int(1));
    b.insn_start(mark(4, &[(RegSlot(0), x)]));
    b.exit_tb();
    let block = b.finish();
    let alloc = Allocation::none(&block);
    assert_eq!(alloc.in_registers(), 0);
    for t in 0..block.temp_count() {
        assert!(alloc.frame_backed(Temp(t as u32)));
    }
}

#[test]
fn a_rematerialized_temporary_takes_no_register_and_leaves_one_for_its_neighbour() {
    // Five values live at once over four registers, as in
    // `running_out_of_registers_spills_the_longest_lived` — except that
    // the backend has said it can produce the first of them at every read.
    // That one then needs no home, and the four that are left fit.
    let mut b = BlockBuilder::new(0, 0);
    b.insn_start(mark(0, &[]));
    let mut temps = Vec::new();
    for i in 0..5u128 {
        temps.push(b.imm(Type::I64, Const::Int(i)));
    }
    let mut acc = temps[4];
    for t in temps.iter().rev().skip(1) {
        acc = b.binary(Opcode::ADD, Type::I64, acc, *t);
    }
    b.insn_start(mark(4, &[(RegSlot(0), acc)]));
    b.exit_tb();
    let block = b.finish();
    let live = Liveness::compute(&block);
    let sites = CallSites::default();

    let plain = linear_scan(&block, &live, &banks(), &sites);
    assert_eq!(plain.home(temps[0]), Home::Frame, "the control spills it");
    assert!(plain.frame_backed(temps[0]));
    assert!(!plain.absent(temps[0]));

    let mut offered = vec![false; block.temp_count()];
    offered[temps[0].index()] = true;
    let alloc = linear_scan_except(&block, &live, &banks(), &sites, &offered);
    assert!(alloc.absent(temps[0]));
    // Not in a register, and not in the frame either: nothing writes it.
    assert_eq!(alloc.home(temps[0]), Home::Frame);
    assert!(!alloc.frame_backed(temps[0]));
    for t in &temps[1..] {
        assert!(matches!(alloc.home(*t), Home::Reg(_)), "{alloc:?}");
        assert!(!alloc.absent(*t));
    }
    // An offer that names nothing is the plain allocation.
    assert_eq!(
        linear_scan_except(&block, &live, &banks(), &sites, &[]),
        plain
    );
}

#[test]
fn an_offer_is_declined_where_the_frame_has_to_hold_the_value() {
    // Two temporaries the backend would happily rematerialize and may
    // not: one a boundary names, which the exception path reads out of
    // the frame, and one whose definition a branch jumps over, where what
    // a later read sees is the frame's business (rule 1).
    let mut b = BlockBuilder::new(0, 0);
    b.insn_start(mark(0, &[]));
    let named = b.imm(Type::I64, Const::Int(5));
    let sel = b.imm(Type::I1, Const::Int(1));
    let branch = b.emit_raw(Opcode::BRCOND, Type::I1, None, None, &[sel], None, None, 0);
    let skipped = b.imm(Type::I64, Const::Int(7));
    b.patch_aux(branch, b.next_index() as u32);
    let _ = b.unary(Opcode::NEG, Type::I64, skipped);
    b.insn_start(mark(4, &[(RegSlot(0), named)]));
    b.exit_tb();
    let block = b.finish();
    let live = Liveness::compute(&block);
    let everything = vec![true; block.temp_count()];
    let alloc = linear_scan_except(&block, &live, &banks(), &CallSites::default(), &everything);

    assert!(!alloc.absent(named), "{alloc:?}");
    assert!(alloc.frame_backed(named));
    assert!(!alloc.absent(skipped), "{alloc:?}");
    assert_eq!(alloc.home(skipped), Home::Frame);
    assert!(alloc.frame_backed(skipped));
    // And the ordinary case beside them is taken.
    assert!(alloc.absent(sel));
}
