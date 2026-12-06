use super::*;
use crate::ir::block::{BlockBuilder, InsnStart};
use crate::ir::types::Const;
use alloc::vec::Vec;

fn mark(pc: u64, ticks: u64) -> InsnStart {
    InsnStart {
        pc,
        next_pc: pc + 4,
        ticks,
        live: Vec::new(),
    }
}

fn wellformed() -> BlockBuilder {
    let mut b = BlockBuilder::new(0x1000, 0);
    b.insn_start(mark(0x1000, 0));
    b.charge(1);
    b
}

#[test]
fn a_wellformed_block_verifies() {
    let mut b = wellformed();
    let x = b.imm(Type::I64, Const::Int(7));
    let _ = b.binary(Opcode::ADD, Type::I64, x, x);
    b.exit_tb();
    verify(&b.finish()).expect("this block is well formed");
}

#[test]
fn a_block_without_a_terminator_is_rejected() {
    let mut b = wellformed();
    let _ = b.imm(Type::I64, Const::Int(1));
    let err = verify(&b.finish()).expect_err("no terminator");
    assert!(format!("{err}").contains("does not end in a terminator"));
}

#[test]
fn an_empty_block_is_rejected() {
    let err = verify(&BlockBuilder::new(0x20, 0).finish()).expect_err("empty");
    assert!(format!("{err}").contains("is empty"));
}

#[test]
fn a_charge_before_any_boundary_is_rejected() {
    // The tick count is hashed, so a tick that belongs to no guest
    // instruction cannot be reconstructed at a fault.
    let mut b = BlockBuilder::new(0x1000, 0);
    b.charge(1);
    b.exit_tb();
    let err = verify(&b.finish()).expect_err("unattributed charge");
    assert!(format!("{err}").contains("before the first guest instruction boundary"));
}

#[test]
fn ticks_may_not_run_backwards_across_a_boundary() {
    let mut b = BlockBuilder::new(0x1000, 0);
    b.insn_start(mark(0x1000, 5));
    b.insn_start(mark(0x1004, 2));
    b.exit_tb();
    let err = verify(&b.finish()).expect_err("ticks went backwards");
    assert!(format!("{err}").contains("ticks went backwards"));
}

#[test]
fn equal_ticks_across_a_boundary_are_fine() {
    // Equal is not backwards: an instruction that charges nothing is
    // ordinary, and the counter simply does not move.
    let mut b = BlockBuilder::new(0x1000, 0);
    b.insn_start(mark(0x1000, 3));
    b.insn_start(mark(0x1004, 3));
    b.exit_tb();
    verify(&b.finish()).expect("equal ticks are legal");
}

#[test]
fn using_a_temporary_before_it_is_assigned_is_rejected() {
    let mut b = wellformed();
    let later = b.temp(Type::I64);
    let _ = b.binary(Opcode::ADD, Type::I64, later, later);
    b.exit_tb();
    let err = verify(&b.finish()).expect_err("use before def");
    assert!(format!("{err}").contains("used before it is assigned"));
}

#[test]
fn a_carry_in_must_be_one_bit() {
    let mut b = wellformed();
    let a = b.imm(Type::I32, Const::Int(1));
    let wide_carry = b.imm(Type::I32, Const::Int(1));
    let _ = b.addc(Opcode::ADDC, Type::I32, a, a, wide_carry);
    b.exit_tb();
    let err = verify(&b.finish()).expect_err("carry must be i1");
    assert!(format!("{err}").contains("is i32 where i1 is required"));
}

#[test]
fn a_block_may_hold_several_terminators_because_a_superblock_has_side_exits() {
    // The rule used to be "a terminator is the last instruction", and it
    // was wrong the moment traces landed: a superblock merges across a
    // branch and leaves the other side as an inline exit sequence, which
    // ends in a terminator with the rest of the trace after it
    // (`ROADMAP.md` §9, mechanism 4).
    let mut b = wellformed();
    let cond = b.imm(Type::I1, Const::Int(1));
    let over = b.emit_raw(
        Opcode::BRCOND,
        Type::I64,
        None,
        None,
        &[cond],
        None,
        None,
        0,
    );
    b.insn_start(mark(0x1004, 1));
    b.exit_tb();
    b.patch_aux(over, b.next_index() as u32);
    b.insn_start(mark(0x1008, 1));
    b.exit_tb();
    verify(&b.finish()).expect("two exits are legal");
}

#[test]
fn a_bit_count_over_an_operand_of_another_width_is_rejected() {
    // The hole this rule closes: `Interp` counts leading zeros in a `u128`
    // and subtracts `128 - w`, so `clz.i32` over an `i64` operand holding
    // anything above `2^32` underflowed and panicked in a debug build — on
    // a block the verifier used to accept. The width is an *operand* of
    // these ops, not just the width their result is masked to.
    let mut b = wellformed();
    let wide = b.imm(Type::I64, Const::Int(0x1_0000_0000));
    let narrow = b.temp(Type::I32);
    b.emit_raw(
        Opcode::CLZ,
        Type::I32,
        Some(narrow),
        None,
        &[wide],
        None,
        None,
        0,
    );
    b.exit_tb();
    let err = verify(&b.finish()).expect_err("the widths disagree");
    assert!(
        format!("{err}").contains("is i64 where i32 is required"),
        "{err}"
    );
}

#[test]
fn a_rotate_takes_its_amount_from_an_operand_of_any_width() {
    // The counterpart, and the reason the rule is stated per operand
    // rather than per instruction: a rotate's *value* decides the width,
    // its *amount* is reduced modulo that width whatever type it has, and
    // `cpu::x86::lift` really does hand a count of a different type.
    let mut b = wellformed();
    let value = b.imm(Type::I32, Const::Int(0x1234));
    let amount = b.imm(Type::I64, Const::Int(3));
    let _ = b.binary(Opcode::ROTL, Type::I32, value, amount);
    b.exit_tb();
    verify(&b.finish()).expect("only the value operand carries the width");
}

#[test]
fn a_widening_multiply_checks_both_of_its_value_operands() {
    let mut b = wellformed();
    let a = b.imm(Type::I32, Const::Int(3));
    let wide = b.imm(Type::I64, Const::Int(5));
    let lo = b.temp(Type::I32);
    let hi = b.temp(Type::I32);
    b.emit_raw(
        Opcode::MULU2,
        Type::I32,
        Some(lo),
        Some(hi),
        &[a, wide],
        None,
        None,
        0,
    );
    b.exit_tb();
    let err = verify(&b.finish()).expect_err("the second operand is wider");
    assert!(
        format!("{err}").contains("is i64 where i32 is required"),
        "{err}"
    );
}

#[test]
fn a_backward_branch_inside_a_block_is_rejected() {
    // `pass`'s liveness is a single backward walk, which is exact only for
    // forward control flow. A block with a loop in it would get a wrong
    // live set rather than an error, so the verifier refuses one.
    let mut b = wellformed();
    let cond = b.imm(Type::I1, Const::Int(1));
    let at = b.next_index() as u32;
    let _ = b.emit_raw(
        Opcode::BRCOND,
        Type::I64,
        None,
        None,
        &[cond],
        None,
        None,
        at,
    );
    b.exit_tb();
    let err = verify(&b.finish()).expect_err("a backward branch");
    assert!(format!("{err}").contains("must branch forward"), "{err}");
}

#[test]
fn a_branch_off_the_end_of_the_block_is_rejected() {
    let mut b = wellformed();
    let cond = b.imm(Type::I1, Const::Int(1));
    let _ = b.emit_raw(
        Opcode::BRCOND,
        Type::I64,
        None,
        None,
        &[cond],
        None,
        None,
        99,
    );
    b.exit_tb();
    let err = verify(&b.finish()).expect_err("a branch off the end");
    assert!(format!("{err}").contains("outside the block"), "{err}");
}
