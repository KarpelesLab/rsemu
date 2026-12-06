use super::*;
use crate::core::value::Width;
use crate::ir::op::MemOp;
use alloc::vec;

fn mark(pc: u64, ticks: u64) -> InsnStart {
    InsnStart {
        pc,
        next_pc: pc + 4,
        ticks,
        live: Vec::new(),
    }
}

#[test]
fn a_block_keeps_its_operands_flat_and_reachable() {
    let mut b = BlockBuilder::new(0x8000_0000, 0);
    b.insn_start(mark(0x8000_0000, 0));
    let a = b.imm(Type::I64, Const::Int(1));
    let c = b.imm(Type::I64, Const::Int(2));
    let sum = b.binary(Opcode::ADD, Type::I64, a, c);
    b.exit_tb();
    let block = b.finish();

    assert_eq!(block.temp_count(), 3);
    assert_eq!(block.type_of(sum), Some(Type::I64));
    // The add's operands come back in order, out of the shared array.
    let add = block
        .insts()
        .iter()
        .position(|i| i.op == Opcode::ADD)
        .expect("the add is in the block");
    assert_eq!(block.srcs(add), &[a, c]);
    // and the immediate moves carry no sources at all.
    assert!(block.srcs(1).is_empty());
}

#[test]
fn carry_producing_ops_get_a_second_result_of_one_bit() {
    let mut b = BlockBuilder::new(0, 0);
    let x = b.imm(Type::I32, Const::Int(0xffff_ffff));
    let y = b.imm(Type::I32, Const::Int(1));
    let carry_in = b.imm(Type::I1, Const::Int(0));
    let (sum, carry_out) = b.addc(Opcode::ADDC, Type::I32, x, y, carry_in);
    let block = b.finish();

    assert_eq!(block.type_of(sum), Some(Type::I32));
    assert_eq!(block.type_of(carry_out), Some(Type::I1));
}

#[test]
fn a_boundary_marker_points_at_its_record() {
    let mut b = BlockBuilder::new(0x100, 0);
    b.insn_start(mark(0x100, 0));
    b.charge(1);
    b.insn_start(mark(0x104, 1));
    b.charge(1);
    let block = b.finish();

    assert_eq!(block.marks().len(), 2);
    assert_eq!(block.marks()[1].pc, 0x104);
    // Ticks are cumulative from block entry, which is what makes them
    // reconstructible at a mid-block fault.
    assert_eq!(block.marks()[1].ticks, 1);
    let starts: Vec<u32> = block
        .insts()
        .iter()
        .filter(|i| i.op == Opcode::INSN_START)
        .map(|i| i.aux)
        .collect();
    assert_eq!(starts, vec![0, 1]);
}

#[test]
fn a_load_carries_its_descriptor() {
    let mut b = BlockBuilder::new(0, 0);
    let addr = b.imm(Type::I64, Const::Int(0x2002));
    let mut mem = MemOp::load(Width::U8);
    mem.volatile = true;
    let value = b.load(Type::I32, addr, mem);
    let block = b.finish();

    let ld = block
        .insts()
        .iter()
        .find(|i| i.op == Opcode::LD)
        .expect("the load is in the block");
    assert_eq!(ld.dst, Some(value));
    assert!(ld.mem.expect("a load has a descriptor").volatile);
}

#[test]
fn a_block_dumps_itself_for_a_differential_report() {
    let mut b = BlockBuilder::new(0x80, 0x1);
    b.insn_start(mark(0x80, 0));
    let a = b.imm(Type::I32, Const::Int(5));
    let _ = b.unary(Opcode::NEG, Type::I32, a);
    let text = alloc::format!("{}", b.finish());
    assert!(text.starts_with("block 0x80 key 0x1\n"), "{text}");
    assert!(text.contains("insn_start"), "{text}");
    assert!(text.contains("t1 = neg.i32 t0"), "{text}");
}
