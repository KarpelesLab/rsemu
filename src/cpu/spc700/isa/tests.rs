use super::*;
use alloc::vec::Vec;

#[test]
fn every_opcode_has_a_row() {
    let missing: Vec<usize> = (0..256).filter(|i| !LISTED[*i]).collect();
    assert!(missing.is_empty(), "unlisted opcodes: {missing:02x?}");
}

#[test]
fn lengths_are_derived_and_correct() {
    assert_eq!(decode(0x00).bytes(), 1, "NOP");
    assert_eq!(decode(0xe8).bytes(), 2, "MOV A,#imm");
    assert_eq!(decode(0xe5).bytes(), 3, "MOV A,!abs");
    assert_eq!(decode(0x8f).bytes(), 3, "MOV dp,#imm");
    assert_eq!(decode(0xfa).bytes(), 3, "MOV dp,dp");
    assert_eq!(decode(0x03).bytes(), 3, "BBS dp.0,rel");
    assert_eq!(decode(0x2e).bytes(), 3, "CBNE dp,rel");
    assert_eq!(decode(0xfe).bytes(), 2, "DBNZ Y,rel");
    assert_eq!(decode(0x1f).bytes(), 3, "JMP [!abs+X]");
    assert_eq!(decode(0x4f).bytes(), 2, "PCALL u");
    assert_eq!(decode(0xaa).bytes(), 3, "MOV1 C,m.b");
    assert_eq!(decode(0x01).bytes(), 1, "TCALL 0");
    assert_eq!(decode(0xaf).bytes(), 1, "MOV (X)+,A");
}

#[test]
fn the_regular_columns_carry_their_numbers() {
    for hi in 0..16u8 {
        assert_eq!(decode(hi << 4 | 1).dst, Operand::Vector(hi));
        let set = decode(hi << 4 | 2);
        assert_eq!(set.op, if hi & 1 == 0 { Op::SET1 } else { Op::CLR1 });
        assert_eq!(set.dst, Operand::DpBit(hi >> 1));
        let br = decode(hi << 4 | 3);
        assert_eq!(br.op, if hi & 1 == 0 { Op::BBS } else { Op::BBC });
        assert_eq!(br.src, Operand::Rel);
    }
}

#[test]
fn source_bytes_come_first_except_a_displacement() {
    assert_eq!(decode(0x8f).byte_order(), [Operand::Imm, Operand::Dp]);
    assert_eq!(decode(0x2e).byte_order(), [Operand::Dp, Operand::Rel]);
}

#[test]
fn every_op_appears_somewhere() {
    for op in Op::ALL {
        assert!(TABLE.iter().any(|i| i.op == *op), "{op:?} is never encoded");
    }
}
