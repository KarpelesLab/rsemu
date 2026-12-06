use super::*;
use alloc::vec::Vec;

#[test]
fn every_opcode_has_a_row() {
    let missing: Vec<usize> = (0..256).filter(|i| !LISTED[*i]).collect();
    assert!(missing.is_empty(), "unlisted opcodes: {missing:?}");
}

#[test]
fn exactly_eleven_encodings_are_holes() {
    let holes: Vec<u8> = (0..=255u8)
        .filter(|o| !decode(*o).class.is_documented())
        .collect();
    assert_eq!(
        holes,
        [
            0xd3, 0xdb, 0xdd, 0xe3, 0xe4, 0xeb, 0xec, 0xed, 0xf4, 0xfc, 0xfd
        ],
        "the SM83 matrix has eleven holes and these are they"
    );
}

#[test]
fn lengths_are_derived_and_correct() {
    // Spot checks across every length class. If these hold the derivation
    // holds, because nothing else feeds it.
    assert_eq!(decode(0x00).bytes(), 1, "NOP");
    assert_eq!(decode(0x06).bytes(), 2, "LD B,n8");
    assert_eq!(decode(0x01).bytes(), 3, "LD BC,n16");
    assert_eq!(decode(0x08).bytes(), 3, "LD (n16),SP");
    assert_eq!(decode(0xe0).bytes(), 2, "LDH (n8),A");
    assert_eq!(decode(0xe2).bytes(), 1, "LDH (C),A");
    assert_eq!(decode(0xf8).bytes(), 2, "LD HL,SP+e8");
    assert_eq!(decode(0x18).bytes(), 2, "JR e8");
    assert_eq!(decode(0x20).bytes(), 2, "JR NZ,e8");
    assert_eq!(decode(0xc3).bytes(), 3, "JP n16");
    assert_eq!(decode(0xe9).bytes(), 1, "JP HL");
    assert_eq!(decode(0xcd).bytes(), 3, "CALL n16");
    assert_eq!(decode(0xff).bytes(), 1, "RST $38");
    assert_eq!(decode(0x10).bytes(), 2, "STOP");
    assert_eq!(decode_cb(0x00).bytes(), 2, "RLC B");
    assert_eq!(decode_cb(0x7e).bytes(), 2, "BIT 7,(HL)");
}

#[test]
fn the_ld_block_is_a_square_with_one_hole_in_it() {
    for opcode in 0x40..=0x7fu8 {
        let insn = decode(opcode);
        if opcode == 0x76 {
            assert_eq!(insn.op, Op::HALT, "$76 is HALT, not LD (HL),(HL)");
            continue;
        }
        assert_eq!(insn.op, Op::LD, "{opcode:#04x}");
        assert_eq!(insn.dst, r8_operand(opcode >> 3), "{opcode:#04x} dst");
        assert_eq!(insn.src, r8_operand(opcode), "{opcode:#04x} src");
    }
}

#[test]
fn rst_carries_its_vector() {
    for (i, opcode) in [0xc7u8, 0xcf, 0xd7, 0xdf, 0xe7, 0xef, 0xf7, 0xff]
        .into_iter()
        .enumerate()
    {
        let insn = decode(opcode);
        assert_eq!(insn.op, Op::RST);
        assert_eq!(insn.dst, Operand::Vector((i as u8) * 8));
    }
}

#[test]
fn the_cb_page_covers_every_bit_of_every_register() {
    for bit in 0..8u8 {
        for reg in 0..8u8 {
            let base = 0x40 + bit * 8 + reg;
            assert_eq!(decode_cb(base).op, Op::BIT);
            assert_eq!(decode_cb(base).dst, Operand::Bit(bit));
            assert_eq!(decode_cb(base).src, r8_operand(reg));
            assert_eq!(decode_cb(base + 0x40).op, Op::RES);
            assert_eq!(decode_cb(base + 0x80).op, Op::SET);
        }
    }
}

#[test]
fn every_op_appears_somewhere() {
    for op in Op::ALL {
        let in_base = BASE.iter().any(|i| i.op == *op);
        let in_cb = PREFIXED.iter().any(|i| i.op == *op);
        assert!(in_base || in_cb, "{op:?} is declared but never encoded");
    }
}
