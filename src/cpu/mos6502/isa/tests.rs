use super::*;
use alloc::vec::Vec;

#[test]
fn every_opcode_is_described_exactly_once() {
    // The table initialiser fills with JAM; an omission would decode as a
    // plausible-looking halt rather than fail, which is the worst kind of
    // silence.
    let missing: Vec<usize> = (0..256).filter(|i| !LISTED[*i]).collect();
    assert!(missing.is_empty(), "opcodes not described: {missing:02x?}");
}

#[test]
fn the_documented_matrix_has_the_expected_size() {
    // 151 documented encodings is the number every 6502 reference agrees
    // on; if a row is mistyped as Documented this catches it.
    let documented = TABLE.iter().filter(|i| i.class.is_documented()).count();
    assert_eq!(documented, 151);
    let jams = TABLE.iter().filter(|i| i.op == Op::JAM).count();
    assert_eq!(jams, 12);
}

#[test]
fn mnemonics_match_their_variant_names() {
    assert_eq!(Op::LDA.mnemonic(), "LDA");
    assert_eq!(Op::USBC.mnemonic(), "USBC");
    for op in Op::ALL {
        assert!(!op.summary().is_empty(), "{op:?} has no summary");
        assert!(op.mnemonic().len() >= 3, "{op:?}");
    }
}

#[test]
fn every_declared_operation_is_reachable_from_some_opcode() {
    // An operation nothing decodes to is dead code pretending to be a
    // feature. Either table may reach it — half of these exist only on the
    // CMOS part and half only on the NMOS one.
    for op in Op::ALL {
        assert!(
            TABLE.iter().chain(CMOS_TABLE.iter()).any(|i| i.op == *op),
            "{op:?} is declared but unreachable"
        );
    }
}

#[test]
fn the_cmos_matrix_is_complete_and_entirely_documented() {
    let missing: Vec<usize> = (0..256).filter(|i| !CMOS_LISTED[*i]).collect();
    assert!(missing.is_empty(), "opcodes not described: {missing:02x?}");
    // WDC specifies every leftover encoding as a NOP with a stated length
    // and cycle count, so there is nothing undocumented left to flag.
    for (opcode, insn) in CMOS_TABLE.iter().enumerate() {
        assert!(
            insn.class.is_documented(),
            "{opcode:02x} {:?} is not documented on the CMOS part",
            insn.op
        );
        assert_ne!(insn.op, Op::JAM, "{opcode:02x} still jams");
    }
}

#[test]
fn the_cmos_matrix_fills_its_holes_with_nops_of_three_shapes() {
    // The datasheet's leftovers are not all one byte: columns $x3 and $xB
    // finish inside the opcode fetch, $x2 takes an operand it ignores, and
    // $5c/$dc/$fc are three bytes long.
    let single = (0..=255u8)
        .filter(|o| decode_as(Variant::Wdc65C02, *o).mode == Mode::Single)
        .count();
    assert_eq!(single, 30, "all sixteen of $x3 and $xB, less WAI and STP");
    assert_eq!(decode_as(Variant::Wdc65C02, 0x02).mode, Mode::Immediate);
    assert_eq!(decode_as(Variant::Wdc65C02, 0x44).mode, Mode::ZeroPage);
    assert_eq!(decode_as(Variant::Wdc65C02, 0x54).mode, Mode::ZeroPageX);
    for three in [0x5cu8, 0xdc, 0xfc] {
        let insn = decode_as(Variant::Wdc65C02, three);
        assert_eq!(insn.op, Op::NOP);
        assert_eq!(insn.bytes(), 3, "{three:02x}");
    }
}

#[test]
fn the_bit_group_maps_back_to_its_bit() {
    assert_eq!(Op::RMB0.bit_op(), Some(BitOp::Reset(0)));
    assert_eq!(Op::SMB7.bit_op(), Some(BitOp::Set(7)));
    assert_eq!(Op::BBR3.bit_op(), Some(BitOp::BranchClear(3)));
    assert_eq!(Op::BBS5.bit_op(), Some(BitOp::BranchSet(5)));
    assert_eq!(Op::BBS5.bit_op().unwrap().mask(), 0x20);
    assert_eq!(Op::LDA.bit_op(), None);
    // The encodings are regular: RMB<n> at $x7 for x even, SMB<n> for x
    // odd, BBR/BBS the same way at $xF.
    for bit in 0..8u8 {
        let rmb = 0x07 | (bit << 4);
        let smb = 0x87 | (bit << 4);
        let bbr = 0x0f | (bit << 4);
        let bbs = 0x8f | (bit << 4);
        let of = |o: u8| decode_as(Variant::Wdc65C02, o).op.bit_op();
        assert_eq!(of(rmb), Some(BitOp::Reset(bit)), "{rmb:02x}");
        assert_eq!(of(smb), Some(BitOp::Set(bit)), "{smb:02x}");
        assert_eq!(of(bbr), Some(BitOp::BranchClear(bit)), "{bbr:02x}");
        assert_eq!(of(bbs), Some(BitOp::BranchSet(bit)), "{bbs:02x}");
    }
}

#[test]
fn a_variant_names_itself_the_way_a_machine_file_spells_it() {
    for v in Variant::ALL {
        assert_eq!(Variant::from_name(v.name()), Some(*v));
        assert!(!v.summary().is_empty());
    }
    assert_eq!(Variant::from_name("z80"), None);
    assert!(Variant::Wdc65C02.is_cmos());
    assert!(!Variant::Nmos6502.is_cmos());
    assert!(!Variant::Ricoh2A03.is_cmos());
    // The NES's part is the NMOS matrix; only its adder differs.
    assert_eq!(table(Variant::Ricoh2A03), table(Variant::Nmos6502));
}

#[test]
fn the_cmos_part_replaces_the_nmos_undocumented_encodings() {
    // The three the Wozmon delay loop and every 65C02 assembler depend on.
    assert_eq!(decode_as(Variant::Wdc65C02, 0x3a).op, Op::DEC);
    assert_eq!(decode_as(Variant::Wdc65C02, 0x3a).mode, Mode::Accumulator);
    assert_eq!(decode_as(Variant::Wdc65C02, 0x1a).op, Op::INC);
    assert_eq!(decode_as(Variant::Wdc65C02, 0x80).op, Op::BRA);
    // ... and the same bytes on the NMOS part are still what they were.
    assert_eq!(decode(0x3a).op, Op::NOP);
    assert_eq!(decode(0x1a).op, Op::NOP);
    assert_eq!(decode(0x80).op, Op::NOP);
}

#[test]
fn lengths_follow_the_addressing_mode() {
    assert_eq!(decode(0xea).bytes(), 1); // NOP
    assert_eq!(decode(0xa9).bytes(), 2); // LDA #
    assert_eq!(decode(0xad).bytes(), 3); // LDA abs
    assert_eq!(decode(0x00).bytes(), 2); // BRK skips its signature byte
    assert_eq!(decode(0x6c).bytes(), 3); // JMP (ind)
}

#[test]
fn access_shape_matches_the_instruction_class() {
    assert_eq!(decode(0xbd).access, Access::Read); // LDA abs,X
    assert_eq!(decode(0x9d).access, Access::Write); // STA abs,X
    assert_eq!(decode(0xfe).access, Access::Modify); // INC abs,X
    assert_eq!(decode(0xff).access, Access::Modify); // ISC abs,X
    assert_eq!(decode(0x4c).access, Access::None); // JMP abs
}

#[test]
fn the_unstable_encodings_are_the_documented_six() {
    let unstable: Vec<u8> = (0..=255u8)
        .filter(|o| decode(*o).class == Class::Unstable)
        .collect();
    assert_eq!(unstable, [0x8b, 0x93, 0x9b, 0x9c, 0x9e, 0x9f, 0xab]);
}
