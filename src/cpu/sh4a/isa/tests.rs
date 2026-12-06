use super::*;

#[test]
fn every_row_has_its_bits_inside_its_mask() {
    for row in TABLE {
        assert_eq!(row.bits & !row.mask, 0, "{:?}", row.op);
    }
}

#[test]
fn no_two_rows_overlap() {
    // Two rows overlap when some word matches both: their fixed bits agree
    // wherever both masks fix them. The manual's map has no such pair, so
    // decode order is irrelevant — and a typo that makes one would show
    // up here rather than as a silently shadowed instruction.
    for (i, a) in TABLE.iter().enumerate() {
        for b in &TABLE[i + 1..] {
            let both = a.mask & b.mask;
            assert!(
                a.bits & both != b.bits & both,
                "{:?} and {:?} overlap",
                a.op,
                b.op
            );
        }
    }
}

#[test]
fn decode_agrees_with_a_linear_scan_for_every_word() {
    for word in 0..=u16::MAX {
        let linear = TABLE.iter().find(|r| word & r.mask == r.bits);
        assert_eq!(
            decode(word).map(|r| r.op),
            linear.map(|r| r.op),
            "{word:04x}"
        );
    }
}

#[test]
fn the_architecturally_undefined_code_is_undefined() {
    // H'FFFD is the one code the manual guarantees to be illegal (§5.6.2).
    assert!(decode(0xfffd).is_none());
}

#[test]
fn a_sample_of_encodings_decodes_to_the_manuals_operations() {
    assert_eq!(decode(0x0009).unwrap().op, Op::Nop);
    assert_eq!(decode(0x6123).unwrap().op, Op::Mov);
    assert_eq!(decode(0xe1ff).unwrap().op, Op::MovI);
    assert_eq!(decode(0x412e).unwrap().op, Op::LdcVbr);
    assert_eq!(decode(0x41de).unwrap().op, Op::LdcBank);
    assert_eq!(decode(0x0182).unwrap().op, Op::StcBank);
    assert_eq!(decode(0xf1fd).unwrap().op, Op::Ftrv);
    assert_eq!(decode(0xf2fd).unwrap().op, Op::Fsca);
    assert_eq!(decode(0xf3fd).unwrap().op, Op::Fschg);
    assert_eq!(decode(0x002b).unwrap().op, Op::Rte);
    assert!(decode(0x3001).is_none());
}

#[test]
fn branch_targets_are_relative_to_pc_plus_four() {
    assert_eq!(branch8(0x1000, 0x89fe), 0x1000);
    assert_eq!(branch12(0x1000, 0xaffe), 0x1000);
    assert_eq!(branch12(0x1000, 0xa7ff), 0x1000 + 4 + 0xffe);
    assert_eq!(pc_long(0x1002, 0xd001), 0x1008);
}
