use super::*;
use alloc::vec::Vec;

#[test]
fn every_opcode_is_described_exactly_once() {
    let missing: Vec<usize> = (0..256).filter(|i| !LISTED[*i]).collect();
    assert!(missing.is_empty(), "opcodes not described: {missing:02x?}");
}

#[test]
fn every_declared_operation_is_reachable() {
    for op in Op::ALL {
        assert!(
            TABLE.iter().any(|i| i.op == *op),
            "{op:?} is declared but no opcode decodes to it"
        );
    }
}

#[test]
fn there_is_exactly_one_nop_and_the_table_has_92_operations() {
    // The initialiser fills with NOP; only $EA may really be one.
    assert_eq!(TABLE.iter().filter(|i| i.op == Op::NOP).count(), 1);
    // The datasheet's instruction count: 92 mnemonics. JML and JSL are
    // written as separate mnemonics here, as Eyes & Lichty do.
    assert_eq!(Op::ALL.len(), 92);
}

#[test]
fn immediate_length_follows_the_flags() {
    let lda = decode(0xa9);
    assert_eq!(lda.bytes(true, true), 2);
    assert_eq!(lda.bytes(false, true), 3);
    let ldx = decode(0xa2);
    assert_eq!(ldx.bytes(false, true), 2);
    assert_eq!(ldx.bytes(true, false), 3);
    // REP is one byte of immediate whatever M and X say.
    assert_eq!(decode(0xc2).bytes(false, false), 2);
    assert_eq!(decode(0x5c).bytes(true, true), 4);
    assert_eq!(decode(0x54).bytes(true, true), 3);
}

#[test]
fn index_width_operations_are_the_six_index_ones() {
    let n = Op::ALL.iter().filter(|o| o.index_width()).count();
    assert_eq!(n, 6);
}
