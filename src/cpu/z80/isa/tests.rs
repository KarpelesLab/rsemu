use super::*;
use alloc::vec::Vec;

#[test]
fn every_base_and_cb_encoding_is_written_out() {
    // An unassigned row would silently decode as an undocumented NOP,
    // which is right for the ED page's holes and wrong everywhere else.
    assert!(BASE_LISTED.iter().all(|&b| b), "a base-page row is missing");
    assert!(CB_LISTED.iter().all(|&b| b), "a CB-page row is missing");
    assert_eq!(
        ED_LISTED.iter().filter(|&&b| b).count(),
        80,
        "the ED page has 64 rows at $40-$7f plus 16 block instructions"
    );
}

#[test]
fn the_four_prefix_bytes_are_the_only_prefix_rows() {
    let prefixes: Vec<u8> = (0..=255u8).filter(|&o| decode(o).is_prefix()).collect();
    assert_eq!(prefixes, [0xcb, 0xdd, 0xed, 0xfd]);
}

#[test]
fn an_index_prefix_renames_the_halves_but_not_across_a_displacement() {
    // LD H,L -> LD IXH,IXL: no memory operand, so both halves move.
    let ld_h_l = index_substitute(decode(0x65), Index::Ix);
    assert_eq!(ld_h_l.dst, Operand::Reg(R8::Ixh));
    assert_eq!(ld_h_l.src, Operand::Reg(R8::Ixl));

    // LD H,(HL) -> LD H,(IX+d): the displacement wins and H stays H.
    let ld_h_hl = index_substitute(decode(0x66), Index::Ix);
    assert_eq!(ld_h_hl.dst, Operand::Reg(R8::H));
    assert_eq!(ld_h_hl.src, Operand::Idx(R16::Ix));

    // LD (HL),H -> LD (IX+d),H, same reason from the other side.
    let ld_hl_h = index_substitute(decode(0x74), Index::Iy);
    assert_eq!(ld_hl_h.dst, Operand::Idx(R16::Iy));
    assert_eq!(ld_hl_h.src, Operand::Reg(R8::H));
}

#[test]
fn ex_de_hl_ignores_the_prefix_but_ex_sp_hl_does_not() {
    let ex_de = index_substitute(decode(0xeb), Index::Ix);
    assert_eq!(
        (ex_de.op, ex_de.dst, ex_de.src),
        (Op::EX, decode(0xeb).dst, decode(0xeb).src)
    );
    // The prefix byte itself is still a redundant one, so the encoding is
    // undocumented even though the instruction it runs is not.
    assert_eq!(ex_de.class, Class::Undocumented);
    let ex_sp = index_substitute(decode(0xe3), Index::Ix);
    assert_eq!(ex_sp.dst, Operand::Ind(R16::Sp));
    assert_eq!(ex_sp.src, Operand::Reg16(R16::Ix));
}

#[test]
fn the_ddcb_page_copies_its_result_into_the_encoded_register() {
    // DD CB d 00 is RLC (IX+d) *and* LD B,(IX+d)'s result.
    let rlc = decode_ddcb(0x00, Index::Ix);
    assert_eq!(rlc.op, Op::RLC);
    assert_eq!(rlc.dst, Operand::Idx(R16::Ix));
    assert_eq!(rlc.also, Some(R8::B));
    assert_eq!(rlc.class, Class::Undocumented);

    // r == 6 is the documented form and copies nothing.
    let rlc6 = decode_ddcb(0x06, Index::Ix);
    assert_eq!(rlc6.also, None);
    assert_eq!(rlc6.class, Class::Documented);

    // BIT has no result to copy, whatever the r field says.
    let bit = decode_ddcb(0x41, Index::Iy);
    assert_eq!(bit.op, Op::BIT);
    assert_eq!(bit.dst, Operand::Bit(0));
    assert_eq!(bit.src, Operand::Idx(R16::Iy));
    assert_eq!(bit.also, None);
}

#[test]
fn operand_bytes_matches_the_encodings_length() {
    assert_eq!(decode(0x00).operand_bytes(), 0); // NOP
    assert_eq!(decode(0x06).operand_bytes(), 1); // LD B,n
    assert_eq!(decode(0x21).operand_bytes(), 2); // LD HL,nn
    assert_eq!(decode(0x32).operand_bytes(), 2); // LD (nn),A
    assert_eq!(decode(0x18).operand_bytes(), 1); // JR e
    assert_eq!(decode(0xdb).operand_bytes(), 1); // IN A,(n)
    // LD (IX+d),n carries the displacement *and* the immediate.
    assert_eq!(index_substitute(decode(0x36), Index::Ix).operand_bytes(), 2);
}

#[test]
fn mnemonics_are_unique_per_operation() {
    let mut seen: Vec<&str> = Op::ALL.iter().map(|o| o.mnemonic()).collect();
    seen.sort_unstable();
    let before = seen.len();
    seen.dedup();
    assert_eq!(before, seen.len(), "two operations share a mnemonic");
}
