use super::*;
use alloc::format;

fn text(pc: u32, words: &[u16]) -> alloc::string::String {
    format!("{}", disassemble(pc, words))
}

#[test]
fn moves() {
    assert_eq!(text(0x400, &[0x3628, 0x1234]), "MOVE.W $1234(A0),D3");
    assert_eq!(text(0x400, &[0x2000]), "MOVE.L D0,D0");
    assert_eq!(text(0x400, &[0x7042]), "MOVEQ #$42,D0");
    assert_eq!(text(0x400, &[0x3040]), "MOVEA.W D0,A0");
    assert_eq!(
        text(0x400, &[0x23fc, 0x1234, 0x5678, 0x0000, 0x0100]),
        "MOVE.L #$12345678,$00000100.l"
    );
}

#[test]
fn addressing_modes() {
    assert_eq!(text(0x400, &[0x1010]), "MOVE.B (A0),D0");
    assert_eq!(text(0x400, &[0x1018]), "MOVE.B (A0)+,D0");
    assert_eq!(text(0x400, &[0x1020]), "MOVE.B -(A0),D0");
    assert_eq!(text(0x400, &[0x1030, 0x1004]), "MOVE.B $4(A0,D1.w),D0");
    assert_eq!(text(0x400, &[0x1038, 0x0100]), "MOVE.B $00000100.w,D0");
    // The short form is sign-extended, so a negative one addresses the top
    // of the map rather than the bottom.
    assert_eq!(text(0x400, &[0x1038, 0xff00]), "MOVE.B $ffffff00.w,D0");
    assert_eq!(text(0x400, &[0x103a, 0x0010]), "MOVE.B $10(PC),D0");
    assert_eq!(text(0x400, &[0x103b, 0x8002]), "MOVE.B $2(PC,A0.w),D0");
    assert_eq!(text(0x400, &[0x103c, 0x0042]), "MOVE.B #$42,D0");
}

#[test]
fn branches_show_their_target() {
    // BRA.S +$10 from $400 lands at $412.
    let d = disassemble(0x400, &[0x6010]);
    assert_eq!(d.branch_target(), Some(0x412));
    assert_eq!(format!("{d}"), "BRA $000412");
    // BNE with a word displacement.
    let d = disassemble(0x400, &[0x6600, 0x0100]);
    assert_eq!(d.branch_target(), Some(0x502));
    assert_eq!(d.len, 4);
    assert_eq!(format!("{d}"), "BNE $000502");
}

#[test]
fn register_lists_collapse_to_ranges() {
    // MOVEM.L D0-D3/A0,-(A7)
    assert_eq!(text(0x400, &[0x48e7, 0xf080]), "MOVEM.L D0-D3/A0,-(A7)");
    // MOVEM.L (A7)+,D0-D3/A0
    assert_eq!(text(0x400, &[0x4cdf, 0x010f]), "MOVEM.L (A7)+,D0-D3/A0");
}

#[test]
fn control_and_privileged() {
    assert_eq!(text(0x400, &[0x4e71]), "NOP");
    assert_eq!(text(0x400, &[0x4e75]), "RTS");
    assert_eq!(text(0x400, &[0x4e4f]), "TRAP #$f");
    assert_eq!(text(0x400, &[0x46fc, 0x2700]), "MOVE #$2700,SR");
    assert_eq!(text(0x400, &[0x4e68]), "MOVE USP,A0");
    assert_eq!(text(0x400, &[0x4e72, 0x2700]), "STOP #$2700");
    assert_eq!(text(0x400, &[0x4e50, 0xfff0]), "LINK A0,#-$10");
    // A word that decodes to nothing is data, and only $4afc is the
    // instruction that asks for the trap on purpose.
    assert_eq!(text(0x400, &[0x4afd]), "DC.W $4afd");
    assert_eq!(text(0x400, &[0xa123]), "LINEA $a123");
    assert_eq!(text(0x400, &[0xf123]), "LINEF $f123");
    assert_eq!(text(0x400, &[0x4afc]), "ILLEGAL");
}

#[test]
fn conditionals_carry_their_suffix() {
    assert_eq!(text(0x400, &[0x57c0]), "SEQ D0");
    assert_eq!(text(0x400, &[0x51c8, 0xfffc]), "DBF D0,$0003fe");
    assert_eq!(text(0x400, &[0xe148]), "LSL.W #$8,D0");
}

#[test]
fn a_static_bit_number_is_one_word_whatever_the_operand_size() {
    // The operand size is long when the destination is a data register,
    // but the bit number is a byte in one extension word either way — so
    // both of these are four bytes long, not six and four.
    let d = disassemble(0x400, &[0x0800, 0x0005]);
    assert_eq!(format!("{d}"), "BTST #$5,D0");
    assert_eq!(d.len, 4);
    let d = disassemble(0x400, &[0x08d0, 0x0005]);
    assert_eq!(format!("{d}"), "BSET #$5,(A0)");
    assert_eq!(d.len, 4);
}

#[test]
fn a_truncated_read_is_reported_not_panicked() {
    let d = disassemble(0x400, &[0x3628]);
    assert!(d.truncated);
    assert_eq!(d.len, 4);
    let d = disassemble(0x400, &[]);
    assert!(d.truncated);
}

#[test]
fn a_run_stops_at_a_hole() {
    let words = [0x4e71u16, 0x4e71];
    let run = disassemble_run(0x400, 8, |addr| {
        let index = (addr - 0x400) / 2;
        words.get(index as usize).copied()
    });
    assert_eq!(run.len(), 2);
    assert_eq!(run[1].pc, 0x402);
}
