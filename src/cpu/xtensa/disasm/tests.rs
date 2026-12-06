use super::*;

#[test]
fn a_listing_reads_like_the_manuals_syntax() {
    let cases: &[(u32, u32, &str)] = &[
        (0x004136, 0x4000_0000, "entry a1, 32"),
        (0x00f01d, 0x4000_0000, "retw.n"),
        (0x203220, 0x4000_0000, "or a3, a2, a2"),
        (0x2aa022, 0x4000_0000, "movi a2, 42"),
        (0x0c0c, 0, "movi.n a12, 0"),
        (0x13e620, 0, "wsr.ps a2"),
        (0x03e620, 0, "rsr.ps a2"),
        (0x0020f0, 0, "nop"),
    ];
    for &(word, pc, text) in cases {
        assert_eq!(disassemble(word, pc), text, "{word:06x}");
    }
}

#[test]
fn every_row_disassembles_to_its_own_mnemonic() {
    for insn in isa::TABLE {
        let text = disassemble(insn.bits, 0);
        let want = insn.op.mnemonic().replace('*', "ll");
        assert!(
            text == want
                || text.starts_with(&format!("{want} "))
                || text.starts_with(&format!("{want}.")),
            "{} printed as {text}",
            insn.op.mnemonic()
        );
    }
}

#[test]
fn targets_are_resolved_to_absolute_addresses() {
    // `j` with offset -4 at 0x100: 0x100 + 4 - 4 = 0x100 (a spin).
    let j = (0x3ffffc << 6) | 0x06;
    assert_eq!(disassemble(j, 0x100), "j 0x00000100");
    // `beqz a2, .+8`: imm12 = 4 → pc + 4 + 4.
    let beqz = (4 << 12) | (2 << 8) | 0x16;
    assert_eq!(disassemble(beqz, 0x200), "beqz a2, 0x00000208");
}
