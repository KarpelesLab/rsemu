use super::*;

#[test]
fn every_row_is_reachable_through_the_index() {
    for insn in TABLE {
        let found = decode(insn.bits).expect("its own encoding must decode");
        assert_eq!(
            found.op,
            insn.op,
            "{} decoded as {}",
            insn.op.mnemonic(),
            found.op.mnemonic()
        );
    }
}

#[test]
fn an_overlapping_row_is_always_the_more_specific_one_and_comes_first() {
    for (i, a) in TABLE.iter().enumerate() {
        for b in &TABLE[i + 1..] {
            let common = a.mask & b.mask;
            if a.bits & common != b.bits & common {
                continue;
            }
            assert!(
                a.mask & b.mask == b.mask && a.mask != b.mask,
                "{} and {} overlap without the first being more specific",
                a.op.mnemonic(),
                b.op.mnemonic()
            );
        }
    }
}

#[test]
fn the_rows_of_one_op0_are_contiguous() {
    // `INDEX` scans `first..last`; a row of this `op0` outside that run
    // would be unreachable.
    for op0 in 0..16u32 {
        let (first, last) = INDEX[op0 as usize];
        for (i, insn) in TABLE.iter().enumerate() {
            if insn.bits & 0xf == op0 {
                assert!(
                    (first as usize..last as usize).contains(&i),
                    "{} sits outside its op0 bucket",
                    insn.op.mnemonic()
                );
            }
        }
    }
}

#[test]
fn a_rows_length_agrees_with_its_op0() {
    for insn in TABLE {
        assert_eq!(
            length_with(insn.bits as u8, true, insn.req == Req::Pie),
            insn.len,
            "{}",
            insn.op.mnemonic()
        );
    }
}

#[test]
fn masks_and_bits_agree_and_fit_the_length() {
    for insn in TABLE {
        assert_eq!(insn.bits & !insn.mask, 0, "{}", insn.op.mnemonic());
        let width = u32::from(insn.len) * 8;
        assert_eq!(
            insn.mask.checked_shr(width).unwrap_or(0),
            0,
            "{}",
            insn.op.mnemonic()
        );
    }
}

#[test]
fn known_encodings_from_the_manual_decode_to_what_the_manual_says() {
    // Words assembled by hand from the instruction-word figures in
    // chapter 6, independently of the table: if a row's mask or match is
    // mistyped, this is where it shows.
    let cases: &[(u32, Op)] = &[
        (0x000080, Op::Ret),   // RET: op2=0 op1=0 r=0 s=0 m=2 n=0
        (0x000090, Op::Retw),  // RETW
        (0x0020f0, Op::Nop),   // NOP
        (0x0020c0, Op::Memw),  // MEMW
        (0x002000, Op::Isync), // ISYNC
        (0x003000, Op::Rfe),   // RFE
        (0x004136, Op::Entry), // ENTRY a1, 32
        (0xf00d, Op::RetN),    // RET.N
        (0xf01d, Op::RetwN),   // RETW.N
        (0xf03d, Op::NopN),    // NOP.N
        (0x0c0c, Op::MoviN),   // MOVI.N a12, 0
        (0x2d0a, Op::AddN),    // ADD.N a2, a13, a0
        (0x0228, Op::L32iN),   // L32I.N a2, a2, 0
    ];
    for &(word, op) in cases {
        let insn = decode(word).unwrap_or_else(|| panic!("{word:06x} did not decode"));
        assert_eq!(insn.op, op, "{word:06x}");
    }
    // `OR a3, a2, a2` is how the assembler spells `MOV a3, a2`.
    let or = decode(0x203220).expect("or");
    assert_eq!(or.op, Op::Or);
}
