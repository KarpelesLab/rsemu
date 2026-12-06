use super::*;
use alloc::vec::Vec;

#[test]
fn the_index_covers_every_row() {
    // Every row must be reachable through its opcode bucket, or an
    // instruction silently stops decoding.
    for (i, insn) in TABLE.iter().enumerate() {
        let (first, last) = INDEX[(insn.bits & 0x7f) as usize];
        assert!(
            (first as usize..last as usize).contains(&i),
            "{} is outside its bucket",
            insn.op.mnemonic()
        );
    }
}

#[test]
fn every_row_fixes_its_opcode() {
    for insn in TABLE {
        assert_eq!(
            insn.mask & 0x7f,
            0x7f,
            "{} does not fix its opcode field",
            insn.op.mnemonic()
        );
        assert_eq!(
            insn.bits & !insn.mask,
            0,
            "{} has match bits outside its mask",
            insn.op.mnemonic()
        );
    }
}

#[test]
fn no_two_rows_are_ambiguous_at_the_same_width() {
    // Two rows may share bits only if the first one listed is strictly
    // more specific — that is the ordering `decode` relies on.
    for (i, a) in TABLE.iter().enumerate() {
        for b in &TABLE[i + 1..] {
            let common = a.mask & b.mask;
            if a.bits & common != b.bits & common {
                continue;
            }
            let overlap_width = matches!((a.width, b.width), (Width::Any, _) | (_, Width::Any))
                || a.width == b.width;
            assert!(
                !overlap_width || a.mask & !b.mask != 0,
                "{} and {} are ambiguous",
                a.op.mnemonic(),
                b.op.mnemonic()
            );
        }
    }
}

#[test]
fn mnemonics_are_unique() {
    // At one width: `rev8` and `zext.h` are each one mnemonic with a
    // different encoding on RV32 and on RV64, which is two rows.
    for xlen in [Xlen::Rv32, Xlen::Rv64] {
        let mut seen: Vec<&str> = TABLE
            .iter()
            .filter(|i| i.width.allows(xlen))
            .map(|i| i.op.mnemonic())
            .collect();
        seen.sort_unstable();
        let before = seen.len();
        seen.dedup();
        assert_eq!(before, seen.len(), "a mnemonic is used twice on {xlen}");
    }
}

#[test]
fn decodes_the_canonical_encodings() {
    // Hand-assembled from the Volume I format figures.
    let add = 0x00c5_8533; // add a0, a1, a2
    let insn = decode(add, Xlen::Rv64).unwrap();
    assert_eq!(insn.op, Op::Add);
    assert_eq!(rd(add), 10);
    assert_eq!(rs1(add), 11);
    assert_eq!(rs2(add), 12);

    let addi = 0xffb5_0513; // addi a0, a0, -5
    assert_eq!(decode(addi, Xlen::Rv64).unwrap().op, Op::Addi);
    assert_eq!(imm_i(addi), -5);

    let lw = 0x0080_a503; // lw a0, 8(ra)
    assert_eq!(decode(lw, Xlen::Rv64).unwrap().op, Op::Lw);
    assert_eq!(imm_i(lw), 8);

    let sw = 0x00b1_2423; // sw a1, 8(sp)
    assert_eq!(decode(sw, Xlen::Rv64).unwrap().op, Op::Sw);
    assert_eq!(imm_s(sw), 8);

    assert_eq!(decode(0x0000_0073, Xlen::Rv64).unwrap().op, Op::Ecall);
    assert_eq!(decode(0x0010_0073, Xlen::Rv64).unwrap().op, Op::Ebreak);
    assert_eq!(decode(0x3020_0073, Xlen::Rv64).unwrap().op, Op::Mret);
    assert_eq!(decode(0x1020_0073, Xlen::Rv64).unwrap().op, Op::Sret);
    assert_eq!(decode(0x1050_0073, Xlen::Rv64).unwrap().op, Op::Wfi);
    assert_eq!(decode(0x1200_0073, Xlen::Rv64).unwrap().op, Op::SfenceVma);
    // A CSR access and a SYSTEM instruction share an opcode.
    assert_eq!(decode(0x3400_2573, Xlen::Rv64).unwrap().op, Op::Csrrs);
    assert_eq!(csr(0x3400_2573), 0x340);
}

#[test]
fn the_word_instructions_are_rv64_only() {
    assert_eq!(decode(0x0000_001b, Xlen::Rv64).unwrap().op, Op::Addiw);
    assert!(decode(0x0000_001b, Xlen::Rv32).is_none());
    assert_eq!(decode(0x0000_3003, Xlen::Rv64).unwrap().op, Op::Ld);
    assert!(decode(0x0000_3003, Xlen::Rv32).is_none());
}

#[test]
fn branch_and_jump_immediates_are_signed_and_even() {
    // beq a0, a1, -4  => the offset scramble must round-trip.
    let word = make_b(0x63, 0, 10, 11, -4);
    assert_eq!(decode(word, Xlen::Rv64).unwrap().op, Op::Beq);
    assert_eq!(imm_b(word), -4);
    for offset in [-4096, -2, 0, 2, 4094] {
        assert_eq!(imm_b(make_b(0x63, 0, 1, 2, offset)), offset);
    }
    for offset in [-1_048_576, -2, 0, 2, 1_048_574] {
        assert_eq!(imm_j(make_j(0x6f, 1, offset)), offset);
    }
}

#[test]
fn compressed_expansions_match_their_base_instructions() {
    // c.addi a0, 1  ->  addi a0, a0, 1
    let word = expand(0x0505, Xlen::Rv64).unwrap();
    assert_eq!(decode(word, Xlen::Rv64).unwrap().op, Op::Addi);
    assert_eq!(rd(word), 10);
    assert_eq!(rs1(word), 10);
    assert_eq!(imm_i(word), 1);

    // c.nop
    assert_eq!(expand(0x0001, Xlen::Rv64).unwrap(), 0x0000_0013);
    // c.ebreak
    assert_eq!(expand(0x9002, Xlen::Rv64).unwrap(), 0x0010_0073);
    // c.jr ra  ->  jalr x0, 0(ra)
    let word = expand(0x8082, Xlen::Rv64).unwrap();
    assert_eq!(decode(word, Xlen::Rv64).unwrap().op, Op::Jalr);
    assert_eq!(rd(word), 0);
    assert_eq!(rs1(word), 1);
    // c.mv a0, a1  ->  add a0, x0, a1
    let word = expand(0x852e, Xlen::Rv64).unwrap();
    assert_eq!(rd(word), 10);
    assert_eq!(rs1(word), 0);
    assert_eq!(rs2(word), 11);
}

#[test]
fn compressed_shifts_expand_to_the_right_funct6() {
    // c.srai a1, 7 — the encoding that catches a funct6/funct7 mix-up,
    // because c.srli with the same shamt is a valid instruction too.
    let word = expand(0x859d, Xlen::Rv64).unwrap();
    assert_eq!(decode(word, Xlen::Rv64).unwrap().op, Op::Srai);
    assert_eq!(rd(word), 11);
    assert_eq!(rs1(word), 11);
    assert_eq!(shamt(word), 7);
    // c.srli a1, 7
    let word = expand(0x819d, Xlen::Rv64).unwrap();
    assert_eq!(decode(word, Xlen::Rv64).unwrap().op, Op::Srli);
    assert_eq!(shamt(word), 7);
    // A shift of 32 or more sets shamt[5], which lives inside funct7.
    let word = expand(0x9081, Xlen::Rv64).unwrap();
    assert_eq!(decode(word, Xlen::Rv64).unwrap().op, Op::Srli);
    assert_eq!(shamt(word), 32);
}

#[test]
fn reserved_compressed_encodings_are_rejected() {
    assert!(expand(0x0000, Xlen::Rv64).is_none(), "the zero halfword");
    assert!(expand(0x8002, Xlen::Rv64).is_none(), "c.jr x0");
    // c.addi4spn with a zero immediate.
    assert!(expand(0x0008, Xlen::Rv64).is_none());
    // c.lui with a zero immediate: rd = a0, imm = 0.
    assert!(expand(0x6501 & !0x107c, Xlen::Rv64).is_none());
}

#[test]
fn the_stack_pointer_forms_scale_their_offsets() {
    // c.addi4spn a0, sp, 8  (nzuimm[3] is bit 5 of the encoding)
    let word = expand(0x0028, Xlen::Rv64).unwrap();
    assert_eq!(rd(word), 10);
    assert_eq!(rs1(word), 2);
    assert_eq!(imm_i(word), 8);
    // The same field one bit over is nzuimm[2] = 4.
    assert_eq!(imm_i(expand(0x0048, Xlen::Rv64).unwrap()), 4);
    // c.addi16sp 16
    let word = expand(0x6141, Xlen::Rv64).unwrap();
    assert_eq!(rd(word), 2);
    assert_eq!(rs1(word), 2);
    assert_eq!(imm_i(word), 16);
}

#[test]
fn quadrant_zero_and_two_disagree_by_width() {
    // 0x6000-family: c.flw on RV32, c.ld on RV64.
    assert_eq!(decode_compressed(0x6108, Xlen::Rv32).unwrap().op, COp::CFlw);
    assert_eq!(decode_compressed(0x6108, Xlen::Rv64).unwrap().op, COp::CLd);
}

#[test]
fn thirty_two_bit_encodings_are_recognised_by_their_low_bits() {
    assert!(is_32bit(0x0033));
    assert!(!is_32bit(0x0001));
    assert!(!is_32bit(0x4000));
}

/// The same row, compared by identity rather than by value.
fn same(a: Option<&'static Insn>, b: Option<&'static Insn>) -> bool {
    match (a, b) {
        (None, None) => true,
        (Some(a), Some(b)) => core::ptr::eq(a, b),
        _ => false,
    }
}

#[test]
fn the_memo_expands_every_halfword_as_the_table_does() {
    // All 65 536 of them, on both widths, in one memo — sixty-four times
    // its size, so every slot is evicted over and over — and each asked
    // twice, so both the fill and the hit are checked.
    let mut memo = DecodeCache::new();
    for xlen in [Xlen::Rv64, Xlen::Rv32, Xlen::Rv64] {
        for half in 0..=u16::MAX {
            assert_eq!(memo.expand(half, xlen), expand(half, xlen), "{half:#06x}");
            assert_eq!(memo.expand(half, xlen), expand(half, xlen), "{half:#06x}");
        }
    }
}

#[test]
fn the_memo_decodes_words_as_the_table_does() {
    // Every row's own encoding with its free bits walked, every expansion
    // of a compressed instruction, and a run of words that are nothing —
    // interleaved with halfwords, which share the slots.
    let mut memo = DecodeCache::new();
    let mut words: Vec<u32> = Vec::new();
    for insn in TABLE {
        for free in [0u32, 0x5555_5555, 0xaaaa_aaaa, u32::MAX, 0x0123_4567] {
            words.push(insn.bits | (free & !insn.mask));
        }
    }
    for half in (0..=u16::MAX).step_by(7) {
        if let Some(word) = expand(half, Xlen::Rv64) {
            words.push(word);
        }
    }
    for n in 0..4096u32 {
        words.push(n.wrapping_mul(0x9e37_79b9) | 3);
    }
    for xlen in [Xlen::Rv64, Xlen::Rv32] {
        for (n, word) in words.iter().copied().enumerate() {
            assert!(
                same(memo.decode(word, xlen), decode(word, xlen)),
                "{word:#010x} on {xlen:?}"
            );
            let half = (n as u16).wrapping_mul(0x9e37);
            assert_eq!(memo.expand(half, xlen), expand(half, xlen));
            assert!(
                same(memo.decode(word, xlen), decode(word, xlen)),
                "{word:#010x} on {xlen:?}, asked again"
            );
        }
    }
}
