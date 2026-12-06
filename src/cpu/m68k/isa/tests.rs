use super::*;

#[test]
fn every_pattern_constrains_the_top_nibble() {
    // The nibble index is what makes decode a short scan; a pattern that
    // left bits 15-12 free would be invisible to it.
    for pattern in TABLE {
        assert_eq!(
            pattern.mask & 0xf000,
            0xf000,
            "pattern {:04x}/{:04x} leaves the top nibble free",
            pattern.mask,
            pattern.value
        );
    }
}

#[test]
fn patterns_are_grouped_by_nibble() {
    // NIBBLE assumes each nibble's rows are contiguous; if they are not,
    // decode silently stops looking part way through.
    let mut seen = [false; 16];
    let mut previous = usize::MAX;
    for pattern in TABLE {
        let n = (pattern.value >> 12) as usize;
        if n != previous {
            assert!(!seen[n], "nibble {n:x} is split into two runs");
            seen[n] = true;
            previous = n;
        }
    }
}

#[test]
fn nibble_spans_cover_the_table() {
    let total: usize = NIBBLE.iter().map(|(a, b)| (b - a) as usize).sum();
    assert_eq!(total, TABLE.len());
}

#[test]
fn known_encodings_decode() {
    assert_eq!(decode(0x4e71).op, Op::Nop);
    assert_eq!(decode(0x4e75).op, Op::Rts);
    assert_eq!(decode(0x4afc).op, Op::Illegal);
    assert_eq!(decode(0x7042).op, Op::Moveq);
    assert_eq!(decode(0x3040).op, Op::Movea);
    assert_eq!(decode(0x3000).op, Op::Move);
    assert_eq!(decode(0x4e40).op, Op::Trap);
    assert_eq!(decode(0xd041).op, Op::Add);
    assert_eq!(decode(0xd0c1).op, Op::Adda);
    assert_eq!(decode(0xd101).op, Op::Addx);
    assert_eq!(decode(0xe000).op, Op::Asr);
    assert_eq!(decode(0xe0d0).op, Op::Asr);
    assert_eq!(decode(0xa000).op, Op::LineA);
    assert_eq!(decode(0xf000).op, Op::LineF);
    assert_eq!(decode(0x0108).op, Op::Movep);
    assert_eq!(decode(0x0100).op, Op::Btst);
    assert_eq!(decode(0x48c0).op, Op::Ext);
    assert_eq!(decode(0x48d0).op, Op::Movem);
    assert_eq!(decode(0x4840).op, Op::Swap);
    assert_eq!(decode(0x4850).op, Op::Pea);
}

#[test]
fn illegal_encodings_are_rejected() {
    // Bits 7-6 = 11 is not a size.
    assert_eq!(decode(0x00c0).op, Op::Illegal);
    // MOVE.B has no address-register source or destination.
    assert_eq!(decode(0x1008).op, Op::Illegal);
    assert_eq!(decode(0x1040).op, Op::Illegal);
    // Mode 7, register 5 names nothing.
    assert_eq!(decode(0x303d).op, Op::Illegal);
    // ADDQ.B to An does not exist.
    assert_eq!(decode(0x5008).op, Op::Illegal);
    // TST does not reach an address register on a 68000.
    assert_eq!(decode(0x4a48).op, Op::Illegal);
}

#[test]
fn privileged_encodings_are_marked() {
    for opcode in [0x027c, 0x46c0, 0x4e70, 0x4e72, 0x4e73, 0x4e60, 0x4e68] {
        assert!(
            decode(opcode).privileged,
            "{opcode:04x} should be privileged"
        );
    }
    assert!(!decode(0x023c).privileged, "ANDI to CCR is not privileged");
}

#[test]
fn the_opcode_map_has_the_shape_the_manual_gives_it() {
    // A tripwire on the whole table: a pattern that starts shadowing
    // another, or a legality rule that stops rejecting something, moves
    // these counts. The numbers themselves are only meaningful as a
    // baseline — what matters is that they do not drift silently, and
    // the 68000's in particular is the number it was before the table
    // learned about any other processor.
    let mut reached: alloc::vec::Vec<Op> = alloc::vec::Vec::new();
    for (model, expected, f_line) in [
        (Model::M68000, 45_815usize, 0x1000usize),
        (Model::M68010, 46_002, 0x1000),
        (Model::M68020, 47_419, 0x1000),
        // The 68030 is the 68020 less `CALLM` and `RTM`, which it does
        // not implement — sixteen `RTM` encodings and twenty-eight legal
        // `CALLM` ones (MC68030UM §12.1.3) — plus the sixty-one F-line
        // words on coprocessor id 0 its memory management unit answers.
        // Sixty-four encodings share that opcode and none of them is
        // line F any more; the three whose effective-address field names
        // no mode at all are illegal, and the rest are sorted out by
        // their command word.
        (Model::M68030, 47_436, 0x1000 - 64),
        (Model::M68EC030, 47_436, 0x1000 - 64),
        // The 68040 drops `CALLM` and `RTM` as the 68030 did, and drops
        // the 68030's memory management encodings with the coprocessor
        // interface they travel over — so all sixty-four of those are
        // line F again. It adds `CINV` and `CPUSH` over `$F400`-`$F4FF`,
        // of which the sixty-four with scope `00` are an illegal
        // instruction rather than an operation, and `MOVE16` over the
        // forty encodings of `$F600`-`$F61F` and `$F620`-`$F627`.
        // It also adds its own `PFLUSH` — thirty-two encodings — and
        // `PTEST`, sixteen more, which the MC68EC040 does not have.
        (Model::M68040, 47_655, 0x1000 - 344),
        (Model::M68LC040, 47_655, 0x1000 - 344),
        (Model::M68EC040, 47_639, 0x1000 - 328),
    ] {
        let mut legal = 0usize;
        let mut line_a = 0usize;
        let mut line_f = 0usize;
        for opcode in 0..=u16::MAX {
            match decode_for(model, opcode).op {
                Op::Illegal => {}
                Op::LineA => line_a += 1,
                Op::LineF => line_f += 1,
                other => {
                    legal += 1;
                    if !reached.contains(&other) {
                        reached.push(other);
                    }
                }
            }
        }
        assert_eq!(line_a, 0x1000, "{model}: the whole $A line traps");
        assert_eq!(line_f, f_line, "{model}: the $F line");
        assert_eq!(legal, expected, "{model}");
    }
    // The coprocessor's rows exist only with one attached, so the sweep
    // that proves every operation reachable has to run both ways.
    for model in [Model::M68020, Model::M68030, Model::M68040] {
        for opcode in 0..=u16::MAX {
            let op = decode_with(model, Copro::FPU, opcode).op;
            if !matches!(op, Op::Illegal | Op::LineA | Op::LineF) && !reached.contains(&op) {
                reached.push(op);
            }
        }
    }
    // Every operation in the table is reachable from some encoding on
    // some processor.
    for op in Op::ALL {
        // The three that decode to something other than an operation with
        // operands are counted above rather than collected here.
        if matches!(op, Op::Illegal | Op::LineA | Op::LineF) {
            continue;
        }
        assert!(
            reached.contains(op),
            "{op:?} is in the table but no encoding reaches it"
        );
    }
}

#[test]
fn the_memo_is_decode_with() {
    // Every opcode word of every processor, with and without a
    // coprocessor: once to fill the memo and once to be answered from it.
    // In descending order the second time, so an entry that had been
    // written to its neighbour's slot would be read back as the wrong row.
    for model in Model::ALL {
        for copro in [Copro::NONE, Copro::FPU] {
            let mut memo = DecodeMemo::new(model, copro);
            assert!(memo.rows.is_empty(), "nothing is allocated until used");
            for opcode in 0..=u16::MAX {
                assert_eq!(
                    memo.decode(opcode),
                    decode_with(model, copro, opcode),
                    "{model} {opcode:04x} on the miss"
                );
            }
            assert!(
                memo.rows.iter().all(|code| *code != DecodeMemo::UNKNOWN),
                "{model}: every word was remembered"
            );
            for opcode in (0..=u16::MAX).rev() {
                assert_eq!(
                    memo.decode(opcode),
                    decode_with(model, copro, opcode),
                    "{model} {opcode:04x} on the hit"
                );
            }
        }
    }
}

#[test]
fn a_memo_answers_for_its_own_processor_only() {
    // $49C0 is EXTB.L on a 68020 and illegal on a 68000; a memo that
    // forgot which processor it was built for would give one of them the
    // other's row.
    let mut old = DecodeMemo::new(Model::M68000, Copro::NONE);
    let mut new = DecodeMemo::new(Model::M68020, Copro::NONE);
    for _ in 0..2 {
        assert_eq!(old.decode(0x49c0).op, Op::Illegal);
        assert_eq!(new.decode(0x49c0).op, Op::Extb);
    }
    // And $F200 is the line-F exception until a coprocessor answers it.
    let mut bare = DecodeMemo::new(Model::M68020, Copro::NONE);
    let mut fitted = DecodeMemo::new(Model::M68020, Copro::FPU);
    for _ in 0..2 {
        assert_eq!(bare.decode(0xf200).op, Op::LineF);
        assert_eq!(fitted.decode(0xf200).op, Op::Fpgen);
    }
}

#[test]
fn rebinding_a_memo_to_another_processor_forgets_it() {
    let mut memo = DecodeMemo::new(Model::M68000, Copro::NONE);
    assert_eq!(memo.decode(0x49c0).op, Op::Illegal);
    assert_eq!(memo.decode(0xf200).op, Op::LineF);
    // The same processor: nothing is thrown away.
    memo.bind(Model::M68000, Copro::NONE);
    assert_eq!(memo.rows.len(), 1 << 16);
    // Another one: the remembered rows were the 68000's.
    memo.bind(Model::M68020, Copro::NONE);
    assert!(memo.rows.is_empty());
    assert_eq!(memo.decode(0x49c0).op, Op::Extb);
    assert_eq!(memo.decode(0xf200).op, Op::LineF);
    // And a coprocessor is part of which processor it is.
    memo.bind(Model::M68020, Copro::FPU);
    assert!(memo.rows.is_empty());
    assert_eq!(memo.decode(0xf200).op, Op::Fpgen);
}

#[test]
fn a_coprocessor_only_adds_to_the_f_line() {
    // Without one the F line is the line-F exception, with the two
    // privileged rows cpSAVE and cpRESTORE occupy; with one, coprocessor
    // id 1's encodings become instructions and nothing else moves.
    for model in [Model::M68020, Model::M68030, Model::M68040] {
        let mut gained = 0usize;
        for opcode in 0..=u16::MAX {
            let without = decode_with(model, Copro::NONE, opcode);
            let with = decode_with(model, Copro::FPU, opcode);
            if without == with {
                continue;
            }
            gained += 1;
            assert_eq!(
                without.op,
                Op::LineF,
                "{opcode:04x} was not line F without a coprocessor"
            );
            assert_eq!(opcode >> 9, 0b111_1001, "{opcode:04x} is not on id 1");
            // A row that matched and then rejected its operand is
            // illegal rather than line F, which is the same thing a
            // reserved effective-address field does anywhere else.
            assert!(
                with.fpu || with.op == Op::Illegal,
                "{opcode:04x} is not marked as needing one"
            );
        }
        // The general class, FScc and its three neighbours, FBcc's two
        // sizes, FSAVE and FRESTORE — 64 + 64 + 128 + 64 + 64, less the
        // encodings whose effective address names no mode or that the
        // row's mode set rejects.
        assert!(gained > 300, "{model}: only {gained} encodings gained");
    }
}

#[test]
fn the_68ec020_decodes_exactly_as_the_68020_does() {
    for opcode in 0..=u16::MAX {
        assert_eq!(
            decode_for(Model::M68020, opcode),
            decode_for(Model::M68EC020, opcode),
            "{opcode:04x}"
        );
    }
}

#[test]
fn the_68030_is_the_68020_without_callm_and_rtm() {
    // MC68030UM §12.1.3: "the MC68030 does not support the CALLM and RTM
    // instructions of the MC68020. If code is executed on the MC68030
    // using either ... an unimplemented instruction exception is taken."
    // Everything else in the map is identical — the MMU instructions live
    // in the F line, which the 68020 leaves to a coprocessor.
    for opcode in 0..=u16::MAX {
        let twenty = decode_for(Model::M68020, opcode);
        let thirty = decode_for(Model::M68030, opcode);
        if matches!(twenty.op, Op::Callm | Op::Rtm) {
            assert_eq!(thirty.op, Op::Illegal, "{opcode:04x}");
            continue;
        }
        if opcode & 0xffc0 == 0xf000 {
            // The one thing the 68030 adds: coprocessor id 0's general
            // instruction class, which the 68020 leaves to an MC68851 it
            // has no way of knowing is there. The three encodings whose
            // effective-address field names no mode are illegal rather
            // than line F, because the row matched and its operand did
            // not.
            assert_eq!(twenty.op, Op::LineF, "{opcode:04x}");
            assert!(
                matches!(thirty.op, Op::Pgen | Op::Illegal),
                "{opcode:04x} is {:?}",
                thirty.op
            );
            continue;
        }
        assert_eq!(twenty, thirty, "{opcode:04x}");
    }
}

#[test]
fn the_68ec030_decodes_exactly_as_the_68030_does_outside_the_mmu() {
    // The two parts share an instruction set; what the MC68EC030 lacks is
    // the paged MMU itself, which shows up in the command word of an
    // F-line instruction rather than in the opcode map (MC68EC030UM §9.4).
    for opcode in 0..=u16::MAX {
        assert_eq!(
            decode_for(Model::M68030, opcode),
            decode_for(Model::M68EC030, opcode),
            "{opcode:04x}"
        );
    }
}

#[test]
fn a_later_processor_only_ever_adds_to_the_opcode_map() {
    // The 68010 and 68020 are upward compatible (MC68000UM §1.1): every
    // encoding that means something on an earlier part means the same
    // operation on a later one. The exceptions are the ones the manuals
    // list — MOVE from SR becoming privileged, and the 68020 giving a
    // meaning to a Bcc displacement of $ff that the 68000 read as -1.
    for opcode in 0..=u16::MAX {
        let old = decode_for(Model::M68000, opcode);
        let ten = decode_for(Model::M68010, opcode);
        let twenty = decode_for(Model::M68020, opcode);
        if old.op != Op::Illegal {
            assert_eq!(old.op, ten.op, "{opcode:04x} changed on the 68010");
            if old.op != Op::MoveFromSr {
                assert_eq!(old.privileged, ten.privileged, "{opcode:04x}");
            }
        }
        if ten.op != Op::Illegal {
            assert_eq!(ten.op, twenty.op, "{opcode:04x} changed on the 68020");
            if ten.src != Arg::Disp8 || opcode & 0xff != 0xff {
                assert_eq!(ten.src, twenty.src, "{opcode:04x}");
                assert_eq!(ten.dst, twenty.dst, "{opcode:04x}");
            }
        }
    }
    assert!(decode_for(Model::M68010, 0x40c0).privileged);
    assert!(!decode_for(Model::M68000, 0x40c0).privileged);
}

#[test]
fn the_new_encodings_decode_where_the_manual_puts_them() {
    let m20 = |op| decode_for(Model::M68020, op).op;
    let m10 = |op| decode_for(Model::M68010, op).op;
    assert_eq!(m10(0x4e7a), Op::Movec);
    assert_eq!(m10(0x4e7b), Op::Movec);
    assert_eq!(m10(0x0e50), Op::Moves);
    assert_eq!(m10(0x4e74), Op::Rtd);
    assert_eq!(m10(0x42c0), Op::MoveFromCcr);
    assert_eq!(m10(0x4848), Op::Bkpt);
    assert_eq!(m10(0x4c00), Op::Illegal, "no MULS.L on a 68010");
    assert_eq!(m20(0x4c00), Op::Mull);
    assert_eq!(m20(0x4c40), Op::Divl);
    assert_eq!(m20(0xe8c0), Op::Bftst);
    assert_eq!(m20(0xe9d0), Op::Bfextu);
    assert_eq!(m20(0xedc0), Op::Bfffo);
    assert_eq!(m20(0xefd0), Op::Bfins);
    assert_eq!(m20(0x0ad0), Op::Cas);
    assert_eq!(m20(0x0cfc), Op::Cas2);
    assert_eq!(m20(0x00d0), Op::Cmp2);
    assert_eq!(m20(0x04d0), Op::Cmp2);
    assert_eq!(m20(0x06c3), Op::Rtm);
    assert_eq!(m20(0x06d0), Op::Callm);
    assert_eq!(m20(0x8141), Op::Pack);
    assert_eq!(m20(0x8189), Op::Unpk);
    assert_eq!(m20(0x49c0), Op::Extb);
    assert_eq!(m20(0x4808), Op::Link);
    assert_eq!(m20(0x51fa), Op::Trapcc);
    assert_eq!(m20(0x60ff), Op::Bra);
    assert_eq!(m20(0x66ff), Op::Bcc);
    assert_eq!(m20(0x4100), Op::Chk);
    assert_eq!(m20(0x4a48), Op::Tst, "TST.W An");
    assert_eq!(m20(0x4a3c), Op::Tst, "TST.B #imm");
    assert_eq!(m20(0x0c3a), Op::Cmpi, "CMPI.B #,(d16,PC)");
    assert_eq!(decode(0x0c3a).op, Op::Illegal);
    // cpSAVE and cpRESTORE are line F with a privilege check first.
    assert!(decode_for(Model::M68020, 0xf310).privileged);
    assert!(!decode_for(Model::M68020, 0xf210).privileged);
    assert!(!decode(0xf310).privileged);
    // The 68000 still sees none of it.
    for opcode in [
        0x4e7a, 0x0e50, 0x4e74, 0x42c0, 0x4848, 0x4c00, 0xe8c0, 0x0ad0,
    ] {
        assert_eq!(decode(opcode).op, Op::Illegal, "{opcode:04x}");
    }
    // A reserved full-format word is not an addressing mode.
    assert_eq!(FullExt::decode(0x0100), None, "BD SIZE 00 is reserved");
    assert_eq!(FullExt::decode(0x0114), None, "I/IS 100 is reserved");
    assert_eq!(
        FullExt::decode(0x0154),
        None,
        "IS=1 with I/IS 1xx is reserved"
    );
    assert_eq!(index_ext_words(Model::M68000, 0x0134), Some(1));
    assert_eq!(index_ext_words(Model::M68020, 0x0133), Some(1 + 2 + 2));
    assert_eq!(index_ext_words(Model::M68020, 0x0126), Some(1 + 1 + 1));
}
#[test]
fn decode_never_panics() {
    for opcode in 0..=u16::MAX {
        let insn = decode(opcode);
        // A decoded row must resolve a size, or it should have been
        // rejected as illegal.
        if insn.op != Op::Illegal {
            assert!(insn.size.resolve(opcode).is_some(), "{opcode:04x}");
        }
    }
}
