use super::*;
use crate::ir::verify;
use alloc::vec;

/// A source over a slice of words loaded at [`BASE`].
struct Words<'a>(&'a [u16]);

impl InsnSource for Words<'_> {
    fn word(&mut self, addr: u32) -> Option<u16> {
        let off = addr.checked_sub(BASE)? / 2;
        self.0.get(off as usize).copied()
    }
}

/// Where these tests lift from: inside a [`WINDOW`], so a block that ends
/// at the window bound does so because a test asked it to.
const BASE: u32 = 0x1000;

fn lift_at(words: &[u16], max: usize) -> Lifted {
    let mut src = Words(words);
    lift(Model::M68000, BASE, &mut src, max).expect("a 68000 lifts")
}

fn lifted(words: &[u16]) -> Lifted {
    lift_at(words, MAX_INSNS)
}

/// The opcode mnemonics of a block, in order.
fn ops(block: &Block) -> Vec<&'static str> {
    block.insts().iter().map(|i| i.op.name()).collect()
}

/// The sum of a block's [`Opcode::CHARGE`] immediates.
fn static_ticks(block: &Block) -> u64 {
    block
        .insts()
        .iter()
        .filter(|i| i.op == Opcode::CHARGE)
        .map(|i| i.imm.map_or(0, |c| c.bits() as u64))
        .sum()
}

/// How many bus accesses a block makes, by kind.
fn accesses(block: &Block) -> (usize, usize, usize) {
    let mut fetches = 0;
    let mut loads = 0;
    let mut stores = 0;
    for inst in block.insts() {
        match (inst.op, inst.mem.map(|m| m.kind)) {
            (Opcode::LD, Some(AccessKind::Fetch)) => fetches += 1,
            (Opcode::LD, Some(AccessKind::Load)) => loads += 1,
            (Opcode::ST, _) => stores += 1,
            _ => {}
        }
    }
    (fetches, loads, stores)
}

#[test]
fn a_lifted_block_verifies_and_ends_in_a_terminator() {
    // MOVE.L D0,D1 then `MULU.W D1,D0`, which is outside the subset.
    let l = lifted(&[0x2200, 0xc0c1]);
    verify(&l.block).expect("the frontend produces well-formed blocks");
    assert_eq!(l.insns, 1);
    assert_eq!(l.stop, Stop::Unsupported);
    assert_eq!(l.block.insts().last().map(|i| i.op), Some(Opcode::EXIT_TB));
}

#[test]
fn a_block_whose_first_instruction_is_outside_the_subset_is_still_wellformed() {
    // MULU.W D1,D0 — data-dependent cycles, not lifted.
    let l = lifted(&[0xc0c1]);
    assert_eq!(l.insns, 0);
    verify(&l.block).expect("a block that lifts nothing is still a block");
    assert_eq!(l.end_pc, BASE);
}

#[test]
fn an_odd_entry_pc_is_refused_rather_than_lifted() {
    // An odd program counter is an address error on the *fetch*, and the
    // entry word could not have been read at lift time either.
    let mut src = Words(&[0x4e71]);
    let l = lift(Model::M68000, BASE + 1, &mut src, MAX_INSNS).expect("a 68000");
    assert_eq!(l.insns, 0);
    verify(&l.block).expect("well formed");
}

#[test]
fn a_model_the_frontend_does_not_lift_is_refused_outright() {
    for model in [
        Model::M68010,
        Model::M68020,
        Model::M68EC020,
        Model::M68030,
        Model::M68040,
    ] {
        let mut src = Words(&[0x4e71]);
        let err =
            lift(model, BASE, &mut src, MAX_INSNS).expect_err("only a 68000 has an IR frontend");
        assert!(
            alloc::format!("{err}").contains("MC68000 only"),
            "{err} for {model}"
        );
    }
}

#[test]
fn a_block_never_leaves_the_window_it_started_in() {
    // Sixty-four `NOP`s from two words before the window bound: only the
    // first one fits.
    let program = vec![0x4e71; 64];
    let mut src = Words(&program);
    let at = BASE + WINDOW - 2;
    // The source is relative to `BASE`, so shift it: a reader that returns
    // a `NOP` for every address in the window.
    struct Nops;
    impl InsnSource for Nops {
        fn word(&mut self, _addr: u32) -> Option<u16> {
            Some(0x4e71)
        }
    }
    let _ = &mut src;
    let mut nops = Nops;
    let l = lift(Model::M68000, at, &mut nops, MAX_INSNS).expect("a 68000");
    assert_eq!(l.insns, 1, "one word fits before the bound");
    assert_eq!(l.stop, Stop::Window);
}

#[test]
fn unreadable_bytes_end_the_block_rather_than_inventing_an_encoding() {
    // Two `NOP`s and then nothing: `Words` answers `None` past the slice.
    let l = lifted(&[0x4e71, 0x4e71]);
    assert_eq!(l.insns, 2);
    assert_eq!(l.stop, Stop::Unreadable);
}

#[test]
fn the_instruction_limit_ends_a_block() {
    let program = vec![0x4e71; 40];
    let l = lift_at(&program, 8);
    assert_eq!(l.insns, 8);
    assert_eq!(l.stop, Stop::Limit);
    assert_eq!(l.end_pc, BASE + 16);
}

#[test]
fn a_nop_is_one_fetch_and_nothing_else() {
    // `NOP` is four cycles, which is its final prefetch and nothing more
    // (MC68000UM Table 8-4).
    let l = lifted(&[0x4e71, 0xc0c1]);
    let (fetches, loads, stores) = accesses(&l.block);
    assert_eq!((fetches, loads, stores), (1, 0, 0));
    assert_eq!(static_ticks(&l.block), 0, "no internal cycles at all");
}

#[test]
fn a_register_move_makes_one_fetch_and_no_data_access() {
    // MOVE.L D0,D1 is four cycles: one prefetch.
    let l = lifted(&[0x2200, 0xc0c1]);
    assert_eq!(accesses(&l.block), (1, 0, 0));
    assert_eq!(static_ticks(&l.block), 0);
}

#[test]
fn a_memory_to_memory_move_reads_once_writes_once_and_fetches_once() {
    // MOVE.W (A2)+,(A3)+ — the case the IR's memory-to-memory question is
    // about. Twelve cycles: a read, a write and a prefetch.
    let l = lifted(&[0x36da, 0xc0c1]);
    assert_eq!(accesses(&l.block), (1, 1, 1));
    assert_eq!(static_ticks(&l.block), 0);
    // and the accesses come out in the order the bus sees them. A `MOVE`
    // with a memory destination writes its operand and *then* prefetches
    // — `exec::op_move`'s `write_loc` before its `settle` — which is the
    // opposite of the read-modify-write order two lines of `op_binary`
    // away, and is why the order is asserted rather than assumed.
    let order: Vec<&'static str> = l
        .block
        .insts()
        .iter()
        .filter(|i| i.mem.is_some())
        .map(|i| match i.mem.map(|m| m.kind) {
            Some(AccessKind::Fetch) => "fetch",
            Some(AccessKind::Load) => "load",
            _ => "store",
        })
        .collect();
    assert_eq!(order, vec!["load", "store", "fetch"], "{}", l.block);
}

#[test]
fn a_long_operand_is_two_word_bus_cycles_high_word_first() {
    // "A 68000 has a 16-bit data bus, so there is no such thing as a
    // 32-bit bus cycle; a device watching the bus sees two."
    let l = lifted(&[0xd092, 0xc0c1]); // ADD.L (A2),D0
    let (_, loads, _) = accesses(&l.block);
    assert_eq!(loads, 2, "a long read is two word reads: {}", l.block);
    for inst in l.block.insts() {
        if let Some(mem) = inst.mem {
            assert_eq!(mem.size, Width::U16, "no access is wider than a word");
        }
    }
}

#[test]
fn a_word_access_carries_the_alignment_rule_and_a_byte_access_does_not() {
    let l = lifted(&[0xd052, 0xc0c1]); // ADD.W (A2),D0
    let word = l
        .block
        .insts()
        .iter()
        .find(|i| i.mem.is_some_and(|m| m.kind == AccessKind::Load))
        .and_then(|i| i.mem)
        .expect("there is a load");
    assert_eq!(word.align, Align::Fault, "an odd word is an address error");
    assert_eq!(word.endian, Endian::Big);
    assert!(word.volatile, "a bus cycle survives dead-code elimination");

    let l = lifted(&[0xd012, 0xc0c1]); // ADD.B (A2),D0
    let byte = l
        .block
        .insts()
        .iter()
        .find(|i| i.mem.is_some_and(|m| m.kind == AccessKind::Load))
        .and_then(|i| i.mem)
        .expect("there is a load");
    assert_eq!(byte.align, Align::None, "a byte has no alignment rule");
    assert_eq!(byte.size, Width::U8);
}

#[test]
fn a_fetch_carries_the_alignment_rule_too() {
    // The one fault a charge could not have raised.
    let l = lifted(&[0x4e71, 0xc0c1]);
    let fetch = l
        .block
        .insts()
        .iter()
        .find(|i| i.mem.is_some_and(|m| m.kind == AccessKind::Fetch))
        .and_then(|i| i.mem)
        .expect("there is a fetch");
    assert_eq!(fetch.align, Align::Fault);
    assert!(fetch.volatile);
}

#[test]
fn every_instruction_that_commits_two_stores_is_declined() {
    // The restartability rule, as the encodings it costs.
    let declined: &[(&[u16], &str)] = &[
        (&[0x2092], "MOVE.L (A2),(A0)"),
        (&[0x2192], "MOVE.L (A2),-(A0)"),
        (&[0xd192], "ADD.L D0,(A2)"),
        (&[0xd78a], "ADDX.L -(A2),-(A3)"),
        (&[0x4892, 0x0001], "MOVEM.W D0,(A2)"),
        (&[0x4e92], "JSR (A2)"),
        (&[0x6102], "BSR.B"),
        (&[0x4852], "PEA (A2)"),
        (&[0x4e52, 0xfff0], "LINK A2,#-16"),
    ];
    for (words, what) in declined {
        let l = lifted(words);
        assert_eq!(l.insns, 0, "{what} must not be lifted:\n{}", l.block);
    }
}

#[test]
fn the_things_that_are_lifted_are_lifted() {
    // The other half of the same claim: a documented subset done exactly
    // beats a broad one done approximately, but it still has to be there.
    let taken: &[(&[u16], &str)] = &[
        (&[0x2200], "MOVE.L D0,D1"),
        (&[0x36da], "MOVE.W (A2)+,(A3)+"),
        (&[0x7001], "MOVEQ #1,D0"),
        (&[0xd041], "ADD.W D1,D0"),
        (&[0x9081], "SUB.L D1,D0"),
        (&[0xd141], "ADDX.W D1,D0"),
        (&[0xb108], "CMPM.B (A0)+,(A0)+"),
        (&[0x4252], "CLR.W (A2)"),
        (&[0x4a80], "TST.L D0"),
        (&[0x4880], "EXT.W D0"),
        (&[0x4840], "SWAP D0"),
        (&[0xc141], "EXG D0,D1"),
        (&[0x41d2], "LEA (A2),A0"),
        (&[0x4e5a], "UNLK A2"),
        (&[0x0800, 0x0003], "BTST #3,D0"),
        (&[0xe348], "LSL.W #1,D0"),
        (&[0x4c92, 0x0003], "MOVEM.W (A2),D0-D1"),
        (&[0x6602], "BNE.B +2"),
        (&[0x50c8, 0x0002], "DBT D0,+2"),
        (&[0x50c0], "ST D0"),
        (&[0x4ed2], "JMP (A2)"),
        (&[0x4e75], "RTS"),
        (&[0x4e71], "NOP"),
        (&[0x40c0], "MOVE SR,D0"),
        (&[0x44c0], "MOVE D0,CCR"),
        (&[0x003c, 0x0005], "ORI #5,CCR"),
    ];
    for (words, what) in taken {
        let l = lifted(words);
        assert_eq!(l.insns, 1, "{what} is in the subset:\n{}", l.block);
        verify(&l.block).unwrap_or_else(|e| panic!("{what}: {e}\n{}", l.block));
    }
}

#[test]
fn a_branch_becomes_two_exits_and_the_cheaper_one_comes_first() {
    // Every path leaves the block, so the two sides are two boundaries;
    // and [`InsnStart::ticks`] must not run backwards across them, which
    // is what decides the order.
    let l = lifted(&[0x6604, 0x4e71, 0x4e71]); // BNE.B +4
    verify(&l.block).expect("well formed");
    let marks: Vec<(u64, u64)> = l.block.marks().iter().map(|m| (m.pc, m.ticks)).collect();
    assert_eq!(
        marks,
        vec![
            (u64::from(BASE), 0),
            (u64::from(BASE) + 6, 2),
            (u64::from(BASE) + 2, 4),
        ],
        "taken (2) before not taken (4)"
    );
    assert_eq!(
        l.block
            .insts()
            .iter()
            .filter(|i| i.op == Opcode::EXIT_TB)
            .count(),
        2
    );
    // Every branch inside a block is *forward*, which `ir::pass`'s single
    // backward liveness walk depends on.
    for (i, inst) in l.block.insts().iter().enumerate() {
        if inst.op == Opcode::BRCOND {
            assert!(inst.aux as usize > i, "a brcond must go forward");
        }
    }
}

#[test]
fn dbcc_becomes_three_exits_in_increasing_cost_order() {
    let l = lifted(&[0x56c8, 0xfffe]); // DBNE D0,-2
    verify(&l.block).expect("well formed");
    let ticks: Vec<u64> = l.block.marks().iter().map(|m| m.ticks).collect();
    assert_eq!(ticks, vec![0, 2, 4, 6], "{}", l.block);
    assert_eq!(
        l.block
            .insts()
            .iter()
            .filter(|i| i.op == Opcode::EXIT_TB)
            .count(),
        3
    );
}

#[test]
fn the_tick_column_never_runs_backwards_and_the_verifier_agrees() {
    // A long straight-line block through most of the subset.
    let program = vec![
        0x7001, 0xd041, 0x4a80, 0xe348, 0x4840, 0x2200, 0x4e71, 0x4252, 0x0800, 0x0003,
    ];
    let l = lifted(&program);
    verify(&l.block).expect("well formed");
    let mut last = 0;
    for mark in l.block.marks() {
        assert!(mark.ticks >= last, "{}", l.block);
        last = mark.ticks;
    }
}

#[test]
fn a_boundary_names_only_temporaries_that_already_exist() {
    let program = vec![0x7001, 0xd041, 0x36da, 0x4252, 0x4e71];
    let l = lifted(&program);
    for mark in l.block.marks() {
        for (_, temp) in &mark.live {
            assert!(
                l.block.type_of(*temp).is_some(),
                "{temp} is named live and was never allocated"
            );
        }
    }
}

#[test]
fn a_slot_a_boundary_shadows_stays_shadowed_at_every_later_boundary() {
    // [`InsnStart::live`]'s stated invariant, asserted per frontend
    // because the verifier cannot see the branch graph.
    let program = vec![0x7001, 0x7202, 0xd041, 0x36da, 0x4e71];
    let l = lifted(&program);
    let mut seen: Vec<RegSlot> = Vec::new();
    for mark in l.block.marks() {
        for slot in &seen {
            assert!(
                mark.live.iter().any(|(s, _)| s == slot) || *slot == PC,
                "slot {slot:?} was shadowed and then dropped at pc {:#x}\n{}",
                mark.pc,
                l.block
            );
        }
        for (slot, _) in &mark.live {
            if !seen.contains(slot) {
                seen.push(*slot);
            }
        }
    }
}

#[test]
fn a_boundarys_live_map_is_in_slot_order() {
    // `ROADMAP.md` §0's determinism rule reaches the IR: this vector is
    // hashed by anything that hashes a block.
    let program = vec![0x7001, 0x7202, 0x36da, 0x6604, 0x4e71, 0x4e71];
    let l = lifted(&program);
    for mark in l.block.marks() {
        let slots: Vec<u16> = mark.live.iter().map(|(s, _)| s.0).collect();
        let mut sorted = slots.clone();
        sorted.sort_unstable();
        // The exit boundaries append `PC` last, which is the highest slot
        // a boundary can name after the queue — so compare the prefix.
        let body = &slots[..slots.len().saturating_sub(1)];
        let mut body_sorted = body.to_vec();
        body_sorted.sort_unstable();
        assert_eq!(body, &body_sorted[..], "live maps are in slot order");
        let _ = sorted;
    }
}

#[test]
fn a_shift_by_a_static_count_unrolls_and_a_register_count_is_declined() {
    // LSL.W #8,D0 unrolls into eight steps rather than one shift, because
    // `ASL`'s overflow rule and the carry are per-bit.
    let l = lifted(&[0xe148, 0xc0c1]);
    assert_eq!(l.insns, 1);
    let shifts = ops(&l.block).iter().filter(|o| **o == "shl").count();
    assert!(shifts >= 8, "eight steps, one per bit: {}", l.block);
    // LSL.W D1,D0 — a run-time count — is not lifted at all.
    assert_eq!(lifted(&[0xe368]).insns, 0);
}

#[test]
fn the_cache_key_separates_the_models_it_would_lift_differently() {
    // Only the model is in the key, and that is a claim rather than an
    // economy: nothing else this frontend depends on is guest state.
    assert_ne!(key(Model::M68000), key(Model::M68010));
    assert_eq!(key(Model::M68000), 0);
}

#[test]
fn the_window_bound_is_a_power_of_two_and_its_mask_selects_it() {
    assert!(WINDOW.is_power_of_two());
    assert_eq!(WINDOW_MASK, WINDOW - 1);
}

#[test]
fn dead_code_elimination_preserves_a_lifted_block() {
    // The flags are computed as ordinary temporaries and most of them are
    // read by nothing, which is exactly what `ir`'s decision 1 leans on
    // DCE to recover — so the pass has to accept what this emits.
    let program = vec![0x7001, 0xd041, 0x36da, 0x4252, 0x4e71];
    let l = lifted(&program);
    let pruned = crate::ir::eliminate_dead_code(&l.block);
    verify(&pruned).expect("elimination keeps a block well formed");
    assert!(
        pruned.insts().len() <= l.block.insts().len(),
        "a pass may only remove"
    );
    // Nothing with an effect goes away.
    let before = accesses(&l.block);
    let after = accesses(&pruned);
    assert_eq!(before, after, "no bus cycle may be eliminated");
    assert_eq!(static_ticks(&l.block), static_ticks(&pruned));
}
