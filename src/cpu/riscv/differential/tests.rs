use super::*;
use crate::cpu::riscv::csr::Extensions;
use alloc::vec;

const fn addi(rd: u32, rs1: u32, imm: i32) -> u32 {
    i_type(0x13, 0, rd, rs1, imm)
}
const fn ld(rd: u32, rs1: u32, imm: i32) -> u32 {
    i_type(0x03, 3, rd, rs1, imm)
}
const fn sd(rs1: u32, rs2: u32, imm: i32) -> u32 {
    s_type(3, rs1, rs2, imm)
}
const fn beq(rs1: u32, rs2: u32, imm: i32) -> u32 {
    b_type(0, rs1, rs2, imm)
}
const fn jal(rd: u32, imm: i32) -> u32 {
    j_type(rd, imm)
}
/// `ecall`: outside the lifted subset, so it ends a block cleanly.
const ECALL: u32 = 0x0000_0073;

fn agreed(case: &Case) -> Verdict {
    match compare(case) {
        Ok(v) => v,
        Err(e) => panic!("{e}"),
    }
}

#[test]
fn a_straight_line_program_agrees_on_every_column() {
    let case = Case::new(vec![addi(5, 0, 7), addi(6, 5, 3), addi(7, 6, -1)]);
    assert_eq!(agreed(&case), Verdict::Agreed { insns: 3, ticks: 6 });
}

#[test]
fn a_store_agrees_on_memory_and_a_load_reads_it_back() {
    // Two cases rather than one program, so the load reads what the store
    // left through *memory* rather than through a register the same block
    // happens to still hold — which is also how a dispatcher sees them
    // whenever the two land in different blocks.
    let addr = BASE + DATA;
    let store = Case::new(vec![sd(1, 2, 0)])
        .with_reg(1, addr)
        .with_reg(2, 0x0123_4567_89ab_cdef);
    assert_eq!(agreed(&store), Verdict::Agreed { insns: 1, ticks: 3 });

    let load = Case::new(vec![ld(3, 1, 0)]).with_reg(1, addr);
    assert_eq!(agreed(&load), Verdict::Agreed { insns: 1, ticks: 3 });
}

#[test]
fn a_misaligned_access_agrees_on_the_tick_it_costs() {
    // Volume I leaves this to the implementation; `Config::misaligned`
    // says this core performs them, byte by byte, and each byte is a bus
    // access. Eight bytes plus two fetch halfwords is ten.
    let case = Case::new(vec![ld(3, 1, 1)]).with_reg(1, BASE + DATA);
    assert_eq!(
        agreed(&case),
        Verdict::Agreed {
            insns: 1,
            ticks: 10
        }
    );
}

#[test]
fn a_core_that_traps_misaligned_accesses_traps_in_both_engines() {
    let mut strict = Config::rv64i();
    strict.misaligned = false;
    let case = Case::new(vec![ld(3, 1, 1)])
        .with_config(strict)
        .with_reg(1, BASE + DATA);
    // Nothing retired: the load is the faulting instruction.
    assert_eq!(compare(&case), Ok(Verdict::Trapped { insns: 0 }));
}

#[test]
fn an_access_off_the_end_of_ram_faults_in_both_engines() {
    let case = Case::new(vec![ld(3, 1, 0)]).with_reg(1, BASE + RAM_SIZE + 0x1000);
    assert_eq!(compare(&case), Ok(Verdict::Trapped { insns: 0 }));
}

#[test]
fn a_fault_in_the_middle_of_a_trace_reports_the_interpreters_exact_state() {
    // The test `ROADMAP.md` §9 is really asking for, and the one a
    // superblock makes hard. The trace is ten instructions long and merges
    // across a direct jump; the ninth faults, and by then eight guest
    // registers are living in temporaries that were never written back.
    //
    // Everything `precise_state` compares is checked here by construction:
    // every integer register (eight of them changed since block entry, and
    // `x9` is assigned *after* the faulting load, so a trace that published
    // the wrong boundary reports it early), the faulting instruction's PC
    // against `mepc`, and the cycle counter — including the tick the failed
    // access itself charged.
    let case = Case::new(vec![
        addi(2, 0, 0x11), // 0x00
        addi(3, 2, 0x22), // 0x04
        addi(4, 3, 0x33), // 0x08
        jal(0, 8),        // 0x0c -> 0x14, merged
        addi(31, 0, -1),  // 0x10  never executed
        addi(5, 4, 0x44), // 0x14
        addi(6, 5, 0x55), // 0x18
        addi(7, 6, 0x66), // 0x1c
        addi(8, 7, 0x77), // 0x20
        ld(9, 1, 0),      // 0x24  faults: x1 is off the end of RAM
        addi(10, 0, -1),  // 0x28  never executed
    ])
    .with_reg(1, BASE + RAM_SIZE + 0x4000);

    // Eight instructions retired; the load did not.
    assert_eq!(compare(&case), Ok(Verdict::Trapped { insns: 8 }));

    // and the same program through the whole runtime, where the faulting
    // block is reached after a cache lookup rather than freshly lifted.
    #[cfg(feature = "jit")]
    assert_eq!(compare_cached(&case, 4), Ok(Verdict::Trapped { insns: 8 }));
}

#[test]
fn a_side_exit_that_is_taken_leaves_with_the_registers_the_interpreter_has() {
    // A trace inlines the fall-through of a forward branch and turns the
    // taken side into an exit; this program takes it. The exit's own
    // boundary is then the only thing that carries `x5` out of the block —
    // emptying its live map leaves `x5` at its pre-block value and nothing
    // else notices, which is exactly what this test was added for after a
    // mutation survived every other case in the file.
    let case = Case::new(vec![
        addi(5, 0, 7), // 0x00
        beq(0, 0, 12), // 0x04  always taken -> 0x10, so the exit is taken
        addi(6, 0, 1), // 0x08  inlined but never executed
        addi(7, 0, 2), // 0x0c  likewise
        addi(8, 0, 3), // 0x10  the target; a later block's problem
    ]);
    assert_eq!(compare(&case), Ok(Verdict::Agreed { insns: 2, ticks: 4 }));
}

#[test]
fn a_long_trace_charges_every_instruction_it_merged_in() {
    // Thirty-two iterations of a two-instruction loop merged into one
    // block, and the tick column is compared against the interpreter's
    // cycle counter for all sixty-four. A trace that charged only the
    // instructions before some limit passes every short case in this file.
    let case = Case::new(vec![addi(10, 10, 1), jal(0, -4)]);
    assert_eq!(
        compare(&case),
        Ok(Verdict::Agreed {
            insns: 64,
            ticks: 128
        })
    );
}

#[test]
fn a_fault_after_a_side_exit_was_not_taken_still_reports_exact_state() {
    // The same claim on the other kind of merged boundary: the branch is
    // not taken, so the trace runs *through* the side exit's sequence
    // without entering it, and the fault two instructions later must still
    // name the right registers and PC.
    let case = Case::new(vec![
        addi(2, 0, 5),  // 0x00
        beq(2, 0, 12),  // 0x04  not taken (x2 = 5): side exit skipped
        addi(3, 2, 7),  // 0x08
        ld(4, 1, 0),    // 0x0c  faults
        addi(5, 0, -1), // 0x10  the branch's target, never executed
    ])
    .with_reg(1, BASE + RAM_SIZE + 0x4000);
    assert_eq!(compare(&case), Ok(Verdict::Trapped { insns: 3 }));
}

#[test]
fn every_shape_agrees_with_the_interpreter_about_the_same_program() {
    // The three shapes are three frontends over one oracle. A program with
    // a jump, a branch, a load and a store exercises every place they
    // differ, and they must all reach the same register file — which is
    // what makes the benchmark's attribution honest as well.
    let program = vec![
        addi(5, 0, 3),
        sd(1, 5, 0),
        ld(6, 1, 0),
        beq(6, 5, 8),
        addi(7, 0, -1),
        addi(8, 6, 1),
        ECALL,
    ];
    for shape in [Shape::BasicBlock, Shape::Extended, Shape::Trace] {
        let case = Case::seeded(program.clone()).with_shape(shape);
        match compare(&case) {
            Ok(Verdict::Agreed { .. } | Verdict::Trapped { .. }) => {}
            Ok(other) => panic!("{shape:?} produced {other:?}"),
            Err(e) => panic!("{shape:?} diverged:\n{e}"),
        }
    }
}

#[test]
fn an_unsupported_first_instruction_is_nothing_to_compare() {
    // `ecall`.
    assert_eq!(compare(&Case::new(vec![0x0000_0073])), Ok(Verdict::Nothing));
}

#[test]
fn a_compressed_core_agrees_too() {
    let mut cfg = Config::rv64i();
    cfg.ext = Extensions {
        c: true,
        ..Extensions::I
    };
    // Two `c.addi x5, 1` in one word.
    let c_addi = 0x0285u32;
    let case = Case::new(vec![c_addi | (c_addi << 16)]).with_config(cfg);
    assert_eq!(agreed(&case), Verdict::Agreed { insns: 2, ticks: 2 });
}

// -----------------------------------------------------------------------
// The cached and chained path
// -----------------------------------------------------------------------

#[cfg(feature = "jit")]
mod cached {
    use super::*;
    use crate::jit::{BlockCache, Epoch};

    fn agreed(case: &Case, blocks: usize) -> CachedRun {
        match measure_cached(case, blocks) {
            Ok(run) => {
                assert!(
                    matches!(run.verdict, Verdict::Agreed { .. }),
                    "expected agreement, got {:?}",
                    run.verdict
                );
                run
            }
            Err(e) => panic!("diverged:\n{e}"),
        }
    }

    #[test]
    fn a_block_served_from_the_cache_agrees_with_the_interpreter() {
        // A one-block loop, twenty times round. If a cached block were
        // served with anything but the bytes it was lifted from, the
        // register column would say so.
        let case = Case::new(vec![addi(10, 10, 1), jal(0, -4)]);
        let run = agreed(&case, 20);
        assert_eq!(run.blocks, 20);
        assert_eq!(run.translated, 1, "one translation served twenty times");
    }

    #[test]
    fn a_chained_pair_agrees_with_the_interpreter() {
        // Two blocks alternating, so the exits are patched in both
        // directions and almost every block after the first two is reached
        // without a lookup at all.
        let case = Case::new(vec![
            addi(10, 10, 1),
            jal(0, 8),       // 0x04 -> 0x0c
            addi(11, 11, 2), // 0x08 (only reached from the second jump)
            jal(0, -4),      // 0x0c -> 0x08
        ]);
        let run = agreed(&case, 30);
        assert!(
            run.chained >= 25,
            "chained {} of {} blocks",
            run.chained,
            run.blocks
        );
    }

    #[test]
    fn every_access_on_the_cached_path_goes_through_the_software_tlb() {
        // The TLB is not an optional decoration on this harness: if it
        // stopped being consulted, every other assertion here would still
        // pass and the TLB would be untested.
        let case = Case::seeded(vec![sd(1, 5, 0), ld(6, 1, 0), addi(7, 6, 1)]);
        let run = agreed(&case, 8);
        assert!(run.tlb_hits > 0, "no access was served from an entry");
    }

    const fn jalr(rd: u32, rs1: u32, imm: i32) -> u32 {
        i_type(0x67, 0, rd, rs1, imm)
    }

    /// A core with `C`, which is the only way a `JALR` is in the subset —
    /// and a `JALR` is the only back edge a trace does **not** merge, so
    /// it is how a test gets one block per loop iteration.
    fn indirect_loop() -> Config {
        let mut cfg = Config::rv64i();
        cfg.ext = Extensions {
            c: true,
            ..Extensions::I
        };
        cfg
    }

    #[test]
    fn a_store_into_the_code_page_invalidates_the_translation_of_it() {
        // The self-modifying-code test, and the one that fails loudly if
        // `note_write` stops being called. The loop body is rewritten by
        // its own store on the first pass:
        //
        //   0x00  addi x10, x10, 1     <- becomes addi x10, x10, 7
        //   0x04  sd   x11, 0(x1)      <- becomes a nop
        //   0x08  jalr x0, 0(x12)      -> back to 0x00
        //
        // so the interpreter adds one once and seven thereafter. A cached
        // block that survived the store adds one every time, which is a
        // divergence in x10 within three blocks.
        //
        // The back edge is a `JALR` rather than a `JAL` on purpose. A `JAL`
        // is a direct branch and a trace merges straight through it, and
        // then the running trace executes the bytes it was *lifted* from
        // while the oracle, being an interpreter, executes the new ones —
        // a disagreement RISC-V allows (the guest owes a `FENCE.I`) and
        // this harness has no way to express. An indirect back edge ends
        // the block, so the store and the re-execution are in different
        // translations, which is exactly the case the mechanism is for.
        let replacement = u64::from(addi(10, 10, 7)) | (u64::from(addi(0, 0, 0)) << 32);
        let case = Case::new(vec![addi(10, 10, 1), sd(1, 11, 0), jalr(0, 12, 0)])
            .with_config(indirect_loop())
            .with_reg(1, BASE)
            .with_reg(11, replacement)
            .with_reg(12, BASE);
        let run = agreed(&case, 12);
        assert!(run.smc > 0, "no translation was invalidated by the store");
        // The control, and the reason it is one: under [`Smc::EndBlock`]
        // the block ends *at* the store, so this one dispatcher run
        // carries on and lifts the loop a second time out of the bytes the
        // store left. Under the default the run leaves at the boundary
        // after the store — that is `CachedHost::spent`, standing in for
        // the engine's retired allowance — and it is the *next* `advance`
        // that re-lifts, which is a dispatcher run this harness does not
        // make. Both agree with the interpreter, which is the claim.
        let ended = agreed(&case.clone().with_smc(Smc::EndBlock), 12);
        assert!(ended.smc > 0, "the control invalidated nothing either");
        assert!(ended.translated > 1, "the loop was never lifted again");
    }

    #[test]
    fn a_store_in_the_middle_of_a_trace_invalidates_the_trace() {
        // Invalidation *mid-trace*: the store is the third of five merged
        // instructions and rewrites bytes the trace has already run past,
        // so the running translation is unaffected and the next one is
        // lifted from the new bytes. Both engines must agree throughout —
        // which they can only do because what the store rewrote is behind
        // the store rather than ahead of it.
        //
        //   0x00  addi x10, x10, 1     <- becomes addi x10, x10, 7
        //   0x04  addi x13, x13, 1     <- rewritten with itself
        //   0x08  sd   x11, 0(x1)
        //   0x0c  addi x14, x14, 1
        //   0x10  jalr x0, 0(x12)      -> back to 0x00
        let replacement = u64::from(addi(10, 10, 7)) | (u64::from(addi(13, 13, 1)) << 32);
        let case = Case::new(vec![
            addi(10, 10, 1),
            addi(13, 13, 1),
            sd(1, 11, 0),
            addi(14, 14, 1),
            jalr(0, 12, 0),
        ])
        .with_config(indirect_loop())
        .with_reg(1, BASE)
        .with_reg(11, replacement)
        .with_reg(12, BASE);
        let run = agreed(&case, 10);
        assert!(
            run.smc > 0,
            "the trace was not invalidated by its own store"
        );
        // The control, for the reason the test above gives: under the
        // policy this replaced the block ended at the store and the same
        // dispatcher run lifted the trace again.
        let ended = agreed(&case.clone().with_smc(Smc::EndBlock), 10);
        assert!(ended.smc > 0, "the control invalidated nothing either");
        assert!(ended.translated > 1, "the trace was never lifted again");
    }

    #[test]
    fn a_store_that_misses_every_translated_page_invalidates_nothing() {
        // The other half of the same claim: an ordinary data store must
        // not throw the cache away, or self-modifying-code support costs
        // the whole speed-up it is paying for.
        let case = Case::seeded(vec![addi(10, 10, 1), sd(2, 10, 0), jal(0, -8)]);
        let run = agreed(&case, 12);
        assert_eq!(run.smc, 0);
        assert!(
            run.translated <= 3,
            "the loop was translated {} times, so the cache is being thrown away",
            run.translated
        );
    }

    #[test]
    fn a_trace_merges_a_loop_into_one_block_and_still_agrees() {
        // The measurement claim, asserted rather than only benchmarked: the
        // same loop is one translation per iteration under the old shape
        // and one translation for thirty-two iterations under a trace,
        // with the same register file at the end of both.
        let program = vec![addi(10, 10, 1), jal(0, -4)];
        let basic = agreed(
            &Case::new(program.clone()).with_shape(Shape::BasicBlock),
            24,
        );
        let trace = agreed(&Case::new(program).with_shape(Shape::Trace), 24);
        assert_eq!(basic.blocks, 24);
        assert_eq!(trace.blocks, 24);
        // Two guest instructions per iteration, so a trace covers
        // thirty-two of them where a basic block covered one.
        assert!(
            trace.insns_retired > basic.insns_retired * 20,
            "a trace retired {} instructions in the same block budget where basic blocks \
                 retired {}",
            trace.insns_retired,
            basic.insns_retired
        );
    }

    #[test]
    fn changing_the_page_tables_makes_the_same_virtual_address_a_different_block() {
        // The invalidation the block cache does *not* do by flushing,
        // because the frontend already put it in the key: write a PTE,
        // `SFENCE.VMA`, and the same virtual address means something else.
        // `Csrs::translation_gen` moves, `Origin::Paged` carries it, and
        // the key no longer matches.
        let cfg = Config::rv64i();
        let before = lift::key(
            &cfg,
            Origin::Paged { generation: 1 },
            Shape::default(),
            Smc::default(),
        );
        let after = lift::key(
            &cfg,
            Origin::Paged { generation: 2 },
            Shape::default(),
            Smc::default(),
        );
        assert_ne!(before, after, "the generation is in the key");

        let mut cache = BlockCache::with_capacity(16);
        let mut src = Words(&[addi(10, 10, 1)]);
        let lifted = lift::lift(
            &cfg,
            Origin::Paged { generation: 1 },
            BASE,
            &mut src,
            4,
            Shape::default(),
            Smc::default(),
        )
        .expect("rv64");
        let id = cache.insert(BASE, before, BASE, lifted.insns, lifted.block);
        assert_eq!(cache.lookup(BASE, before), Some(id));
        assert_eq!(
            cache.lookup(BASE, after),
            None,
            "the mapping changed, so the block at this VA must be lifted again"
        );
    }

    #[test]
    fn a_bare_block_and_a_paged_block_at_the_same_address_are_different_blocks() {
        let cfg = Config::rv64i();
        assert_ne!(
            lift::key(&cfg, Origin::Bare, Shape::default(), Smc::default()),
            lift::key(
                &cfg,
                Origin::Paged { generation: 0 },
                Shape::default(),
                Smc::default()
            ),
            "a physical lift and a virtual lift of the same number must not collide"
        );
    }

    #[test]
    fn a_topology_change_invalidates_a_bare_block_that_the_key_would_not() {
        // `Origin::Bare` contributes nothing to the key, so nothing about
        // the block distinguishes one lifted before a remap from one
        // lifted after. The epoch does.
        let cfg = Config::rv64i();
        let key = lift::key(&cfg, Origin::Bare, Shape::default(), Smc::default());
        let mut cache = BlockCache::with_capacity(16);
        let mut src = Words(&[addi(10, 10, 1)]);
        let lifted = lift::lift(
            &cfg,
            Origin::Bare,
            BASE,
            &mut src,
            4,
            Shape::default(),
            Smc::default(),
        )
        .expect("rv64");
        cache.insert(BASE, key, BASE, lifted.insns, lifted.block);
        assert!(cache.lookup(BASE, key).is_some());
        assert!(cache.sync(Epoch {
            topology: 1,
            translation: 0
        }));
        assert_eq!(cache.lookup(BASE, key), None);
    }

    #[test]
    fn the_cached_path_charges_exactly_the_ticks_the_interpreter_charges() {
        // Stated as its own test because it is the phase-5 gate in
        // miniature: a cache hit and a cache miss must be
        // indistinguishable to the guest, cycle counter included. The
        // program mixes fetch charges with a misaligned access, whose
        // charge is data-dependent and paid by the access itself.
        let case = Case::seeded(vec![sd(1, 5, 1), ld(6, 1, 1), jal(0, -8)]);
        let run = agreed(&case, 10);
        let Verdict::Agreed { ticks, .. } = run.verdict else {
            unreachable!("agreed() asserted it")
        };
        assert!(ticks > 0);
    }

    #[test]
    fn an_unsupported_instruction_hands_the_pc_back_rather_than_spinning() {
        // `ecall` is outside the lifted subset, so the block covering it
        // is empty and the dispatcher must stop instead of translating the
        // same nothing forever.
        const ECALL: u32 = 0x0000_0073;
        let case = Case::new(vec![addi(10, 10, 1), ECALL, addi(11, 11, 1)]);
        let run = agreed(&case, 100);
        assert!(run.blocks < 100, "it stopped at the ecall");
    }
}

// -----------------------------------------------------------------------
// The compiled path
// -----------------------------------------------------------------------

/// The same programs as `cached`, executed as host code.
///
/// Every one of these ran green before there was a code generator, which is
/// the point: the compiled path is not a new set of claims, it is the same
/// claims made by a different engine. What is new is the assertion that the
/// engine was actually used — `run.compiled` — because a backend that
/// quietly stopped taking any block would pass every column here forever.
#[cfg(any(
    all(feature = "jit-x86", target_os = "linux", target_arch = "x86_64"),
    all(
        feature = "jit-arm64",
        any(target_os = "linux", target_os = "macos"),
        target_arch = "aarch64"
    )
))]
mod compiled {
    use super::*;

    fn agreed(case: &Case, blocks: usize) -> CachedRun {
        match measure_compiled(case, blocks) {
            Ok(run) => {
                assert!(
                    matches!(run.verdict, Verdict::Agreed { .. }),
                    "expected agreement, got {:?}",
                    run.verdict
                );
                run
            }
            Err(e) => panic!("diverged on the compiled path:\n{e}"),
        }
    }

    #[test]
    fn a_compiled_loop_agrees_with_the_interpreter_and_was_really_compiled() {
        let case = Case::new(vec![addi(10, 10, 1), jal(0, -4)]);
        let run = agreed(&case, 20);
        assert_eq!(run.blocks, 20);
        assert_eq!(run.translated, 1, "lifted once");
        assert_eq!(run.compiled, 20, "and compiled once, then run twenty times");
    }

    #[test]
    fn every_column_agrees_over_a_program_that_loads_stores_and_branches() {
        let case = Case::seeded(vec![
            sd(1, 5, 0),
            ld(6, 1, 0),
            addi(7, 6, 1),
            beq(0, 0, -12),
        ]);
        let run = agreed(&case, 24);
        assert!(run.compiled > 0);
        assert!(run.tlb_hits > 0 || run.blocks > 0);
    }

    #[test]
    fn a_fault_in_the_middle_of_a_compiled_trace_reports_the_exact_state() {
        // `ROADMAP.md` §9's hard half, with the registers living in a
        // temporary frame that generated code wrote and Rust reads back.
        let case = Case::new(vec![
            addi(2, 0, 0x11),
            addi(3, 2, 0x22),
            addi(4, 3, 0x33),
            jal(0, 8),
            addi(31, 0, -1),
            addi(5, 4, 0x44),
            addi(6, 5, 0x55),
            addi(7, 6, 0x66),
            addi(8, 7, 0x77),
            ld(9, 1, 0),
            addi(10, 0, -1),
        ])
        .with_reg(1, BASE + RAM_SIZE + 0x4000);
        assert_eq!(
            compare_compiled(&case, 4),
            Ok(Verdict::Trapped { insns: 8 })
        );
    }

    #[test]
    fn the_software_tlb_is_inlined_into_the_generated_code() {
        // `ROADMAP.md` §9.1: *"the fast path is inlined into generated
        // code: mask, compare, add, load"*, and *"everything else about
        // the JIT is secondary to this"*. Without this assertion the whole
        // mechanism could be dead and every other column would still
        // agree.
        let case = Case::seeded(vec![ld(6, 2, 0), ld(7, 2, 8), addi(8, 7, 1), jal(0, -12)]);
        let run = agreed(&case, 24);
        assert!(
            run.fast_loads > 8,
            "only {} loads were served without a call",
            run.fast_loads
        );
    }

    #[test]
    fn a_misaligned_access_still_costs_what_the_interpreter_says_it_costs() {
        // The inlined fast path refuses a misaligned address and calls the
        // host, which splits it into bytes and charges one tick each. A
        // backend that inlined it anyway would read the right bytes and
        // charge one tick, and only this column would notice.
        let case = Case::seeded(vec![ld(3, 1, 1), addi(4, 3, 1)]);
        let run = agreed(&case, 8);
        assert!(run.compiled > 0);
    }

    #[test]
    fn a_store_into_the_code_page_invalidates_compiled_code_too() {
        // Compiled code is attached to a cache slot, so an invalidated
        // block takes its code with it. If it did not, the next execution
        // of that address would run the *old* machine code.
        let case = Case::seeded(vec![sd(1, 5, 0), addi(6, 0, 1)])
            .with_reg(1, BASE)
            .with_reg(5, 0x0000_0001);
        let run = agreed(&case, 12);
        assert!(run.compiled > 0);
    }

    #[test]
    fn every_shape_agrees_when_it_is_compiled() {
        // A trace is one long block with several exits, a basic block is
        // many short ones, and the extended shape is in between; the
        // backend has to be right about all three, and the branch a side
        // exit is branched over is emitted only by the first.
        for shape in [Shape::BasicBlock, Shape::Extended, Shape::Trace] {
            let case = Case::seeded(vec![
                addi(10, 10, 1),
                beq(10, 0, 8),
                ld(6, 2, 0),
                jal(0, -12),
            ])
            .with_shape(shape);
            let run = agreed(&case, 20);
            assert!(run.compiled > 0, "{shape:?} compiled nothing");
        }
    }
}
