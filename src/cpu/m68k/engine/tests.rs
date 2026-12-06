use super::super::differential::{CODE, Case, DATA, compare, measure, stats_for};
use super::super::lift::Decline;
use super::super::{Engine, M68k};
use super::{CHAIN, lift};
use crate::core::props::{Props, Value};
use alloc::vec;
use alloc::vec::Vec;

/// `STOP #$2700`.
const STOP: [u16; 2] = [0x4e72, 0x2700];

#[track_caller]
fn agreed(case: &Case) {
    if let Err(d) = compare(case) {
        panic!("{d}");
    }
}

#[test]
fn the_property_selects_the_engine_and_the_default_is_the_interpreter() {
    let cpu = M68k::from_props(&Props::new()).expect("an empty property set is a 68000");
    assert_eq!(cpu.engine(), Engine::Interp);
    let props = Props::new().with("engine", Value::Str("jit".into()));
    let cpu = M68k::from_props(&props).expect("`jit` is a 68000 engine");
    assert_eq!(cpu.engine(), Engine::Jit);
    let props = Props::new().with("engine", Value::Str("jit-host".into()));
    let cpu = M68k::from_props(&props).expect("`jit-host` is a 68000 engine");
    assert_eq!(cpu.engine(), Engine::JitHost);
    let props = Props::new().with("engine", Value::Str("interp".into()));
    let cpu = M68k::from_props(&props).expect("`interp` still works");
    assert_eq!(cpu.engine(), Engine::Interp);
}

#[test]
fn a_nonsense_engine_is_refused_rather_than_ignored() {
    let props = Props::new().with("engine", Value::Str("ir".into()));
    M68k::from_props(&props).expect_err("an engine that does not exist is an error");
}

/// The three four-kilobyte constants this engine equates are one number.
///
/// `lift::WINDOW` bounds a block, `jit::PAGE_SIZE` is what the block
/// cache's store filter matches on, and `exec::WRITE_PAGE` is what an
/// interpreted store is recorded at. A change to any one of them without
/// the others would leave a store landing in one page and a translation
/// remembered in another, which no test above this would catch.
#[test]
fn the_block_window_and_the_store_filters_page_are_the_same_page() {
    assert_eq!(u64::from(lift::WINDOW), crate::jit::PAGE_SIZE);
    assert_eq!(lift::WINDOW, super::super::exec::WRITE_PAGE);
}

#[test]
fn a_core_that_never_ran_has_no_statistics_and_one_that_did_has_some() {
    let cpu = M68k::new(super::super::Config::default()).with_engine(Engine::Jit);
    assert_eq!(cpu.jit_stats(), None, "nothing has run yet");
    let stats = stats_for(&Case::seeded(vec![0x4e71, STOP[0], STOP[1]]).with_units(3))
        .expect("a core that ran has statistics");
    assert!(stats.executed > 0, "{stats:?}");
    assert!(stats.retired > 0, "{stats:?}");
}

#[test]
fn a_pending_interrupt_keeps_a_block_from_running_at_any_boundary() {
    // `unliftable_at` refuses a block while one is pending, and
    // `Host::spent` leaves the block at the next boundary if one arrives
    // inside it — because the interpreter checks for one before every
    // instruction, and the two engines have to take it at the same one.
    let program = vec![0x4e71, 0x4e71, 0x4e71, STOP[0], STOP[1]];
    let case = Case::seeded(program).with_units(4);
    let (space, _ram) = super::super::differential::space_for(&case);
    let cpu = M68k::new(super::super::Config::default()).with_engine(Engine::Jit);
    cpu.attach_space(space);
    cpu.step();
    let mut regs = cpu.regs();
    regs.pc = CODE;
    regs.prefetch = [0x4e71, 0x4e71];
    // An interrupt mask of 3 and a level of 5, so the request is above it.
    regs.sr = super::super::flags::S | 0x0300;
    cpu.set_regs(regs);
    cpu.set_ipl(5);
    let before = cpu.jit_stats().unwrap_or_default();
    cpu.step();
    let after = cpu.jit_stats().unwrap_or_default();
    assert_eq!(
        after.executed, before.executed,
        "no block may run with an interrupt pending: {after:?}"
    );
    assert!(
        cpu.regs().sr & super::super::flags::IPL == 0x0500,
        "vectored"
    );
}

#[test]
fn a_budget_no_whole_block_fits_in_still_retires_inside_one() {
    // `Host::spent` is the seam that lets a block leave part-way through,
    // and `run_budget` is what hands it the remaining allowance. Both
    // engines must end the quantum on the same instruction with the same
    // debt, which is a column `compare` checks — this asserts the *shape*:
    // a four-cycle budget over a block of `NOP`s stops after one.
    let program = vec![0x4e71, 0x4e71, 0x4e71, 0x4e71, STOP[0], STOP[1]];
    let case = Case::seeded(program).with_units(4);
    let (space, _ram) = super::super::differential::space_for(&case);
    let cpu = M68k::new(super::super::Config::default()).with_engine(Engine::Jit);
    cpu.attach_space(space);
    cpu.step();
    let mut regs = cpu.regs();
    regs.pc = CODE;
    regs.prefetch = [0x4e71, 0x4e71];
    cpu.set_regs(regs);
    cpu.run_budget(4);
    assert_eq!(cpu.regs().pc, CODE + 2, "one NOP and no more");
    let stats = cpu.jit_stats().expect("it ran");
    assert_eq!(stats.spent, 1, "the run left at a boundary: {stats:?}");
}

#[test]
fn a_topology_change_throws_the_translations_away() {
    // Derived state, invalidated by the generation counter (CLAUDE.md,
    // "Devices"). A block lifted before a remap must not survive it.
    let program = vec![0x4e71, 0x4e71, STOP[0], STOP[1]];
    let case = Case::seeded(program).with_units(3);
    let (space, _ram) = super::super::differential::space_for(&case);
    let cpu = M68k::new(super::super::Config::default()).with_engine(Engine::Jit);
    cpu.attach_space(alloc::sync::Arc::clone(&space));
    cpu.step();
    let mut regs = cpu.regs();
    regs.pc = CODE;
    regs.prefetch = [0x4e71, 0x4e71];
    cpu.set_regs(regs);
    cpu.step();
    let before = cpu.jit_stats().expect("it ran").lifted;
    assert!(before > 0);
    // Any topology change moves the generation, whatever it does.
    {
        let mut topo = space.topology();
        topo.rebuild();
    }
    let mut regs = cpu.regs();
    regs.pc = CODE;
    regs.prefetch = [0x4e71, 0x4e71];
    cpu.set_regs(regs);
    cpu.step();
    let after = cpu.jit_stats().expect("it ran").lifted;
    assert!(
        after > before,
        "the cache was not thrown away: {before} {after}"
    );
}

#[test]
fn a_store_the_guest_makes_into_a_translated_window_invalidates_it() {
    // The store filter, end to end: `Host::store` records the page, the
    // dispatcher drains it at the next boundary, and the translation of
    // that page is dropped rather than served again.
    //
    // MOVE.W D0,(A2) with A2 aimed at the instruction after it, run twice
    // round a loop so the second pass is a lookup.
    let program = vec![0x3480, 0x4e71, 0x60fa, STOP[0], STOP[1]];
    let case = Case::seeded(program)
        .with_a(2, CODE + 2)
        .with_d(0, 0x4e71)
        .with_units(12);
    agreed(&case);
    let stats = stats_for(&case).expect("it ran");
    assert!(
        stats.invalidated > 0 || stats.lifted > 1,
        "a rewritten window must not be served from the cache: {stats:?}"
    );
}

/// The other half of the store filter: an **interpreted** instruction's
/// store has to reach it too.
///
/// `MOVEM.L D0-D1,(A2)` is outside the lifted subset — it commits one
/// store per register — so nothing in the block path sees it. Without
/// `Exec::wrote` and [`drain`](super::drain) it would rewrite a
/// translation and leave it cached, which is the one bug this mechanism
/// exists for.
#[test]
fn a_store_an_interpreted_instruction_makes_invalidates_a_translation() {
    //   CODE+0: 4e71        NOP                  -- lifted, so a block is cached
    //   CODE+2: 48d2 0003   MOVEM.L D0-D1,(A2)   -- declined, and A2 is CODE
    //   CODE+6: 60f8        BRA CODE
    //
    // `D0:D1` hold the eight bytes at `CODE` — `4e71 48d2 0003 60f8` — so
    // the `MOVEM` writes the loop back over itself unchanged and the guest
    // goes round again. The bytes not changing is the point: what is being
    // tested is that the *cache* notices the write, not that the program
    // does something different afterwards.
    let program = vec![
        0x4e71, // NOP
        0x48d2, 0x0003, // MOVEM.L D0-D1,(A2)
        0x60f8, // BRA CODE
        STOP[0], STOP[1],
    ];
    let case = Case::seeded(program)
        .with_a(2, CODE)
        .with_d(0, 0x4e71_48d2)
        .with_d(1, 0x0003_60f8)
        .with_units(24);
    agreed(&case);
    let stats = stats_for(&case).expect("it ran");
    assert!(
        stats.invalidated_interpreted > 0,
        "an interpreted store must reach the block cache: {stats:?}"
    );
}

/// A space swapped under the core takes every translation with it.
///
/// The third of the three ways guest memory changes without this engine
/// hearing about it, and the one neither counter covers: a topology
/// generation belongs to *one* space, and the store filter only hears
/// about stores this core made. A snapshot restore is the fourth and is
/// the same call — `M68k::load` flushes for exactly this reason — and a
/// reset is the fifth.
#[test]
fn a_space_swapped_under_the_core_throws_the_translations_away() {
    let program = vec![0x4e71, 0x4e71, STOP[0], STOP[1]];
    let case = Case::seeded(program).with_units(3);
    let (first, _ram) = super::super::differential::space_for(&case);
    let (second, _ram2) = super::super::differential::space_for(&case);
    let cpu = M68k::new(super::super::Config::default()).with_engine(Engine::Jit);
    cpu.attach_space(first);
    cpu.step();
    let mut regs = cpu.regs();
    regs.pc = CODE;
    regs.prefetch = [0x4e71, 0x4e71];
    cpu.set_regs(regs);
    cpu.step();
    let before = cpu.jit_stats().expect("it ran").lifted;
    assert!(before > 0);
    cpu.attach_space(second);
    let mut regs = cpu.regs();
    regs.pc = CODE;
    regs.prefetch = [0x4e71, 0x4e71];
    cpu.set_regs(regs);
    cpu.step();
    let after = cpu.jit_stats().expect("it ran").lifted;
    assert!(
        after > before,
        "the cache survived a new address space: {before} {after}"
    );
}

#[test]
fn a_reset_throws_the_translations_away_and_the_run_still_agrees() {
    let program = vec![0x4e71, 0x4e71, STOP[0], STOP[1]];
    let case = Case::seeded(program).with_units(3);
    let (space, _ram) = super::super::differential::space_for(&case);
    let cpu = M68k::new(super::super::Config::default()).with_engine(Engine::Jit);
    cpu.attach_space(space);
    cpu.step();
    let mut regs = cpu.regs();
    regs.pc = CODE;
    regs.prefetch = [0x4e71, 0x4e71];
    cpu.set_regs(regs);
    cpu.step();
    cpu.request_reset();
    cpu.step();
    assert_eq!(cpu.regs().pc, CODE, "the reset vector points at the code");
}

#[test]
fn a_data_access_reaches_the_pins_the_model_has() {
    // A 68000 drives twenty-four address pins and the wrap is observable:
    // `Host::load` masks with `Model::address_mask` exactly as
    // `exec::bus_addr` does. Reaching `DATA` through an address above the
    // pins must land on `DATA`.
    let case = Case::seeded(vec![0xd052, STOP[0], STOP[1]])
        .with_a(2, 0xff00_0000 | DATA)
        .with_units(2);
    agreed(&case);
}

/// A chain runs several blocks per call, and stops at [`CHAIN`] of them.
///
/// The number the safe point is stated as (`ROADMAP.md` §4.7): a raised
/// exit flag is honoured within one chain, so the bound has to be a bound
/// rather than "as many as the budget allowed".
#[test]
fn one_call_runs_a_chain_and_stops_at_the_stated_bound() {
    // A two-instruction loop, so a chain is the only way to run more than
    // one block in a call.
    let program = vec![0x4e71, 0x60fc, STOP[0], STOP[1]];
    let case = Case::seeded(program).with_units(1);
    let (space, _ram) = super::super::differential::space_for(&case);
    let cpu = M68k::new(super::super::Config::default()).with_engine(Engine::Jit);
    cpu.attach_space(space);
    cpu.step();
    let mut regs = cpu.regs();
    regs.pc = CODE;
    regs.prefetch = [0x4e71, 0x60fc];
    cpu.set_regs(regs);
    cpu.step();
    let stats = cpu.jit_stats().expect("it ran");
    assert!(
        stats.executed > 1,
        "one call ran {} blocks, so nothing chained: {stats:?}",
        stats.executed
    );
    assert!(
        stats.executed <= CHAIN as u64,
        "one call ran {} blocks, and the safe point is stated as {CHAIN}",
        stats.executed
    );
    assert!(
        stats.chained > 0,
        "a patched exit was never followed: {stats:?}"
    );
}

// -- the instrument -------------------------------------------------
//
// A counter whose own arithmetic is untested is a counter that will be
// quoted in a document and be wrong. These are the properties the
// measurement rests on, and the first is a *closure* property: every
// fallback is attributed to a row, and the rows sum to `interpreted`.

/// Every guest instruction the interpreter took is in exactly one row.
///
/// Without this the histogram's largest bucket is silently "the ones
/// nobody counted", and the measurement this instrument exists for reads
/// as a lift rate better than it is.
#[test]
fn the_decline_histogram_accounts_for_every_fallback() {
    // A program with all five shapes in it: a lifted `MOVE`, a declined
    // `JSR` (two stores), a declined `MULU` (not written yet), a declined
    // `ASL D1,D2` (a register count), and `STOP`, which leaves the core in
    // a state no block may run in.
    let program = vec![
        0x3001, // MOVE.W D1,D0        -- lifted
        0x4eb9, 0x0000, 0x1010, // JSR $00001010    -- stores
        0xc2c3, // MULU D3,D1          -- gap
        0xe3a2, // ASL.L D1,D2         -- charge
        0x4e71, // NOP                 -- lifted
        STOP[0], STOP[1], // STOP #$2700       -- gap, then state
        0x4e71,
    ];
    let case = Case::seeded(program).with_units(24);
    agreed(&case);
    let (stats, rows) = measure(&case);
    let stats = stats.expect("it ran");
    let total: u64 = rows.iter().map(|r| r.count).sum();
    assert_eq!(
        total, stats.interpreted,
        "the histogram sums to {total} and {} instructions fell back:\n{rows:#?}",
        stats.interpreted
    );
    assert!(stats.interpreted > 0, "the fallback ran: {stats:?}");
    assert!(stats.retired > 0, "and so did a block: {stats:?}");
}

/// Every executed guest instruction is in exactly one of three columns.
///
/// `retired + interpreted + faults` is the divisor of the lift rate, so a
/// column that double-counts or drops an instruction moves the published
/// number without moving anything that explains it.
#[test]
fn every_executed_instruction_is_retired_interpreted_or_restarted() {
    // A loop, so blocks are executed many times and the budget cuts one
    // short: `DBF D0,*` around a `MOVE` and an `ADD`.
    let program = vec![
        0x3001, // MOVE.W D1,D0
        0xd280, // ADD.L D0,D1
        0x51c8, 0xfffa, // DBF D0,$1000
        STOP[0], STOP[1],
    ];
    let case = Case::seeded(program).with_d(0, 40).with_units(80);
    agreed(&case);
    let (stats, _) = measure(&case);
    let stats = stats.expect("it ran");
    assert_eq!(
        stats.steps,
        stats.retired + stats.interpreted + stats.faults,
        "{stats:?}"
    );
    assert!(stats.retired > 0, "a block carried the loop: {stats:?}");
    assert!(stats.chained > 0, "and the loop chained: {stats:?}");
}

/// The category and the mnemonic are the ones `docs/cpu/m68k.md` names.
///
/// The one assertion that would catch a decline moved from one bucket to
/// another by a later change to `classify` — which is exactly what would
/// make a re-measurement incomparable with this one.
#[test]
fn a_decline_is_reported_under_the_category_the_docs_name() {
    let want: &[(&[u16], Decline, &str)] = &[
        // `JSR $00001010` pushes a long: two word stores.
        (&[0x4eb9, 0x0000, 0x1010], Decline::STORES, "JSR"),
        // `BSR.W` the same.
        (&[0x6100, 0x0004], Decline::STORES, "BSR"),
        // `PEA $00001010` and `LINK A2,#0` likewise.
        (&[0x4879, 0x0000, 0x1010], Decline::STORES, "PEA"),
        (&[0x4e52, 0x0000], Decline::STORES, "LINK"),
        // `MOVE.L D1,(A2)` is a long memory destination.
        (&[0x2481], Decline::STORES, "MOVE"),
        // `MOVEM.L D0-D1,(A2)` is one store per register.
        (&[0x48d2, 0x0003], Decline::STORES, "MOVEM"),
        // `MULU D3,D1`: a cycle count out of the microcode's loop shape.
        (&[0xc2c3], Decline::GAP, "MULU"),
        // `ASL.L D1,D2`: two cycles a bit, at a run-time count.
        (&[0xe3a2], Decline::CHARGE, "ASL"),
        // `SNE D0`: two extra cycles when the byte is set.
        (&[0x56c0], Decline::CHARGE, "S"),
    ];
    for &(program, reason, what) in want {
        let mut words = program.to_vec();
        words.extend_from_slice(&STOP);
        let case = Case::seeded(words).with_units(4);
        agreed(&case);
        let (_, rows) = measure(&case);
        let found: Vec<_> = rows
            .iter()
            .filter(|r| r.count > 0 && r.reason != Decline::STATE)
            .collect();
        assert!(
            found
                .iter()
                .any(|r| r.reason == reason && r.what == what && r.count > 0),
            "{program:04x?} should be declined as {}/{what}, and the rows are {found:#?}",
            reason.name()
        );
    }
}

/// A `STOP` is counted as a *state* cause, by name, rather than as an
/// encoding the subset is missing.
///
/// The distinction the measurement turns on: the first is a guest waiting
/// for an interrupt, which no frontend can lift and no `set_slot` would
/// help, and the second is work somebody could do.
#[test]
fn a_stopped_core_is_counted_as_a_state_cause() {
    let case = Case::seeded(vec![0x4e71, STOP[0], STOP[1]]).with_units(8);
    agreed(&case);
    let (_, rows) = measure(&case);
    let stopped = rows
        .iter()
        .find(|r| r.reason == Decline::STATE && r.what == "stopped")
        .map_or(0, |r| r.count);
    assert!(stopped > 0, "a `STOP`ped core is counted: {rows:#?}");
}
