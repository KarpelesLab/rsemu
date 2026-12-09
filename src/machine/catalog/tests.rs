use super::*;
use alloc::string::ToString;

/// One list of the boards rsemu ships firmware for, and it has both ATs.
///
/// The CLI, the C ABI and the browser each kept their own, and the CLI's
/// was the only one that had `pc-at-smp` in it.
#[cfg(all(feature = "machine-pc-at-smp", feature = "fw-pcbios"))]
#[test]
fn both_ats_take_the_generated_bios_and_nothing_else_does() {
    for name in ["pc-at", "pc-at-smp", "boards/pc-at-smp.machine"] {
        assert!(has_generated_bios(name), "{name}");
    }
    for name in ["q35", "apple1", "pc-at-smp-copy", "", "pc-at.machine.bak"] {
        assert!(!has_generated_bios(name), "{name}");
        assert!(generated_bios(name, name, "").is_none(), "{name}");
    }
    let entry = machine("pc-at-smp").expect("in this build");
    assert!(entry.media.contains(&GENERATED_BIOS_SLOT));
    let image = generated_bios(entry.name, entry.name, entry.source).expect("an image");
    // Assembled for *this* board: the uniprocessor image is a different
    // ROM, because the tables in it say how many processors there are.
    assert_ne!(image, crate::fw::pcbios::image());
    // And a description the firmware cannot read still gets one.
    assert_eq!(
        generated_bios("pc-at", "pc-at", "not a machine"),
        Some(crate::fw::pcbios::image())
    );
}

#[test]
fn the_registry_and_the_bindings_agree() {
    let reg = registry().expect("no class name collides");
    let bound = bindings().expect("no binding collides");
    // A class with a binding but no registry entry is invisible to
    // `rsemu devices` and to the validator, which is exactly the drift
    // the registry-is-the-table-of-record rule exists to prevent.
    for class in bound.classes() {
        assert!(
            reg.get(class).is_some(),
            "`{class}` is bound but not registered"
        );
    }
    assert!(reg.get("ram").is_some(), "the language's own class");
}

#[test]
fn no_summary_has_a_gap_in_it() {
    // `rsemu machines` prints these verbatim. One of them was a string
    // literal continued over a line without its backslash, so the next
    // line's indentation was printed in the middle of the sentence.
    for entry in machines() {
        assert!(
            !entry.summary.contains("  ") && entry.summary.trim() == entry.summary,
            "{}: {:?}",
            entry.name,
            entry.summary
        );
    }
}

#[test]
fn every_shipped_machine_realizes() {
    // The catalog's whole claim. A machine file that no longer parses, or
    // names a class this build dropped, fails here rather than in front of
    // a user.
    for entry in machines() {
        let media: Vec<(&str, &[u8])> = entry
            .media
            .iter()
            .map(|slot| (*slot, fixture(entry.name, slot)))
            .collect();
        match build_catalog(entry.name, &media) {
            Ok(machine) => assert_eq!(machine.name(), entry.name),
            Err(e) => panic!("{}: {e}", entry.name),
        }
    }
}

/// A board whose cores ask to be coupled still builds in a threading mode
/// that cannot couple them: there each core is a job of its own, and the
/// coupling is the deterministic round's alone.
#[cfg(feature = "machine-rp2350a")]
#[test]
fn a_coupled_board_builds_under_parallel_threading() {
    let entry = machine("rp2350a").expect("shipped");
    let mut options = build_options().unwrap();
    for slot in entry.media {
        options
            .realize
            .media
            .insert(*slot, fixture(entry.name, slot));
    }
    options.realize.threading = Some(crate::core::sched::ThreadingMode::Parallel);
    let m = crate::machine::build(entry.name, entry.source, &registry().unwrap(), &options)
        .unwrap_or_else(|e| panic!("a coupled board builds under parallel threading: {e}"));
    assert_eq!(
        m.threading_mode(),
        crate::core::sched::ThreadingMode::Parallel
    );
}

/// Which chunks two snapshots of the same machine disagree about.
fn differing_chunks(a: &[u8], b: &[u8]) -> Vec<String> {
    use crate::core::state::StateReader;
    let (ra, rb) = (
        StateReader::new(a).expect("a parses"),
        StateReader::new(b).expect("b parses"),
    );
    let mut out = Vec::new();
    for info in ra.chunks() {
        let (_, _, da) = ra.load_raw(info.path).expect("present");
        let Ok((_, _, db)) = rb.load_raw(info.path) else {
            out.push(alloc::format!("{} missing", info.path));
            continue;
        };
        if da != db {
            let at = da
                .iter()
                .zip(db)
                .position(|(x, y)| x != y)
                .unwrap_or_else(|| da.len().min(db.len()));
            out.push(alloc::format!(
                "{} [{}] {}/{} bytes, differ from offset {at}",
                info.path,
                info.class,
                da.len(),
                db.len()
            ));
        }
    }
    out
}

/// Boards whose snapshot does not survive a restore, and why.
///
/// A known-failures ledger that only ever shrinks (`CLAUDE.md`). An entry
/// here is a defect that has been located, not a board that is excused.
///
/// **Empty, and it got there by shrinking.** Its last entry was
/// `spi-flash`: `flash.spinor` saved its command decoder and its array but
/// not the bit-level shifter inside the `SlavePins` it holds, so a snapshot
/// taken part way through a word restored a part whose shifter was at
/// power-on and the guest diverged. The fix is `flash.spinor` v2, which
/// appends the seven shifter fields `stm32.spi` on the other end of the bus
/// was already saving, plus the v1 -> v2 step in `machine::migrate`.
const RESUME_KNOWN_FAILURES: &[(&str, &str)] = &[];

/// A smaller board, where the description offers the knob.
///
/// [`Machine::save`](crate::machine::Machine::save) walks every byte of RAM
/// and this test takes four snapshots of each board, so `arm64-virt`'s
/// default half-gigabyte is two gigabytes of copying for a guest whose
/// whole program is four instructions. `tests/workload` sizes `riscv-virt`
/// down for the same reason and says the same thing about why.
fn small_memory(source: &str) -> Vec<(String, String)> {
    /// The cap. Big enough for every fixture program in this file and for
    /// the firmware `machines/pc-at.machine` and `machines/q35*.machine`
    /// post with; small enough that a snapshot of it is cheap.
    const CAP: u64 = 16 * 1024 * 1024;
    ["ram", "extmem"]
        .iter()
        .filter(|p| declared_size(source, p).is_some_and(|n| n > CAP))
        .map(|p| ((*p).to_string(), String::from("16M")))
        .collect()
}

/// The size a description gives a `param`, in bytes.
///
/// Deliberately a *cap* rather than a setting: `machines/apple1.machine`
/// says `param ram = 4K` and handing it 16 MiB does not fit in a 16-bit
/// bus, so a blanket override turns a memory saving into a build failure.
fn declared_size(source: &str, param: &str) -> Option<u64> {
    let token = source
        .split(&alloc::format!("param {param} = "))
        .nth(1)?
        .split_whitespace()
        .next()?;
    let (digits, unit) = match token.as_bytes().last()? {
        b'K' | b'k' => (&token[..token.len() - 1], 1024),
        b'M' | b'm' => (&token[..token.len() - 1], 1024 * 1024),
        b'G' | b'g' => (&token[..token.len() - 1], 1024 * 1024 * 1024),
        _ => (token, 1),
    };
    digits.parse::<u64>().ok().map(|n| n * unit)
}

/// Every board this build ships, snapshotted mid-run and resumed on a board
/// that has only ever been reset.
///
/// The claim `ROADMAP.md` §4.5 makes and that no other test makes for more
/// than a handful of boards: a snapshot is a *complete* description of the
/// machine. Restoring and re-saving proves only that `save` is a function
/// of the fields `save` writes, which is a tautology — running afterwards
/// is what finds a field it never wrote. `tests/frame_hash.rs` has the same
/// shape for the five workload boards and `tests/smp_snapshot.rs` for the
/// four two-processor ones; this is all of them.
///
/// # The span is two milliseconds and that cuts both ways
///
/// Breadth is bought with brevity: every board, four snapshots each, in a
/// unit test. But a snapshot only catches state that is *interesting at the
/// instant it is taken*, and 2 ms is early. `tests/crosshost_snapshot.rs`
/// runs this same shape over eleven of these boards at 20 ms and found a
/// defect this misses — `apu.nes` does not save `Core::irq_out`, so a
/// pending frame interrupt is lost across a restore, and the NTSC frame
/// counter's first IRQ is about 16.7 ms in, which is 15 ms after this test
/// has stopped looking. Widening the span here would be a fair change and
/// it is not free: it lengthens every board's run, and the ledger below
/// would stop being empty. Read the empty ledger as "nothing fails in the
/// first two milliseconds", which is a real statement and a smaller one
/// than it looks.
#[test]
fn every_shipped_machine_resumes_from_its_own_snapshot() {
    use crate::core::clock::GlobalTime;
    const SPAN: GlobalTime = GlobalTime::from_nanos(2_000_000);
    let mut report: Vec<String> = Vec::new();
    for entry in machines() {
        let params = small_memory(entry.source);
        let build = || {
            let mut options = build_options().expect("this build's classes");
            for slot in entry.media {
                options
                    .realize
                    .media
                    .insert(*slot, fixture(entry.name, slot));
            }
            options.resolve.params.extend(params.iter().cloned());
            let registry = registry().expect("a registry");
            crate::machine::build(entry.name, entry.source, &registry, &options)
                .unwrap_or_else(|e| panic!("{}: {e}", entry.name))
        };
        let (mut a, mut b) = (build(), build());
        a.run_for(SPAN).expect("it runs");
        let saved = a.save().expect("it snapshots");
        b.load(&saved).expect("a reset board takes the snapshot");
        let again = b.save().expect("and snapshots again");
        if saved != again {
            report.push(alloc::format!(
                "{}: restore does not re-save: {:?}",
                entry.name,
                differing_chunks(&saved, &again)
            ));
        }
        a.run_for(SPAN).expect("the original runs on");
        b.run_for(SPAN).expect("the restored one runs on");
        let (after_a, after_b) = (a.save().expect("a saves"), b.save().expect("b saves"));
        if after_a != after_b {
            report.push(alloc::format!(
                "{}: diverged after the restore: {:?}",
                entry.name,
                differing_chunks(&after_a, &after_b)
            ));
        }
    }

    // Split the report against the ledger, both ways: an unexpected failure
    // is a regression, and an expected one that stopped happening is an
    // entry somebody forgot to delete.
    let known: Vec<&str> = RESUME_KNOWN_FAILURES.iter().map(|(n, _)| *n).collect();
    let failed: Vec<&str> = report
        .iter()
        .map(|line| line.split(':').next().unwrap_or(""))
        .collect();
    let unexpected: Vec<&String> = report
        .iter()
        .filter(|line| !known.contains(&line.split(':').next().unwrap_or("")))
        .collect();
    assert!(
        unexpected.is_empty(),
        "a board stopped resuming from its own snapshot: {unexpected:#?}"
    );
    for (name, why) in RESUME_KNOWN_FAILURES {
        if !machines().iter().any(|m| m.name == *name) {
            continue; // not in this build's feature set
        }
        assert!(
            failed.contains(name),
            "`{name}` is in the known-failures ledger and now resumes \
                 correctly. Delete its entry — the ledger only shrinks. It said: {why}"
        );
    }
}

/// Every family, composed **alone** into an empty [`Catalog`], builds each of
/// its boards: the families a board's description names come with it, which
/// is what lets a downstream depend on one family and run its boards
/// (`docs/split/design.md` §6). And the board comes out of that small catalog
/// with the full composition's state hash — at power-on and after running —
/// so registering a subset changes nothing about the machine.
///
/// A board a family pulls in through another family's registration is tested
/// once, in the first family (in [`compose`] order) whose catalog has it.
#[test]
fn each_family_alone_builds_its_boards() {
    use crate::core::clock::GlobalTime;
    use alloc::collections::BTreeSet;
    const SPAN: GlobalTime = GlobalTime::from_nanos(200_000);
    let full = compose().expect("the catalog composes");
    assert_eq!(full.machines(), machines().as_slice());
    assert_eq!(full.templates(), templates().as_slice());
    let mut seen = BTreeSet::new();
    for (key, register) in families() {
        let mut alone = Catalog::new();
        register(&mut alone).unwrap_or_else(|e| panic!("{key}: {e}"));
        assert!(alone.has_family(key), "{key} registers under its own key");
        for entry in alone.machines() {
            if !seen.insert(entry.name) {
                continue;
            }
            assert_eq!(full.builtins(entry.name), alone.builtins(entry.name));
            assert_eq!(
                full.generated_firmware(entry.name).is_some(),
                alone.generated_firmware(entry.name).is_some(),
                "{}",
                entry.name
            );
            let params = small_memory(entry.source);
            let fill = |mut options: BuildOptions| {
                for slot in entry.media {
                    options
                        .realize
                        .media
                        .insert(*slot, fixture(entry.name, slot));
                }
                options.resolve.params.extend(params.iter().cloned());
                options
            };
            let build = |c: &Catalog| {
                crate::machine::build(
                    entry.name,
                    entry.source,
                    c.registry(),
                    &fill(c.build_options()),
                )
                .unwrap_or_else(|e| panic!("{key}: {}: {e}", entry.name))
            };
            let mut a = build(&full);
            let mut b = build(&alone);
            let hash = |m: &Machine| m.state_hash().expect("a deterministic board hashes");
            assert_eq!(hash(&a), hash(&b), "{key}: {}: at power-on", entry.name);
            a.run_for(SPAN).expect("it runs");
            b.run_for(SPAN).expect("it runs");
            assert_eq!(hash(&a), hash(&b), "{key}: {}: after running", entry.name);
        }
    }
    let every: BTreeSet<&str> = full.machines().iter().map(|m| m.name).collect();
    assert_eq!(seen, every, "every board belongs to some family");
}

/// [`Catalog::build`] is [`build_catalog_with_hosts`], packaged — for a board
/// that `include`s its chip, too — and the machine it builds carries the
/// build's migrations, so its snapshot loads into the other one.
#[cfg(all(feature = "machine-apple1", feature = "machine-k210"))]
#[test]
fn catalog_build_is_build_catalog() {
    use crate::core::clock::GlobalTime;
    let composed = compose().expect("the catalog composes");
    for name in ["apple1", "k210"] {
        let entry = machine(name).expect("shipped");
        let media: Vec<(&str, &[u8])> = entry
            .media
            .iter()
            .map(|slot| (*slot, fixture(entry.name, slot)))
            .collect();
        let (mut a, _) = build_catalog_with_hosts(name, &media).expect("it builds");
        let (mut b, _) = composed.build(name, &media).expect("it builds");
        a.run_for(GlobalTime::from_nanos(500_000)).expect("it runs");
        b.run_for(GlobalTime::from_nanos(500_000)).expect("it runs");
        assert_eq!(a.state_hash().unwrap(), b.state_hash().unwrap(), "{name}");
        assert_eq!(
            b.migrations().steps_for("flash.spinor"),
            a.migrations().steps_for("flash.spinor")
        );
        let saved = b.save().expect("it snapshots");
        a.load(&saved).expect("and the other takes it");
    }
    let e = composed
        .build("megadrive", &[])
        .expect_err("no megadrive")
        .to_string();
    assert!(e.contains("megadrive") && e.contains("`apple1`"), "{e}");
}

/// The listing is in [`ORDER`] — the order the single catalog list had — and
/// not in whatever order the families happen to be composed in, so `rsemu
/// machines`, the browser's picker and the C ABI's indices stay put.
#[test]
fn the_boards_are_listed_in_catalog_order() {
    let listed: Vec<&str> = machines().iter().map(|m| m.name).collect();
    let placed: Vec<usize> = listed
        .iter()
        .map(|n| ORDER.iter().position(|o| o == n).unwrap_or(ORDER.len()))
        .collect();
    assert!(
        placed.windows(2).all(|w| w[0] <= w[1]),
        "out of catalog order: {listed:?}"
    );
}

/// Every name in [`ORDER`] is a board of the full build: a renamed or removed
/// board takes its line with it.
#[cfg(feature = "full")]
#[test]
fn every_ordered_name_is_a_board() {
    for name in ORDER {
        assert!(
            machine(name).is_some(),
            "`{name}` is in ORDER and not a board"
        );
    }
}

#[test]
fn an_unknown_machine_lists_what_there_is() {
    let e = build_catalog("megadrive", &[])
        .expect_err("no megadrive")
        .to_string();
    assert!(e.contains("megadrive"), "{e}");
}

/// The CPU's architectural state, read back out of a snapshot.
///
/// There is no route from a `dyn Device` to a `Mos6502` — `core::device`
/// keeps `Any` out of the supertrait chain deliberately — so the way to
/// see a core's registers from outside is the surface §4.5 already
/// promises: its snapshot chunk. Reading it here doubles as a check that
/// the chunk really is the architectural state, and it pins the layout to
/// the class version so a bump cannot silently change what this decodes.
// Gated on the *core*, but every caller is gated on a machine, so a build
// with `cpu-mos6502` and no board leaves these unused. Enumerating the
// boards in a `cfg` here would go stale the next time one lands, which is
// the same rot the feature sweep itself had.
#[cfg(feature = "cpu-mos6502")]
#[allow(dead_code)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct CpuState {
    a: u8,
    x: u8,
    y: u8,
    s: u8,
    p: u8,
    pc: u16,
    cycles: u64,
    halted: bool,
    reset_pending: bool,
    faults: u64,
    last_fault: u16,
}

#[cfg(feature = "cpu-mos6502")]
#[allow(dead_code)]
fn cpu_state(machine: &Machine, path: &str) -> CpuState {
    use crate::core::state::{Migrations, Source, StateReader};
    let class = &crate::cpu::mos6502::CLASS;
    let bytes = machine.save().expect("a machine saves");
    let reader = StateReader::new(&bytes).expect("well formed");
    let chunk = reader
        .load(path, class.name, class.version, &Migrations::new())
        .expect("a chunk per device, keyed by instance path");
    let mut r = chunk.reader();
    let mut byte = || r.read_u8().expect("the chunk is not truncated");
    let (a, x, y, s, p) = (byte(), byte(), byte(), byte(), byte());
    let pc = r.read_u16().expect("pc");
    let cycles = r.read_u64().expect("cycles");
    let halted = r.read_bool().expect("halted");
    let reset_pending = r.read_bool().expect("reset_pending");
    let _pending_interrupt = r.read_u8().expect("pending");
    let _open_bus = r.read_u8().expect("open bus");
    let faults = r.read_u64().expect("faults");
    let last_fault = r.read_u16().expect("last fault");
    CpuState {
        a,
        x,
        y,
        s,
        p,
        pc,
        cycles,
        halted,
        reset_pending,
        faults,
        last_fault,
    }
}

/// One CPU-visible byte, read the way a debugger would.
#[cfg(feature = "machine-nes")]
fn peek(machine: &Machine, addr: u64) -> u8 {
    use crate::core::space::MemAttrs;
    use crate::core::value::Width;
    machine
        .space("cpubus")
        .expect("cpubus")
        .read(addr, Width::U8, MemAttrs::DEBUG)
        .expect("open bus answers everything") as u8
}

/// The reset vector is fetched from the cartridge and executed from.
///
/// No corpus and no environment variable: the fixture is a generated NROM
/// image whose vector points at `$C000` and whose only instruction is
/// `JMP $C000`, so the CPU's program counter after any amount of running
/// is exactly one known number. That makes this the test that fails when
/// the memory map, the vector fetch or the scheduler wiring breaks —
/// [`a_real_cartridge_boots_and_executes`] then says how far real software
/// gets.
///
/// [`a_real_cartridge_boots_and_executes`]: self::tests::a_real_cartridge_boots_and_executes
#[cfg(feature = "machine-nes")]
#[test]
fn the_reset_vector_is_fetched_and_executed() {
    let mut machine = build_catalog("nes-ntsc", &[("cart", MINIMAL_NROM)]).expect("a minimal cart");

    // NROM-128: 16 KiB of PRG answers at $8000 *and* at $C000, because A14
    // is not connected. Both windows must show the same byte.
    assert_eq!(peek(&machine, 0xfffc), 0x00);
    assert_eq!(peek(&machine, 0xfffd), 0xc0);
    assert_eq!(peek(&machine, 0x8000), 0x4c, "JMP at the low window");
    assert_eq!(peek(&machine, 0xc000), 0x4c, "and at the high one");

    let before = cpu_state(&machine, "cpu");
    assert!(before.reset_pending);

    machine
        .run_for(crate::core::clock::GlobalTime::from_nanos(100_000))
        .expect("runs");

    let after = cpu_state(&machine, "cpu");
    assert!(!after.reset_pending, "the reset sequence ran");
    assert_eq!(
        after.pc, 0xc000,
        "the cpu is not executing the reset vector's target"
    );
    // The reset sequence pushes nothing but decrements S three times, from
    // the power-on 0 — so $FD, and it sets I.
    assert_eq!(after.s, 0xfd);
    assert_ne!(after.p & crate::cpu::mos6502::flags::I, 0);
    assert!(after.cycles >= 7 + 3, "reset plus at least one JMP");
    assert_eq!(after.faults, 0, "every access is answered");

    // 2 KiB of work RAM answers four times over $0000-$1FFF, which is the
    // one thing in this machine the cartridge does not provide.
    machine
        .space("cpubus")
        .expect("cpubus")
        .write(
            0x0003,
            crate::core::value::Width::U8,
            0xa5,
            crate::core::space::MemAttrs::DEFAULT,
        )
        .expect("wram is writable");
    for base in [0x0000u64, 0x0800, 0x1000, 0x1800] {
        assert_eq!(peek(&machine, base + 3), 0xa5, "mirror at {base:#06x}");
    }
}

/// A machine built from a `.machine` file snapshots and restores.
#[cfg(feature = "machine-nes")]
#[test]
fn a_running_nes_round_trips_through_a_snapshot() {
    let mut machine = build_catalog("nes-ntsc", &[("cart", MINIMAL_NROM)]).expect("a minimal cart");
    machine
        .run_for(crate::core::clock::GlobalTime::from_nanos(100_000))
        .expect("runs");
    let saved = machine.save().expect("saves");
    let hash = machine.state_hash().expect("hashes");

    // Into a second machine built from the same description, which is the
    // case that matters: a save state is loaded by a fresh process.
    let mut restored =
        build_catalog("nes-ntsc", &[("cart", MINIMAL_NROM)]).expect("a minimal cart");
    assert_ne!(restored.state_hash().expect("hashes"), hash);
    restored.load(&saved).expect("loads");
    assert_eq!(restored.state_hash().expect("hashes"), hash);
    assert_eq!(cpu_state(&restored, "cpu"), cpu_state(&machine, "cpu"));

    // And it keeps running identically from there — the point of a
    // deterministic snapshot, and what the cycle debt is carried for.
    let span = crate::core::clock::GlobalTime::from_nanos(1_000_000);
    machine.run_for(span).expect("runs");
    restored.run_for(span).expect("runs");
    assert_eq!(
        restored.state_hash().expect("hashes"),
        machine.state_hash().expect("hashes")
    );
}

/// A whole NES boots from a real cartridge and retires instructions.
///
/// The phase-3 milestone in one test: a `.machine` file, a real ROM bound
/// to a media slot, a realized machine, and a 6502 fetching its reset
/// vector out of PRG ROM and executing from it — through the scheduler,
/// the address space and the region tree, with no hand-wiring anywhere.
///
/// Gated on `RSEMU_NES_TEST_ROM`, like every other corpus (`CLAUDE.md`):
/// point it at an iNES image. AccuracyCoin is the one this was written
/// against — MIT, © 2025 Chris Siebert — but any NROM cartridge works.
/// Without the variable the test passes trivially, so `cargo test` offline
/// stays green.
#[cfg(all(feature = "machine-nes", feature = "std"))]
#[test]
fn a_real_cartridge_boots_and_executes() {
    let Ok(path) = std::env::var("RSEMU_NES_TEST_ROM") else {
        println!("SKIP: set RSEMU_NES_TEST_ROM to an iNES image to run this");
        return;
    };
    let image = std::fs::read(&path).expect("RSEMU_NES_TEST_ROM is readable");
    let mut machine = match build_catalog("nes-ntsc", &[("cart", &image)]) {
        Ok(m) => m,
        Err(e) => panic!("{path}: {e}"),
    };

    // The machine came up cold, so the CPU owes a reset sequence and has
    // not fetched anything yet.
    let before = cpu_state(&machine, "cpu");
    assert!(before.reset_pending, "a cold machine owes a reset");
    assert_eq!(before.cycles, 0);

    // The reset vector, as the cartridge holds it. `$FFFC` is inside PRG
    // ROM, so this already proves the cart is mapped where the file says.
    let vector = u16::from(peek(&machine, 0xfffc)) | (u16::from(peek(&machine, 0xfffd)) << 8);
    assert!(
        vector >= 0x8000,
        "a reset vector of {vector:#06x} is not in cartridge space; is the ROM mapped?"
    );

    // A frame's worth of virtual time. Deterministic: the same span always
    // retires the same number of cycles, whatever the host is doing.
    let frame = crate::core::clock::GlobalTime::from_nanos(16_639_267);
    machine.run_for(frame).expect("the machine runs");

    let after = cpu_state(&machine, "cpu");
    let domain = machine
        .device("cpu")
        .and_then(crate::machine::machine::DeviceEntry::domain)
        .expect("the cpu has a clock domain");
    let ticks = machine.clocks().ticks(domain).expect("a tick count");

    println!(
        "nes-ntsc + {path}:\n  \
             reset vector ${vector:04x}\n  \
             {} cpu cycles in one frame ({ticks} domain ticks)\n  \
             {}\n  \
             {} refused access(es){}",
        after.cycles,
        regs_line(&after),
        after.faults,
        if after.faults == 0 {
            ""
        } else {
            " — the memory map has a hole the open-bus policy did not cover"
        },
    );

    assert!(!after.reset_pending, "the reset sequence must have run");
    assert!(
        after.cycles > 20_000,
        "only {} cycles in a frame; the cpu is not running",
        after.cycles
    );
    // The scheduler must not have been overrun or starved: one NTSC frame
    // is 29780.5 CPU cycles, and the debt mechanism keeps the core's own
    // count within one instruction of its domain's.
    assert!(
        after.cycles.abs_diff(ticks) <= 7,
        "cpu counted {} cycles but its domain advanced {ticks}",
        after.cycles
    );
    assert!(
        !after.halted,
        "a JAM opcode froze the core at ${:04x}",
        after.pc
    );
    // Every access is answered: RAM, the cartridge, or the open bus the
    // real console has. A refusal means the address space itself said no.
    assert_eq!(
        after.faults, 0,
        "bus fault at ${:04x} after {} cycles",
        after.last_fault, after.cycles
    );

    // -- and now the part the PPU makes possible -----------------------
    //
    // Two seconds of virtual time is far more than any NES ROM's init
    // needs: AccuracyCoin runs its whole first page of CPU tests and draws
    // its menu well inside one.
    for _ in 0..120 {
        machine.run_for(frame).expect("the machine runs");
    }
    let after = cpu_state(&machine, "cpu");
    let ppu_domain = machine
        .device("ppu")
        .and_then(crate::machine::machine::DeviceEntry::domain)
        .expect("the ppu has a clock domain");
    let dots = machine.clocks().ticks(ppu_domain).expect("a dot count");
    let ticks = machine.clocks().ticks(domain).expect("a tick count");
    println!(
        "  after 121 frames: {} PPU dots, {}\n  \
             {} tiles written to the first nametable",
        dots,
        regs_line(&after),
        nametable_tiles(&machine)
    );

    // Exactly three dots per CPU cycle, forever, by construction: both
    // counters descend from one crystal (`ROADMAP.md` §4.2). If this ever
    // drifts the split-screen effects in half the NES library break.
    assert_eq!(dots, ticks * 3, "the dot clock is not three times the CPU");
    assert_eq!(after.faults, 0, "bus fault at ${:04x}", after.last_fault);
    assert!(
        !after.halted,
        "a JAM opcode froze the core at ${:04x}",
        after.pc
    );

    // The ROM has finished its init, run its tests and drawn a screen.
    // Reaching this needs `$2002` to report vblank at the dot it is read
    // on, `$2006`/`$2007` to reach the nametables through the PPU's own
    // bus, and the NMI to arrive: an unadvanced PPU parks the wait loop at
    // the top of the reset path with a blank screen behind it.
    let tiles = nametable_tiles(&machine);
    assert!(
        tiles > 64,
        "only {tiles} non-blank tiles in the first nametable; the ROM never \
             drew anything"
    );
}

/// How many of the first nametable's 960 tiles are not the blank one.
///
/// Read through the PPU's own address space with debug attributes, so
/// counting them disturbs nothing.
#[cfg(all(feature = "machine-nes", feature = "std"))]
fn nametable_tiles(machine: &Machine) -> usize {
    use crate::core::space::MemAttrs;
    use crate::core::value::Width;
    let space = machine.space("ppubus").expect("ppubus");
    (0..960u64)
        .filter(|i| {
            let tile = space
                .read(0x2000 + i, Width::U8, MemAttrs::DEBUG)
                .unwrap_or(0);
            // `$24` is the blank tile in most ASCII-ish NES tile sets, and
            // `$00` is an unwritten nametable.
            tile != 0x24 && tile != 0x00
        })
        .count()
}

#[cfg(feature = "cpu-mos6502")]
#[allow(dead_code)]
fn regs_line(s: &CpuState) -> alloc::string::String {
    alloc::format!(
        "A:{:02x} X:{:02x} Y:{:02x} P:{:02x} SP:{:02x} PC:{:04x}",
        s.a,
        s.x,
        s.y,
        s.p,
        s.s,
        s.pc
    )
}

/// The whole point of the exercise: vblank is reported and the NMI fires.
///
/// No corpus and no environment variable — the cartridge is generated here,
/// so this runs on every `cargo test` and is the regression gate for
/// sync-on-access end to end (`ROADMAP.md` §4.2). It proves three separate
/// things, and each of them was broken before the PPU could declare itself
/// lazily advanced:
///
/// 1. **`$2002` reports vblank.** The ROM does what every NES game's init
///    does — polls `$2002` until bit 7 goes high, twice. With an unadvanced
///    PPU that loop never ends; with an unmapped one it falls straight
///    through on open bus, which looks like success and is not.
/// 2. **The chip advances with nobody looking at it.** After enabling the
///    NMI the ROM sits in `JMP *` and touches no PPU register ever again.
///    Sync-on-access alone would leave it there forever.
/// 3. **The NMI lands once per frame.** Not twice, which is what a level
///    re-announced at every catch-up boundary would produce, and not never.
#[cfg(feature = "machine-nes")]
#[test]
fn vblank_is_reported_and_the_nmi_fires_once_a_frame() {
    let image = nmi_rom();
    let mut machine = build_catalog("nes-ntsc", &[("cart", &image)]).expect("a cart");
    // Six frames of virtual time. The first is spent in the warm-up
    // lockout, so `$2000` is only accepted from the second.
    let frame = crate::core::clock::GlobalTime::from_nanos(16_639_267);
    for _ in 0..6 {
        machine.run_for(frame).expect("runs");
    }

    assert_eq!(
        peek(&machine, 0x0001),
        1,
        "the vblank wait loop never ended"
    );
    let nmis = peek(&machine, 0x0000);
    // Frame 0 is the lockout, and the two `$2002` wait loops each cost a
    // frame — a poll that lands on the dot the flag would be set on reads
    // it clear and suppresses the set for that whole frame, which is the
    // hardware behaviour the vblank tests exist to pin. So three are
    // certain and six are the ceiling; what the assertion is really about
    // is that the count is neither zero nor doubled.
    assert!(
        (3..=6).contains(&nmis),
        "{nmis} NMIs in six frames; one per vblank is the answer"
    );

    // Another three frames: exactly three more.
    for _ in 0..3 {
        machine.run_for(frame).expect("runs");
    }
    assert_eq!(peek(&machine, 0x0000), nmis + 3);
}

/// A debug access advances nothing (`ROADMAP.md` §15, invariant 5).
///
/// The catch-up hook sits at the top of the PPU's own `MemOps::read`, which
/// is exactly where it would be easiest to move the chip's clock on a
/// monitor read. It must not.
#[cfg(all(feature = "machine-nes", feature = "dev-nes"))]
#[test]
fn a_debug_read_of_2002_advances_no_clock() {
    use crate::core::space::MemAttrs;
    use crate::core::value::Width;

    let mut machine = build_catalog("nes-ntsc", &[("cart", MINIMAL_NROM)]).expect("a cart");
    machine
        .run_for(crate::core::clock::GlobalTime::from_nanos(1_000_000))
        .expect("runs");
    // Catch-up did happen: the chip is standing exactly on its domain's
    // tick. Without that this test would pass vacuously.
    let domain = machine
        .device("ppu")
        .and_then(crate::machine::machine::DeviceEntry::domain)
        .expect("the ppu has a clock domain");
    let before = ppu_dots(&machine);
    assert_eq!(before, machine.clocks().ticks(domain).expect("ticks"));
    assert!(before > 0);

    for _ in 0..64 {
        let _ = peek(&machine, 0x2002);
    }
    assert_eq!(
        ppu_dots(&machine),
        before,
        "a debug read moved the dot clock"
    );

    // A debug *write* to a port with side effects is refused outright,
    // which is the same invariant seen from the other side.
    assert!(
        machine
            .space("cpubus")
            .expect("cpubus")
            .write(0x2000, Width::U8, 0x80, MemAttrs::DEBUG)
            .is_err()
    );
    assert_eq!(ppu_dots(&machine), before);
}

/// The PPU's dot counter, out of its snapshot chunk.
#[cfg(all(feature = "machine-nes", feature = "dev-nes"))]
fn ppu_dots(machine: &Machine) -> u64 {
    use crate::core::state::{Migrations, Source, StateReader};
    let class = &crate::dev::ppu::NES_PPU_CLASS;
    let bytes = machine.save().expect("a machine saves");
    let reader = StateReader::new(&bytes).expect("well formed");
    let chunk = reader
        .load("ppu", class.name, class.version, &Migrations::new())
        .expect("a chunk per device");
    chunk.reader().read_u64().expect("dots come first")
}

/// A cartridge whose init waits for two vblanks, enables the NMI and then
/// does nothing at all — the shape of every NES game's reset path.
///
/// `$00` counts NMIs and `$01` counts completions of the wait loop.
#[cfg(feature = "machine-nes")]
fn nmi_rom() -> alloc::vec::Vec<u8> {
    let mut image = alloc::vec![0u8; 16 + 16384 + 8192];
    image[..4].copy_from_slice(b"NES\x1a");
    image[4] = 1; // 16 KiB of PRG, which answers at $8000 and at $C000
    image[5] = 1; // 8 KiB of CHR
    let prg = &mut image[16..16 + 16384];
    let code: &[u8] = &[
        0x78, // $C000  SEI
        0xad, 0x02, 0x20, // $C001  LDA $2002   reset the address latch
        0xad, 0x02, 0x20, // $C004  LDA $2002
        0x10, 0xfb, //       $C007  BPL $C004   wait for vblank
        0xad, 0x02, 0x20, // $C009  LDA $2002
        0x10, 0xfb, //       $C00C  BPL $C009   and again
        0xee, 0x01, 0x00, // $C00E  INC $0001   the wait loop ended
        0xa9, 0x80, //       $C011  LDA #$80
        0x8d, 0x00, 0x20, // $C013  STA $2000   enable the NMI
        0x4c, 0x16, 0xc0, // $C016  JMP $C016   and never look again
    ];
    prg[..code.len()].copy_from_slice(code);
    // The handler, at $C020: count it and return. It deliberately does not
    // read $2002 — the request stays asserted for the whole of vblank, and
    // the CPU's edge latch is what must keep that from firing twice.
    prg[0x20..0x23].copy_from_slice(&[0xe6, 0x00, 0x40]); // INC $00 ; RTI
    // NMI $C020, RESET $C000, IRQ $C020.
    prg[0x3ffa..0x4000].copy_from_slice(&[0x20, 0xc0, 0x00, 0xc0, 0x20, 0xc0]);
    image
}

/// Something plausible to bind to a media slot, so the catalog can be
/// realized without a corpus.
/// An ST31H320 user flash: erased up to the entry point, then `b .`.
#[cfg(feature = "machine-st31h320")]
static ST31_FLASH: [u8; 0x102] = {
    let mut f = [0xff; 0x102];
    f[0x100] = 0xfe;
    f[0x101] = 0xe7;
    f
};

fn fixture(machine: &str, slot: &str) -> &'static [u8] {
    match (machine, slot) {
        // Three machines take a slot called `cart` and they are not the
        // same kind of cartridge at all, which is why this is keyed by both.
        #[cfg(feature = "machine-gameboy")]
        ("gameboy", "cart") => minimal_gb(),
        // Four bytes are a whole LoROM image: they mirror through every
        // bank, so the reset vector at $00FFFC reads bytes 0-1 ($8002)
        // and $8002 holds `BRA -2`. `tests/snes_board.rs` has the
        // programs that do something.
        #[cfg(feature = "machine-snes")]
        ("snes-ntsc" | "snes-pal", "cart") => &[0x02, 0x80, 0x80, 0xFE],
        (_, "cart") => MINIMAL_NROM,
        // Each board's default monitor: rsemu's own, committed precisely so
        // that this needs no download and no licence question. The two are
        // different sizes — a 256-byte PROM socket against a 32 KiB EEPROM
        // — so the slot name alone does not decide it.
        #[cfg(feature = "machine-apple1")]
        ("apple1", "rom") => crate::dev::apple1::RSMON,
        #[cfg(feature = "machine-beneater")]
        ("beneater-6502", "rom") => crate::dev::wdc::RSMON_IMAGE,
        // A firmware image that fits in eight bytes: `wfi` then a branch
        // back to it, so the catalog's "every shipped machine realizes"
        // check needs no download and no toolchain. `dev::riscv::tests`
        // supplies the programs that actually do something.
        #[cfg(feature = "machine-riscv-virt")]
        ("riscv-virt" | "riscv-virt-smp", "firmware") => {
            &[0x73, 0x00, 0x50, 0x10, 0x6f, 0xf0, 0xdf, 0xff]
        }
        // Both NOR banks come up erased when nothing is put in them, which
        // is a board with blank parts soldered on — the state a factory
        // ships and the state a UEFI build initialises for itself.
        #[cfg(feature = "machine-riscv-virt")]
        ("riscv-virt" | "riscv-virt-smp", "flash0" | "flash1") => &[],
        // No ramdisk, which is what a bare-metal or disk-rooted boot has.
        // The `initrd` loader writes nothing for an empty image and the
        // boot ROM leaves `/chosen` without the two `linux,initrd-*`
        // properties, so a machine with this slot unbound is the machine
        // that existed before the slot did.
        #[cfg(feature = "machine-riscv-virt")]
        ("riscv-virt" | "riscv-virt-smp", "initrd") => &[],
        // And no disk image, which leaves the `size` in the machine file
        // to supply a blank one — a board with an unwritten disk in it.
        #[cfg(feature = "machine-riscv-virt")]
        ("riscv-virt" | "riscv-virt-smp", "disk") => &[],
        // The board's own demo: it configures the panel over SPI, paints a
        // gradient and enables the scanout engine. Assembled at compile
        // time by `dev::lcd::demo`, so it needs no toolchain either.
        #[cfg(feature = "machine-spi-panel")]
        ("spi-panel", "firmware") => crate::dev::lcd::demo::PANEL_DEMO,
        #[cfg(feature = "machine-spi-flash")]
        ("spi-flash", "firmware") => crate::dev::stm32::demo::SPI_FLASH_DEMO,
        // `B .` — the A64 branch-to-self, which is the whole four-byte
        // program needed to prove the board realizes and the core fetches.
        // `tests/a64_mini_board.rs` supplies the one that does something.
        #[cfg(feature = "machine-a64-mini")]
        ("a64-mini", "firmware") => &[0x00, 0x00, 0x00, 0x14],
        // `B .` — the ARM branch-to-self, which is the whole four-byte
        // program needed to prove the board realizes and the core fetches.
        // `tests/arm926_board.rs` supplies the one that does something.
        #[cfg(feature = "machine-arm926")]
        ("arm926", "firmware") => &[0xfe, 0xff, 0xff, 0xea],
        // `B .` loaded at 0x8000 and entered through the hand-off's stub:
        // a Pi with no card and the smallest kernel.img there is.
        // `tests/raspi0_board.rs` has the programs that do something.
        #[cfg(feature = "machine-raspi0")]
        ("raspi0", "kernel") => &[0xfe, 0xff, 0xff, 0xea],
        #[cfg(feature = "machine-seedsigner")]
        ("seedsigner", "kernel") => &[0xfe, 0xff, 0xff, 0xea],
        // A blank flash: the boot finds no app image and leaves the cores
        // at the stand-in ROM's reset vector, which parks. No ROM image,
        // which is the board this repository can ship. `tests/
        // esp32_board.rs` builds the app images that do something.
        #[cfg(feature = "machine-esp32")]
        ("esp32", "flash" | "rom" | "rom-data") => &[],
        #[cfg(feature = "machine-esp32s3")]
        ("esp32s3", "flash" | "rom") => &[],
        // The same `B .` at the reset vector: the real image is a dump of
        // a proprietary NOR, which nothing in this tree may carry.
        #[cfg(feature = "machine-alphard-navi")]
        ("alphard-navi", "flash") => &[0xfe, 0xff, 0xff, 0xea],
        // No KWI: the board boots its flash, which is the case the flash
        // fixture above exercises. `navi::kwiboot`'s own tests build a
        // synthetic KWI; a real one is a proprietary map-card file.
        #[cfg(feature = "machine-alphard-navi")]
        ("alphard-navi", "kwi") => &[],
        // The smallest thing `arm.loader`'s `format = "arm64"` accepts: a
        // 64-byte AArch64 `Image` header whose `code0` branches over it,
        // and `B .` on the far side. A bare `B .` would be *refused* here
        // rather than loaded, which is the point — this board checks the
        // header, and the check is what stops a `vmlinuz` being entered at
        // its gzip magic. `tests/a64_linux.rs` supplies a real kernel,
        // behind `RSEMU_ARM64_KERNEL`.
        #[cfg(feature = "machine-arm64-virt")]
        ("arm64-virt" | "arm64-virt-smp", "kernel") => &[
            0x10, 0x00, 0x00, 0x14, // code0: b .+0x40, over the header
            0x00, 0x00, 0x00, 0x00, // code1
            0, 0, 0, 0, 0, 0, 0, 0, // text_offset: 0, a relocatable kernel
            0x00, 0x10, 0, 0, 0, 0, 0, 0, // image_size: 4 KiB
            0, 0, 0, 0, 0, 0, 0, 0, // flags: little-endian, 4 KiB pages
            0, 0, 0, 0, 0, 0, 0, 0, // res2
            0, 0, 0, 0, 0, 0, 0, 0, // res3
            0, 0, 0, 0, 0, 0, 0, 0, // res4
            0x41, 0x52, 0x4d, 0x64, // magic: "ARM\x64"
            0, 0, 0, 0, // res5
            0x00, 0x00, 0x00, 0x14, // b .
        ],
        // No ramdisk, which is what a bare-metal boot has: the `initrd`
        // loader writes nothing for an empty image and the boot ROM leaves
        // `/chosen` without the two `linux,initrd-*` properties.
        #[cfg(feature = "machine-arm64-virt")]
        ("arm64-virt" | "arm64-virt-smp", "initrd") => &[],
        // And no disk image, which leaves the `size` in the machine file
        // to supply a blank one — a board with an unwritten disk in it.
        #[cfg(feature = "machine-arm64-virt")]
        ("arm64-virt" | "arm64-virt-smp", "disk") => &[],
        // The two words a Cortex-M4 fetches out of reset — an initial
        // stack pointer at the top of SRAM and a reset vector, with bit 0
        // set because there is no ARM state to interwork to — followed by
        // `B .`, the two-byte branch to itself at 0x08. Everything needed
        // to prove the board realizes and the core fetches; the program
        // that does something is in `tests/stm32f407_board.rs`.
        #[cfg(feature = "machine-stm32f407")]
        ("stm32f407", "firmware") => &[
            0x00, 0x00, 0x02, 0x20, // SP = 0x20020000, the top of SRAM2
            0x09, 0x00, 0x00, 0x00, // PC = 0x00000008 | 1
            0xfe, 0xe7, // b .
        ],
        // The F427 boots the same way; its stack is the top of SRAM3.
        // `tests/stm32f427_board.rs` has the programs that do something.
        #[cfg(feature = "machine-stm32f427")]
        ("stm32f427", "firmware") => &[
            0x00, 0x00, 0x03, 0x20, // SP = 0x20030000, the top of SRAM3
            0x09, 0x00, 0x00, 0x00, // PC = 0x00000008 | 1
            0xfe, 0xe7, // b .
        ],
        // The F469's SRAM3 tops out at 0x20050000.
        // `tests/stm32f469_board.rs` has the programs that do something.
        #[cfg(feature = "machine-stm32f469")]
        ("stm32f469", "firmware") => &[
            0x00, 0x00, 0x05, 0x20, // SP = 0x20050000, the top of SRAM3
            0x09, 0x00, 0x00, 0x00, // PC = 0x00000008 | 1
            0xfe, 0xe7, // b .
        ],
        // The same three things for a U5, at the address the core boots
        // through: `VTOR` resets to 0x08000000, where the flash image is
        // loaded, and nothing is mapped at zero. The stack is the top of
        // SRAM1. `tests/stm32u5_board.rs` has the program that does
        // something.
        #[cfg(feature = "machine-stm32u575")]
        ("stm32u575" | "stm32u585", "firmware") => &[
            0x00, 0x00, 0x03, 0x20, // SP = 0x20030000, the top of SRAM1
            0x09, 0x00, 0x00, 0x08, // PC = 0x08000008 | 1
            0xfe, 0xe7, // b .
        ],
        // With TrustZone on, the core resets Secure through SECBOOTADD0,
        // the flash's Secure alias, and its stack is SRAM1's Secure alias
        // (every block of which resets Secure and privileged).
        // `tests/stm32u5_trustzone.rs` has the programs that do something;
        // `tests/stm32u5g9_board.rs` the U5G9's.
        #[cfg(feature = "machine-stm32u585-tz")]
        ("stm32u585-tz" | "stm32u5g9-tz", "firmware") => &[
            0x00, 0x00, 0x03, 0x30, // SP = 0x30030000, SRAM1's Secure top
            0x09, 0x00, 0x00, 0x0c, // PC = 0x0C000008 | 1
            0xfe, 0xe7, // b .
        ],
        // The same for a WB, which boots through the alias at zero onto
        // flash like an F4; the stack is the top of the smaller part's
        // SRAM1 (32 KiB on a WB35).
        #[cfg(feature = "machine-stm32wb55")]
        ("stm32wb55" | "stm32wb35", "firmware") => &[
            0x00, 0x80, 0x00, 0x20, // SP = 0x20008000
            0x09, 0x00, 0x00, 0x08, // PC = 0x08000008 | 1
            0xfe, 0xe7, // b .
        ],
        // And for an L476, which boots through the alias at zero like the
        // WB; the stack is the top of SRAM1's 96 KiB.
        // `tests/stm32l4_board.rs` has the programs that do something.
        // And for an F205, which boots through the alias at zero like an
        // F4; the stack is the top of SRAM2, which abuts SRAM1's 112 KiB.
        // `tests/stm32f205_board.rs` has the programs that do something.
        #[cfg(feature = "machine-stm32f205")]
        ("stm32f205", "firmware") => &[
            0x00, 0x00, 0x02, 0x20, // SP = 0x20020000
            0x09, 0x00, 0x00, 0x08, // PC = 0x08000008 | 1
            0xfe, 0xe7, // b .
        ],
        #[cfg(feature = "machine-stm32l476")]
        ("stm32l476", "firmware") => &[
            0x00, 0x80, 0x01, 0x20, // SP = 0x20018000
            0x09, 0x00, 0x00, 0x08, // PC = 0x08000008 | 1
            0xfe, 0xe7, // b .
        ],
        // A C011 boots through the alias at zero too; the stack is the
        // top of its 6 KiB of SRAM. `tests/stm32c0_board.rs` has the
        // programs that do something.
        #[cfg(feature = "machine-stm32c011")]
        ("stm32c011", "firmware") => &[
            0x00, 0x18, 0x00, 0x20, // SP = 0x20001800
            0x09, 0x00, 0x00, 0x08, // PC = 0x08000008 | 1
            0xfe, 0xe7, // b .
        ],
        // An F042 boots through the alias at zero as well, with its stack
        // at the top of its 6 KiB of SRAM. `tests/stm32f042_board.rs` has
        // the programs that do something.
        #[cfg(feature = "machine-stm32f042")]
        ("stm32f042", "firmware") => &[
            0x00, 0x18, 0x00, 0x20, // SP = 0x20001800
            0x09, 0x00, 0x00, 0x08, // PC = 0x08000008 | 1
            0xfe, 0xe7, // b .
        ],
        // An L496 the same way, its stack at the top of SRAM1's 256 KiB.
        // `tests/stm32l496_board.rs` has the programs that do something.
        #[cfg(feature = "machine-stm32l496")]
        ("stm32l496", "firmware") => &[
            0x00, 0x00, 0x04, 0x20, // SP = 0x20040000
            0x09, 0x00, 0x00, 0x08, // PC = 0x08000008 | 1
            0xfe, 0xe7, // b .
        ],
        // And for an H743, which boots through `VTOR` = 0x08000000 like a
        // U5, with the ITCM at zero; the stack is the top of the DTCM.
        // `tests/stm32h743_board.rs` has the programs that do something.
        #[cfg(feature = "machine-stm32h743")]
        ("stm32h743", "firmware") => &[
            0x00, 0x00, 0x02, 0x20, // SP = 0x20020000
            0x09, 0x00, 0x00, 0x08, // PC = 0x08000008 | 1
            0xfe, 0xe7, // b .
        ],
        // The H753 is the same board with the crypto blocks;
        // `tests/stm32h753_board.rs` drives them.
        #[cfg(feature = "machine-stm32h753")]
        ("stm32h753", "firmware") => &[
            0x00, 0x00, 0x02, 0x20, // SP = 0x20020000
            0x09, 0x00, 0x00, 0x08, // PC = 0x08000008 | 1
            0xfe, 0xe7, // b .
        ],
        // The H747 and H757 boot their M7 through `BOOT_CM7_ADD0` =
        // 0x0800 as the H743 does; `tests/stm32h747_board.rs` drives them.
        #[cfg(feature = "machine-stm32h747")]
        ("stm32h747", "firmware") => &[
            0x00, 0x00, 0x02, 0x20, // SP = 0x20020000
            0x09, 0x00, 0x00, 0x08, // PC = 0x08000008 | 1
            0xfe, 0xe7, // b .
        ],
        #[cfg(feature = "machine-stm32h757")]
        ("stm32h757", "firmware") => &[
            0x00, 0x00, 0x02, 0x20, // SP = 0x20020000
            0x09, 0x00, 0x00, 0x08, // PC = 0x08000008 | 1
            0xfe, 0xe7, // b .
        ],
        // An L4S5 too, its stack at the top of SRAM1's 192 KiB.
        // `tests/stm32l4s5_board.rs` has the programs that do something.
        #[cfg(feature = "machine-stm32l4s5")]
        ("stm32l4s5", "firmware") => &[
            0x00, 0x00, 0x03, 0x20, // SP = 0x20030000
            0x09, 0x00, 0x00, 0x08, // PC = 0x08000008 | 1
            0xfe, 0xe7, // b .
        ],
        // An nRF52 boots straight from flash at zero; the stack is the
        // top of the 52832's 64 KiB of RAM, which the 52840 has too.
        // `tests/nrf52_board.rs` has the programs that do something.
        #[cfg(any(feature = "machine-nrf52832", feature = "machine-nrf52840"))]
        ("nrf52832" | "nrf52840", "firmware") => &[
            0x00, 0x00, 0x01, 0x20, // SP = 0x20010000
            0x09, 0x00, 0x00, 0x00, // PC = 0x00000008 | 1
            0xfe, 0xe7, // b .
        ],
        // A SAM D51 boots straight from flash at zero; the stack is the
        // top of its 256 KiB of SRAM. `tests/samd51_board.rs` has the
        // programs that do something.
        #[cfg(feature = "machine-samd51j20a")]
        ("samd51j20a" | "bitbox02", "firmware") => &[
            0x00, 0x00, 0x04, 0x20, // SP = 0x20040000
            0x09, 0x00, 0x00, 0x00, // PC = 0x00000008 | 1
            0xfe, 0xe7, // b .
        ],
        // An RP2350 boots a mask ROM at zero. The real one is not ours to
        // ship, so this is a vector table and `b .` standing in for it,
        // and a blank flash. `tests/rp2350_sdk.rs` runs the real ROM.
        #[cfg(feature = "machine-rp2350a")]
        ("rp2350a", "bootrom") => &[
            0x00, 0x20, 0x08, 0x20, // SP = 0x20082000, the top of SRAM
            0x09, 0x00, 0x00, 0x00, // PC = 0x00000008 | 1
            0xfe, 0xe7, // b .
        ],
        #[cfg(feature = "machine-rp2350a")]
        ("rp2350a", "firmware") => &[],
        // The ST31H320's boot stand-in enters user flash at 0x100: an
        // erased header, then `b .`. The ROM and the system area are
        // optional, and an empty image is no image: both have stand-ins.
        // `tests/st31h320_board.rs` has the programs that do something.
        #[cfg(feature = "machine-st31h320")]
        ("st31h320", "st31-flash") => &ST31_FLASH,
        #[cfg(feature = "machine-st31h320")]
        ("st31h320", "st31-rom" | "st31-sys") => &[],
        // The Hazard3 pair resets to 0x7dfc, the last word of the ROM's
        // RISC-V half. With no ROM that is a fetch of nothing, an
        // illegal instruction, and a trap to `mtvec` — more of the same —
        // which is all it takes to prove the board realizes and both
        // harts run. `tests/rp2350_riscv.rs` runs the real ROM.
        #[cfg(feature = "machine-rp2350a-riscv")]
        ("rp2350a-riscv", "bootrom" | "firmware") => &[],
        // A K210 with neither an application nor a flash image: the ROM
        // finds a blank flash and parks both harts, which is enough to
        // prove the board realizes. `tests/k210_board.rs` boots firmware.
        #[cfg(feature = "machine-k210")]
        ("k210" | "k210-soc", "firmware" | "flash") => &[],
        #[cfg(feature = "machine-m5stickv")]
        ("m5stickv", "firmware" | "flash") => &[],
        #[cfg(feature = "machine-maix-amigo")]
        ("maix-amigo", "firmware" | "flash") => &[],
        // `jal x0, 0` — the RV32 jump-to-itself, which is the whole
        // four-byte program needed to prove the board realizes and the hart
        // fetches. `tests/usb_msd.rs` supplies the one that enumerates a
        // disk and moves a sector.
        #[cfg(feature = "machine-usb-mini")]
        ("usb-mini", "firmware") => &[0x6f, 0x00, 0x00, 0x00],
        // No default disk contents, which leaves the `capacity` in the
        // machine file to supply a blank one — exactly as `nvme-mini` and
        // `ahci-mini` get, and a run that means something else says
        // `--drive usb0=disk.img`.
        #[cfg(feature = "machine-usb-mini")]
        ("usb-mini", "usb0") => &[],
        // The same four bytes and the same reasoning for the xHCI board: it
        // realizes and the hart fetches with them, and the driver that
        // enumerates a disk over rings lives in `tests/usb_xhci.rs`.
        #[cfg(feature = "machine-hub-mini")]
        ("hub-mini", "firmware") => &[0x6f, 0x00, 0x00, 0x00],
        #[cfg(feature = "machine-hub-mini")]
        ("hub-mini", "usb0") => &[],
        #[cfg(feature = "machine-xhci-mini")]
        ("xhci-mini", "firmware") => &[0x6f, 0x00, 0x00, 0x00],
        #[cfg(feature = "machine-xhci-mini")]
        ("xhci-mini", "usb0") => &[],
        // `JR -2` — the Z80 branch-to-self, which is the whole two-byte
        // program needed to prove the board realizes and the core fetches.
        // `tests/z80_mini_board.rs` supplies the one that does something.
        #[cfg(feature = "machine-z80-mini")]
        ("z80-mini", "firmware") => &[0x18, 0xfe],
        // The same two bytes, for the same reason: this board realizes and
        // fetches with them, and the driver that actually talks to the
        // NE2000 lives in `tests/ne2000_board.rs`.
        #[cfg(feature = "machine-ne2k-mini")]
        ("ne2k-mini", "firmware") => &[0x18, 0xfe],
        // No default namespace contents, which leaves the `disk` size in
        // the machine file to supply a blank one — a board with an
        // unwritten drive in it, exactly as `riscv-virt` gets.
        #[cfg(feature = "machine-nvme-mini")]
        ("nvme-mini", "nvme0") => &[],
        // The same, and for the same reason: the `disk` size in the machine
        // file supplies a blank drive, and a run that means something else
        // says `--drive sata0=disk.img`.
        #[cfg(feature = "machine-ahci-mini")]
        ("ahci-mini", "sata0") => &[],
        // The two longwords a 68000 fetches out of reset — a stack pointer
        // at the top of the board's RAM and a program counter at $000008 —
        // followed by `BRA .-0`, the two-byte branch to itself. Everything
        // needed to prove the board realizes and the core fetches; the
        // program that does something is in `tests/m68k_mini_board.rs`.
        // `j .` and its delay slot — the MIPS branch to itself, which is
        // two words rather than one because every transfer of control on
        // this architecture drags the instruction after it along. The
        // target field is 0xbfc00000 >> 2, masked to 26 bits; the top four
        // bits of the address come from the delay slot's program counter.
        // Everything needed to prove the board realizes and the core
        // fetches out of kseg1; the program that does something is in
        // `tests/mips_mini_board.rs`.
        #[cfg(feature = "machine-mips-mini")]
        ("mips-mini", "firmware") => &[
            0x00, 0x00, 0xf0, 0x0b, // j 0xbfc00000
            0x00, 0x00, 0x00, 0x00, // nop, in the delay slot
        ],
        // The same three things for the Amiga, out of the `OVL` overlay
        // rather than out of a ROM mapped at zero: at reset the Kickstart
        // socket is what answers at $000000, so the two reset longwords
        // are the first eight bytes of the *ROM image*. The stack pointer
        // is the top of the default 512 KiB of chip RAM.
        // `tests/amiga_a500_board.rs` is where the overlay is made to
        // flip and the custom register space is made to answer.
        // The same three things for a Macintosh, out of the overlay rather
        // than out of a ROM mapped at zero: at reset the ROM socket is
        // what answers at $000000, so the two reset longwords are the
        // first eight bytes of the *ROM image*. The stack pointer is the
        // top of the default 1 MiB of RAM. `tests/mac_plus_board.rs` is
        // where the overlay is made to flip and the VIA made to answer;
        // `tests/mac_plus.rs` boots the user's own ROM.
        #[cfg(feature = "machine-mac-plus")]
        ("mac-plus", "macrom") => &[
            0x00, 0x10, 0x00, 0x00, // SSP = $00100000
            0x00, 0x00, 0x00, 0x08, // PC  = $00000008
            0x60, 0xfe, // BRA .
        ],
        // And the Classic's, whose stack pointer is the top of its default
        // 1 MiB. `tests/mac_classic.rs` assembles the board around it and
        // checks that every chip answers where a real ROM was measured to
        // look for it, then boots the user's own ROM on it.
        #[cfg(feature = "machine-mac-classic")]
        ("mac-classic", "macrom") => &[
            0x00, 0x10, 0x00, 0x00, // SSP = $00100000
            0x00, 0x00, 0x00, 0x08, // PC  = $00000008
            0x60, 0xfe, // BRA .
        ],
        #[cfg(feature = "machine-amiga-a500")]
        ("amiga-a500", "kickstart") => &[
            0x00, 0x08, 0x00, 0x00, // SSP = $00080000
            0x00, 0x00, 0x00, 0x08, // PC  = $00000008
            0x60, 0xfe, // BRA .
        ],
        // The same, on the A600, whose stack pointer is the top of its
        // 1 MiB of chip RAM. `tests/amiga_a600_board.rs` is where Gayle is
        // exercised.
        #[cfg(feature = "machine-amiga-a600")]
        ("amiga-a600", "kickstart") => &[
            0x00, 0x10, 0x00, 0x00, // SSP = $00100000
            0x00, 0x00, 0x00, 0x08, // PC  = $00000008
            0x60, 0xfe, // BRA .
        ],
        // The same, on the A1200, whose stack pointer is the top of its
        // 2 MiB of chip RAM. `tests/amiga_a1200.rs` boots the user's ROM
        // on it; `tests/amiga_alice.rs` drives the chip set without one.
        // The same, on the A3000, whose stack pointer is the top of its
        // 2 MiB of chip RAM. `tests/amiga_a3000_board.rs` drives its SCSI
        // port without a ROM; `tests/amiga_a3000.rs` boots the user's.
        #[cfg(feature = "machine-amiga-a3000")]
        ("amiga-a3000", "kickstart") => &[
            0x00, 0x20, 0x00, 0x00, // SSP = $00200000
            0x00, 0x00, 0x00, 0x08, // PC  = $00000008
            0x60, 0xfe, // BRA .
        ],
        // The same, on the A4000, whose stack pointer is the top of its
        // 2 MiB of chip RAM. `tests/amiga_a4000_board.rs` drives its IDE
        // port without a ROM; `tests/amiga_a4000.rs` boots the user's.
        #[cfg(feature = "machine-amiga-a4000")]
        ("amiga-a4000", "kickstart") => &[
            0x00, 0x20, 0x00, 0x00, // SSP = $00200000
            0x00, 0x00, 0x00, 0x08, // PC  = $00000008
            0x60, 0xfe, // BRA .
        ],
        // And on the A4000T, which is that board with a SCSI I/O processor
        // on it. `tests/amiga_a4000t_board.rs` drives that processor
        // without a ROM; `tests/amiga_a4000t.rs` boots the user's.
        #[cfg(feature = "machine-amiga-a4000t")]
        ("amiga-a4000t", "kickstart") => &[
            0x00, 0x20, 0x00, 0x00, // SSP = $00200000
            0x00, 0x00, 0x00, 0x08, // PC  = $00000008
            0x60, 0xfe, // BRA .
        ],
        #[cfg(feature = "machine-amiga-a1200")]
        ("amiga-a1200", "kickstart") => &[
            0x00, 0x20, 0x00, 0x00, // SSP = $00200000
            0x00, 0x00, 0x00, 0x08, // PC  = $00000008
            0x60, 0xfe, // BRA .
        ],
        // The same, on the CD32, whose 2 MiB of chip RAM is soldered.
        // `tests/amiga_cd32.rs` boots the user's two-part CD32 ROM on it.
        #[cfg(feature = "machine-amiga-cd32")]
        ("amiga-cd32", "kickstart") => &[
            0x00, 0x20, 0x00, 0x00, // SSP = $00200000
            0x00, 0x00, 0x00, 0x08, // PC  = $00000008
            0x60, 0xfe, // BRA .
        ],
        // The same, with the stack at the top of the 500+'s 1 MiB.
        // `tests/amiga_a500plus.rs` runs real programs on it.
        #[cfg(feature = "machine-amiga-a500plus")]
        ("amiga-a500plus", "kickstart") => &[
            0x00, 0x10, 0x00, 0x00, // SSP = $00100000
            0x00, 0x00, 0x00, 0x08, // PC  = $00000008
            0x60, 0xfe, // BRA .
        ],
        #[cfg(feature = "machine-m68k-mini")]
        ("m68k-mini", "firmware") => &[
            0x00, 0x20, 0x00, 0x00, // SSP = $00200000
            0x00, 0x00, 0x00, 0x08, // PC  = $00000008
            0x60, 0xfe, // BRA .
        ],
        // No firmware is shipped for the PC and none ever will be, so what
        // this board gets is the right *shape*: a socket-sized image of
        // zeroes, which realizes and executes open bus. `tests/pc_at_board`
        // is where the board is actually exercised.
        #[cfg(feature = "machine-pc-at")]
        ("pc-at", "bios") => blank(128 * 1024),
        #[cfg(feature = "machine-pc-at")]
        ("pc-at", "vgabios") => blank(32 * 1024),
        #[cfg(feature = "machine-pc-at")]
        ("pc-at", "floppy") => blank(1_474_560),
        // Both IDE bays empty, which is what no bytes bound means: a PC
        // with no hard disk is an ordinary PC, and a drive would cost this
        // test its whole capacity in host memory. `tests/pc_at_ide` is
        // where a populated bay is exercised.
        #[cfg(feature = "machine-pc-at")]
        ("pc-at", "hd0" | "hd1") => &[],
        // And no disc in the CD-ROM drive, which is an open tray rather
        // than an absent drive: the guest finds the drive and is told
        // `MEDIUM NOT PRESENT`. `tests/pc_at_cdrom` puts an ISO in it.
        #[cfg(feature = "machine-pc-at")]
        ("pc-at", "cdrom") => &[],
        // The two-processor board takes the same sockets, for the same
        // reasons: it is `pc-at` with a second processor on it.
        #[cfg(feature = "machine-pc-at-smp")]
        ("pc-at-smp", "bios") => blank(128 * 1024),
        #[cfg(feature = "machine-pc-at-smp")]
        ("pc-at-smp", "vgabios") => blank(32 * 1024),
        #[cfg(feature = "machine-pc-at-smp")]
        ("pc-at-smp", "floppy") => blank(1_474_560),
        #[cfg(feature = "machine-pc-at-smp")]
        ("pc-at-smp", "hd0" | "hd1") => &[],
        #[cfg(feature = "machine-pc-at-smp")]
        ("pc-at-smp", "cdrom") => &[],
        #[cfg(feature = "machine-pc-apic")]
        ("pc-apic", "bios") => blank(128 * 1024),
        // The q35 board's BIOS socket is 64 KiB rather than `pc-at`'s 128,
        // because 0xe0000-0xeffff is where its ACPI tables go.
        #[cfg(feature = "machine-q35")]
        ("q35", "bios") => blank(64 * 1024),
        #[cfg(feature = "machine-q35")]
        ("q35", "vgabios") => blank(32 * 1024),
        #[cfg(feature = "machine-q35")]
        ("q35", "hd0" | "hd1") => &[],
        #[cfg(feature = "machine-q35")]
        ("q35", "cdrom") => &[],
        // No kernel and no ramdisk. An unbound `kernel` slot is a machine
        // with nothing to boot, which the loader treats as nothing to do
        // rather than as an error — so this proves the board realizes
        // without a 12 MiB fixture nobody could commit. `tests/pc64_linux`
        // is where a real one runs, behind `RSEMU_KERNEL`.
        #[cfg(feature = "machine-pc64")]
        ("pc64", "kernel" | "initrd") => &[],
        // The same, and an empty namespace image: the `disk` parameter
        // gives the controller its capacity, so a board with no bytes
        // bound still has a drive on it. `tests/q35_linux` is where a real
        // image goes, behind `RSEMU_DISK`.
        #[cfg(feature = "machine-q35-linux")]
        ("q35-linux", "kernel" | "initrd" | "nvme0") => &[],
        // The two-processor board takes the same three sockets, for the
        // same reasons: it is `q35-linux` with a second processor on it.
        #[cfg(feature = "machine-q35-linux-smp")]
        ("q35-linux-smp", "kernel" | "initrd" | "nvme0") => &[],
        // Two blank NOR banks and an empty namespace. A `flash.cfi` with no
        // image is an erased part, which is a board with the sockets
        // stuffed and nothing programmed into them — so this proves the
        // board realizes without a 2 MiB firmware nobody could commit — and
        // `disk` gives the NVMe controller its capacity with no bytes
        // bound. `tests/q35_uefi` is where a real firmware and a real disk
        // run, behind `RSEMU_OVMF_CODE` and `RSEMU_OVMF_DISK`.
        #[cfg(feature = "machine-q35-uefi")]
        ("q35-uefi", "flash0" | "flash1" | "nvme0") => &[],
        // An empty internal drive, which is what `rsemu run` and the wasm
        // front end bind when nobody names a disk: an A500 at the
        // insert-disk screen. `tests/amiga_adf.rs` puts a disk in it.
        #[cfg(feature = "machine-amiga-a500")]
        ("amiga-a500", "df0") => &[],
        // An empty extended-ROM window, which is the board without one:
        // only AROS brings a second ROM half.
        #[cfg(feature = "machine-amiga-a500")]
        ("amiga-a500", "ext") => &[],
        // An A600 with neither drive filled: no bytes is an empty IDE bay
        // and an empty DF0, the insert-disk screen.
        #[cfg(feature = "machine-amiga-a600")]
        ("amiga-a600", "hd0" | "df0") => &[],
        // An A1200 with neither drive filled, for the same reason.
        #[cfg(feature = "machine-amiga-a1200")]
        ("amiga-a1200", "hd0" | "df0") => &[],
        // An A3000 with neither drive filled: no bytes on `hd0` is an
        // empty SCSI address, which is the machine with its disk removed.
        #[cfg(feature = "machine-amiga-a3000")]
        ("amiga-a3000", "hd0" | "df0") => &[],
        // An A4000 with neither drive filled: no bytes on `hd0` is an
        // empty IDE bay, which is the machine with its disk taken out.
        #[cfg(feature = "machine-amiga-a4000")]
        ("amiga-a4000", "hd0" | "df0") => &[],
        // An A4000T with none of its three drives filled: no bytes on
        // `scsi0` is an empty cable address, on `hd0` an empty IDE bay, and
        // the board realizes with both ports fitted and nothing on them.
        #[cfg(feature = "machine-amiga-a4000t")]
        ("amiga-a4000t", "scsi0" | "hd0" | "df0") => &[],
        // A CD32 with no disc in the tray and no second ROM half: the
        // boot screen, which is what the machine does on its own. The
        // `ext` socket is a slot rather than a second image of the
        // Kickstart because the two halves are two parts on the board.
        #[cfg(feature = "machine-amiga-cd32")]
        ("amiga-cd32", "cd0" | "ext") => &[],
        // The 500+'s drive, empty for the same reason.
        #[cfg(feature = "machine-amiga-a500plus")]
        ("amiga-a500plus", "df0") => &[],
        // And the Plus's, which is the state a Macintosh draws a picture
        // for: an 800K image would be 819,200 bytes of fixture to say
        // nothing this needs said. `hd0` is the SCSI cable and the same
        // claim about it — no bytes is an address nobody answers at, which
        // is a Plus with nothing plugged into the port on the back.
        #[cfg(feature = "machine-mac-plus")]
        ("mac-plus", "floppy" | "hd0") => &[],
        // And the Classic's, for the same reason.
        #[cfg(feature = "machine-mac-classic")]
        ("mac-classic", "floppy") => &[],
        (m, other) => panic!("no fixture for `{m}`'s media slot `{other}`"),
    }
}

/// A run of zeroes of a given length, leaked once per length asked for.
///
/// A media fixture has to outlive the machine that binds it, and the sizes
/// wanted here are a socket's, not a constant's — so the array cannot be a
/// `static`. Leaking a handful of buffers in a test process is the honest
/// trade against threading a lifetime through the whole fixture table.
#[cfg(any(
    feature = "machine-pc-at",
    feature = "machine-pc-at-smp",
    feature = "machine-pc-apic",
    feature = "machine-q35"
))]
fn blank(len: usize) -> &'static [u8] {
    use crate::core::sync::Global;
    use alloc::collections::BTreeMap;

    // `Global`, not `Mutex`: this is a `static`, so libtest's threads reach
    // it as readily as one machine build does (`core::sync`). It also keeps
    // `std::sync` out of `machine/`, which CLAUDE.md forbids outright.
    static CACHE: Global<BTreeMap<usize, &'static [u8]>> = Global::new(BTreeMap::new());
    let mut cache = CACHE.lock();
    if let Some(image) = cache.get(&len).copied() {
        return image;
    }
    let image: &'static [u8] = alloc::vec![0u8; len].leak();
    cache.insert(len, image);
    image
}

/// The smallest legal Game Boy image: two 16 KiB banks, a correct header
/// checksum, and a one-instruction program (`JR -2`, the smallest program
/// that neither ends nor wanders). Generated, never vendored.
#[cfg(feature = "machine-gameboy")]
fn minimal_gb() -> &'static [u8] {
    use crate::core::sync::Global;

    // Built once and leaked rather than written out as a `static` array,
    // because the header checksum is computed over the image and the
    // generator is where that lives. `Global` for the same reason as
    // `blank` below.
    static IMAGE: Global<Option<&'static [u8]>> = Global::new(None);
    let mut slot = IMAGE.lock();
    if let Some(image) = *slot {
        return image;
    }
    let image: &'static [u8] =
        crate::dev::gb::cart::synthetic_image(2, 0x00, 0x00, &[0x18, 0xfe]).leak();
    *slot = Some(image);
    image
}

/// The smallest legal NROM image: an iNES header, 16 KiB of PRG, 8 KiB of
/// CHR. Generated, never vendored.
static MINIMAL_NROM: &[u8] = &{
    let mut image = [0u8; 16 + 16384 + 8192];
    image[0] = b'N';
    image[1] = b'E';
    image[2] = b'S';
    image[3] = 0x1a;
    image[4] = 1; // 16 KiB of PRG
    image[5] = 1; // 8 KiB of CHR
    // A reset vector at $C000 — the 16 KiB of PRG answers at both $8000
    // and $C000 — holding `JMP $C000`, so the program counter after any
    // amount of running is exactly one known number.
    image[16 + 0x3ffc] = 0x00;
    image[16 + 0x3ffd] = 0xc0;
    image[16] = 0x4c;
    image[17] = 0x00;
    image[18] = 0xc0;
    image
};
