//! The conformance harness: the suites that measure whether a core is right.
//!
//! `ROADMAP.md` §0 — accuracy is measured, never asserted. §12 lists what
//! measures it and §13 makes three of those a phase-3 gate.
//!
//! # Bring-up order
//!
//! The three suites here are deliberately ordered by how much machine they
//! need, and that is the order to make them pass in:
//!
//! 1. **SingleStepTests/65x02** — pure CPU. A flat 64 KiB of RAM, one
//!    instruction per vector, cycle-by-cycle bus traces. No PPU, no APU, no
//!    cartridge, no scheduler. This is the suite a 6502 author iterates against
//!    all day, and the one this harness invests the most in.
//! 2. **nestest** — CPU plus a minimal bus. A cartridge and work RAM, no
//!    rendering. Cumulative: it catches the drift a per-instruction suite
//!    structurally cannot.
//! 3. **AccuracyCoin** — the whole machine. CPU, PPU, APU, DMA and cartridge
//!    running together at the right clock alignments. Its runner reports per
//!    test so it is useful long before all of that exists.
//!
//! # Why SingleStepTests is run twice
//!
//! `src/cpu/mos6502/conformance.rs` runs the same corpus against the same core
//! behind `RSEMU_65X02_DIR`, and keeping both was a decision rather than an
//! oversight. They are not the same measurement:
//!
//! * The in-crate runner compares the final RAM cells the vector **lists**;
//!   this one compares the whole 64 KiB, so a write to an address no vector
//!   mentions fails here and passes there.
//! * Only this one can cross-check the core's *claimed* cycle count against
//!   the number of bus accesses it actually made — the in-crate runner drives
//!   the interpreter directly and has no second number to disagree with.
//! * They reach the core by different routes. The in-crate runner builds a
//!   fresh `Mos6502` per vector and sets execution state through a private
//!   field; this one drives one long-lived core through the public API only,
//!   which is how a machine drives it. That difference is not academic: it is
//!   what turned up `JAM` latching `halted` across vectors when the seam was
//!   first wired.
//! * The ledger discipline `ROADMAP.md` §0 asks for lives here
//!   (`ledgers/sst-nes6502.txt`), keyed per vector.
//!
//! Four and a half seconds for 2 560 000 vectors on a 32-thread machine. The
//! duplication is cheap and it is not really duplication.
//!
//! # Running
//!
//! ```text
//! scripts/fetch-testdata.sh --all
//! RSEMU_CONFORMANCE=1 cargo test --test conformance -- --nocapture
//! ```
//!
//! Without `RSEMU_CONFORMANCE=1`, or without a corpus, or in a build whose
//! feature set excludes the component a suite needs, that suite prints why it
//! is skipping and passes. `cargo test` offline stays green — that is a rule
//! (`CLAUDE.md`, Testing), not a convenience.
//!
//! What is **not** a skip is a seam nobody wired up.
//! [`every_seam_this_build_can_bind_is_bound`] fails on a plain `cargo test
//! --all-features`, with no gate and no corpus, if a component this build
//! contains has no adapter in `cpu.rs` or `machine.rs`. `nestest` spent months
//! printing `SKIP … no 6502 core is bound`, indistinguishable at a glance from
//! a corpus that had not been fetched, and passing while measuring nothing.
//!
//! See `docs/testing/README.md`.

// Parts of the CPU-facing contract are exercised only by the runners' own
// tests, or only by a build with a different feature set. Deleting whatever is
// unreferenced today is how a harness ends up designed by whatever happened to
// be written first.
#![allow(dead_code)]

mod accuracycoin;
mod cpu;
mod harness;
mod json;
mod ledger;
mod machine;
mod mock;
mod nestest;
mod riscv;
mod spc700;
mod sst;
mod sst65816;

use std::fmt::Write as _;
use std::path::{Path, PathBuf};
use std::sync::Mutex;

use harness::{Skip, gated};

/// Where the ledgers live. Committed; the corpora they describe are not.
fn ledger_path(name: &str) -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("tests")
        .join("conformance")
        .join("ledgers")
        .join(format!("{name}.txt"))
}

// ---------------------------------------------------------------------------
// Gate 1 — SingleStepTests/65x02
// ---------------------------------------------------------------------------

#[test]
fn sst_65x02_nes6502() {
    run_sst(cpu::Variant::Ricoh2A03, "sst-nes6502");
}

#[test]
fn sst_65x02_nmos6502() {
    // The decimal-mode-enabled original. Not on the phase-3 gate — the NES has
    // no working decimal mode — but the same core with `decimal: true` must
    // pass it, and the corpus is right there.
    run_sst(cpu::Variant::Nmos6502, "sst-6502");
}

fn run_sst(variant: cpu::Variant, suite: &str) {
    let fetch = "scripts/fetch-testdata.sh sst-65x02";
    let dir = gated!(
        suite,
        harness::require(sst::corpus_dir(&harness::testdata_root(), variant), fetch)
    );

    // The directory exists — `require` just said so — so a listing that fails
    // is a broken corpus or a broken filesystem, not an absent one. Skipping
    // on it would be a pass that measured nothing.
    let mut files = match sst::opcode_files(&dir) {
        Ok(files) => files,
        Err(e) => panic!("{} exists but cannot be listed: {e}", dir.display()),
    };
    assert!(
        !files.is_empty(),
        "{} exists but holds no NN.json opcode files — the fetch was incomplete.\n\
         Re-run: {fetch}",
        dir.display()
    );
    if let Some(only) = sst::opcode_filter() {
        files.retain(|(op, _)| only.contains(op));
        println!(
            "note: RSEMU_SST_OPCODES narrowed the run to {} opcode(s)",
            files.len()
        );
        assert!(
            !files.is_empty(),
            "RSEMU_SST_OPCODES matched no opcode file under {}",
            dir.display()
        );
    }

    let first_core = match cpu::require_cpu(variant) {
        Ok(core) => core,
        Err(skip) => {
            // No core in this build — but the corpus is here, so at least
            // prove it is intact and that the parser understands it. A fetch
            // that silently produced half a file should not wait for a
            // feature-enabled build to discover it.
            let (opcode, path) = &files[0];
            match harness::read(path).map(|bytes| sst::parse_vectors(&bytes)) {
                Ok(Ok(vectors)) => println!(
                    "note: corpus is readable — opcode {opcode:02x} parsed {} vectors from {}",
                    vectors.len(),
                    path.display()
                ),
                Ok(Err(e)) => panic!("corpus at {} is malformed: {e}", path.display()),
                Err(e) => panic!("cannot read the corpus: {e}"),
            }
            skip.report(suite);
            return;
        }
    };

    let threads = std::thread::available_parallelism()
        .map(|n| n.get())
        .unwrap_or(1)
        .min(files.len());
    println!(
        "{suite}: {} opcode file(s) across {threads} thread(s)",
        files.len()
    );

    let ran: Vec<u8> = files.iter().map(|&(op, _)| op).collect();
    let queue = Mutex::new(files);
    let reports: Mutex<Vec<sst::OpcodeReport>> = Mutex::new(Vec::new());
    let errors: Mutex<Vec<String>> = Mutex::new(Vec::new());
    // The core `require_cpu` already built goes to whichever worker asks first;
    // the rest build their own. Nothing is shared between them.
    let spare = Mutex::new(Some(first_core));

    std::thread::scope(|scope| {
        for _ in 0..threads {
            scope.spawn(|| {
                let mut core = match spare.lock().unwrap().take() {
                    Some(core) => core,
                    None => cpu::new_cpu(variant).expect("require_cpu proved a core exists"),
                };
                loop {
                    let Some((opcode, path)) = queue.lock().unwrap().pop() else {
                        break;
                    };
                    let bytes = match harness::read(&path) {
                        Ok(b) => b,
                        Err(e) => {
                            errors.lock().unwrap().push(e);
                            continue;
                        }
                    };
                    let vectors = match sst::parse_vectors(&bytes) {
                        Ok(v) => v,
                        Err(e) => {
                            errors
                                .lock()
                                .unwrap()
                                .push(format!("{}: {e}", path.display()));
                            continue;
                        }
                    };
                    let report = sst::run_opcode(core.as_mut(), opcode, &vectors);
                    reports.lock().unwrap().push(report);
                }
            });
        }
    });

    let errors = errors.into_inner().unwrap();
    assert!(
        errors.is_empty(),
        "corpus problems:\n  {}",
        errors.join("\n  ")
    );

    let mut reports = reports.into_inner().unwrap();
    reports.sort_by_key(|r| r.opcode);
    summarise_sst(suite, &reports, &ran);
}

fn summarise_sst(suite: &str, reports: &[sst::OpcodeReport], ran: &[u8]) {
    let total: usize = reports.iter().map(|r| r.total).sum();
    let failed: usize = reports.iter().map(|r| r.failed.len()).sum();
    // "0/0 vectors passed" is the last shape a vacuous pass can take here: the
    // files were found, listed and parsed, and every one of them was empty.
    assert!(
        total > 0,
        "{suite}: {} opcode file(s) ran but not one vector — the corpus is empty",
        reports.len()
    );
    println!("{suite}: {}/{total} vectors passed", total - failed);

    let mut body = String::new();
    let _ = writeln!(body, "{suite}: {}/{total} vectors passed\n", total - failed);
    for r in reports.iter().filter(|r| !r.is_clean()) {
        let _ = writeln!(
            body,
            "{:02x}: {}/{} failed — {}",
            r.opcode,
            r.failed.len(),
            r.total,
            r.categories.join(", ")
        );
        body.push_str(&r.details);
    }
    harness::write_report(&format!("{suite}.txt"), &body);

    let failures: Vec<(u8, String)> = reports
        .iter()
        .flat_map(|r| r.failed.iter().map(move |name| (r.opcode, name.clone())))
        .collect();

    let path = ledger_path(suite);
    let ledger = match ledger::Ledger::load(&path) {
        Ok(l) => l,
        Err(e) => panic!("{}: {e}", path.display()),
    };
    let verdict = ledger::judge(&ledger, ran, &failures);
    if verdict.excused > 0 {
        println!(
            "  {} failure(s) excused by {}",
            verdict.excused,
            path.display()
        );
    }
    assert!(verdict.is_ok(), "\n{}", verdict.describe(&ledger));
}

// ---------------------------------------------------------------------------
// SingleStepTests/spc700 — the SNES audio CPU
// ---------------------------------------------------------------------------

#[test]
fn sst_spc700() {
    spc700::run_suite("sst-spc700", &ledger_path("sst-spc700"));
}

// ---------------------------------------------------------------------------
// SingleStepTests/65816
// ---------------------------------------------------------------------------

/// The WDC 65C816, both modes, bus traces with pin states. Not on the NES
/// gate; it is the SNES CPU's equivalent of gate one. `sst65816.rs` has the
/// long form.
#[test]
fn sst_65816() {
    let suite = "sst-65816";
    let fetch = "scripts/fetch-testdata.sh sst-65816";
    let dir = gated!(
        suite,
        harness::require(sst65816::corpus_dir(&harness::testdata_root()), fetch)
    );
    let mut files = match sst65816::files(&dir) {
        Ok(f) => f,
        Err(e) => panic!("{} exists but cannot be listed: {e}", dir.display()),
    };
    assert!(
        !files.is_empty(),
        "{} holds no NN.e.json / NN.n.json files — re-run: {fetch}",
        dir.display()
    );
    if let Some(only) = sst::opcode_filter() {
        files.retain(|(op, _, _)| only.contains(op));
        println!(
            "note: RSEMU_SST_OPCODES narrowed the run to {} file(s)",
            files.len()
        );
        assert!(!files.is_empty(), "RSEMU_SST_OPCODES matched no file");
    }
    if !sst65816::cpu_is_built() {
        let path = &files[0].2;
        match harness::read(path).map(|b| sst65816::parse_vectors(&b)) {
            Ok(Ok(v)) => println!(
                "note: corpus is readable — {} parsed {} vectors",
                path.display(),
                v.len()
            ),
            Ok(Err(e)) => panic!("corpus at {} is malformed: {e}", path.display()),
            Err(e) => panic!("cannot read the corpus: {e}"),
        }
        Skip::NotBuilt {
            component: "a 65C816 core",
            feature: "cpu-w65c816",
        }
        .report(suite);
        return;
    }
    run_sst65816(suite, files);
}

#[cfg(not(feature = "cpu-w65c816"))]
fn run_sst65816(_suite: &str, _files: Vec<(u8, char, PathBuf)>) {}

#[cfg(feature = "cpu-w65c816")]
fn run_sst65816(suite: &str, files: Vec<(u8, char, PathBuf)>) {
    let threads = std::thread::available_parallelism()
        .map(|n| n.get())
        .unwrap_or(1)
        .min(files.len());
    println!(
        "{suite}: {} file(s) across {threads} thread(s)",
        files.len()
    );
    let mut ran: Vec<u8> = files.iter().map(|f| f.0).collect();
    ran.dedup();
    let queue = Mutex::new(files);
    let reports: Mutex<Vec<sst65816::FileReport>> = Mutex::new(Vec::new());
    let errors: Mutex<Vec<String>> = Mutex::new(Vec::new());
    std::thread::scope(|scope| {
        for _ in 0..threads {
            scope.spawn(|| {
                let mut runner = sst65816::Runner::new();
                loop {
                    let Some((op, mode, path)) = queue.lock().unwrap().pop() else {
                        break;
                    };
                    let vectors = match harness::read(&path).and_then(|b| {
                        sst65816::parse_vectors(&b).map_err(|e| format!("{}: {e}", path.display()))
                    }) {
                        Ok(v) => v,
                        Err(e) => {
                            errors.lock().unwrap().push(e);
                            continue;
                        }
                    };
                    let report = sst65816::run_file(&mut runner, op, mode, &vectors);
                    reports.lock().unwrap().push(report);
                }
            });
        }
    });
    let errors = errors.into_inner().unwrap();
    assert!(
        errors.is_empty(),
        "corpus problems:\n  {}",
        errors.join("\n  ")
    );
    let mut reports = reports.into_inner().unwrap();
    reports.sort_by_key(|r| (r.opcode, r.mode));
    let total: usize = reports.iter().map(|r| r.total).sum();
    let failed: usize = reports.iter().map(|r| r.failed.len()).sum();
    assert!(total > 0, "{suite}: the corpus is empty");
    let clean = reports.iter().filter(|r| r.failed.is_empty()).count();
    let headline = format!(
        "{suite}: {}/{total} vectors passed; {clean}/{} files clean",
        total - failed,
        reports.len()
    );
    println!("{headline}");
    harness::write_report(
        &format!("{suite}.txt"),
        &format!("{headline}\n\n{}", sst65816::summary(&reports)),
    );
    let failures: Vec<(u8, String)> = reports
        .iter()
        .flat_map(|r| r.failed.iter().map(move |n| (r.opcode, n.clone())))
        .collect();
    let path = ledger_path(suite);
    let ledger = match ledger::Ledger::load(&path) {
        Ok(l) => l,
        Err(e) => panic!("{}: {e}", path.display()),
    };
    let verdict = ledger::judge(&ledger, &ran, &failures);
    if verdict.excused > 0 {
        println!(
            "  {} failure(s) excused by {}",
            verdict.excused,
            path.display()
        );
    }
    assert!(verdict.is_ok(), "\n{}", verdict.describe(&ledger));
}

// ---------------------------------------------------------------------------
// Gate 2 — nestest
// ---------------------------------------------------------------------------

#[test]
fn nestest_trace() {
    let suite = "nestest";
    let fetch = "scripts/fetch-testdata.sh nestest";
    let dir = gated!(
        suite,
        harness::require(harness::testdata_root().join("nestest"), fetch)
    );

    let rom_path = dir.join("nestest.nes");
    let log_path = dir.join("nestest.log");
    for p in [&rom_path, &log_path] {
        if !p.exists() {
            Skip::NoCorpus {
                path: p.clone(),
                fetch,
            }
            .report(suite);
            return;
        }
    }

    let log_text = match harness::read(&log_path) {
        Ok(bytes) => String::from_utf8_lossy(&bytes).into_owned(),
        Err(e) => panic!("{e}"),
    };
    let log = match nestest::parse_log(&log_text) {
        Ok(log) => log,
        Err(e) => panic!("{e}"),
    };
    assert!(
        !log.is_empty(),
        "{} parsed to zero instructions",
        log_path.display()
    );
    println!("{suite}: reference log has {} instructions", log.len());

    let image = match harness::read(&rom_path) {
        Ok(b) => b,
        Err(e) => panic!("{e}"),
    };
    let mut bus = match nestest::NestestBus::from_ines(&image) {
        Ok(bus) => bus,
        Err(e) => panic!("{}: {e}", rom_path.display()),
    };

    // Independent of any CPU: the log's first line must describe the ROM that
    // was fetched. If it does not, the two artefacts do not belong together and
    // every later comparison would be meaningless.
    let first = &log[0];
    let (entry, cyc) = nestest::automated_entry();
    assert_eq!(
        first.regs, entry,
        "the log's first line is not the automated-mode entry state"
    );
    assert_eq!(
        first.cyc, cyc,
        "the log does not start at the post-reset cycle count"
    );
    let rom_bytes = bus.peek3(entry.pc);
    assert_eq!(
        &rom_bytes[..first.bytes.len()],
        first.bytes.as_slice(),
        "the ROM at $C000 does not hold the instruction the log's first line names — \
         nestest.nes and nestest.log are from different sources"
    );
    println!("  ROM and log agree at the entry point");

    let mut core = gated!(suite, cpu::require_cpu(cpu::Variant::Ricoh2A03));

    let strict = harness::flag("RSEMU_NESTEST_DISASM");
    let report = nestest::compare(core.as_mut(), &mut bus, &log, strict);
    println!(
        "  {} of {} instructions matched",
        report.matched, report.expected
    );
    if report.unmapped > 0 {
        println!(
            "  note: {} access(es) fell outside RAM and the cartridge \
             (this bus models neither PPU nor APU)",
            report.unmapped
        );
    }

    if let Some(divergence) = &report.divergence {
        harness::write_report("nestest.txt", divergence);
        panic!("\n{divergence}");
    }

    let (documented, unofficial) = report.result_codes;
    assert_eq!(
        (documented, unofficial),
        (0, 0),
        "the trace matched but the ROM reported failures: \
         ${:04X} = {documented:02X} (documented opcodes), \
         ${:04X} = {unofficial:02X} (unofficial opcodes)",
        nestest::RESULT_ADDRS.0,
        nestest::RESULT_ADDRS.1
    );
    assert!(report.is_clean());
}

// ---------------------------------------------------------------------------
// Gate 3 — AccuracyCoin
// ---------------------------------------------------------------------------

#[test]
fn accuracycoin_whole_machine() {
    let suite = "accuracycoin";
    let fetch = "scripts/fetch-testdata.sh accuracycoin";
    let dir = gated!(
        suite,
        harness::require(harness::testdata_root().join("accuracycoin"), fetch)
    );

    let rom_path = dir.join("AccuracyCoin.nes");
    if !rom_path.exists() {
        Skip::NoCorpus {
            path: rom_path,
            fetch,
        }
        .report(suite);
        return;
    }
    let image = match harness::read(&rom_path) {
        Ok(b) => b,
        Err(e) => panic!("{e}"),
    };

    let mut nes = gated!(suite, machine::require_nes(&image));

    let report = accuracycoin::run(nes.as_mut());
    let described = report.describe();
    println!("{described}");
    harness::write_report("accuracycoin.txt", &described);

    // Ledgered the same way as the vector suite: a failure has to be written
    // down with a reason, and an entry that starts passing has to be deleted.
    // Entries are keyed by result address, which is stable across ROM releases
    // in a way the display name is not.
    let path = ledger_path("accuracycoin");
    let ledger = match ledger::Ledger::load(&path) {
        Ok(l) => l,
        Err(e) => panic!("{}: {e}", path.display()),
    };
    let failures: Vec<(u8, String)> = report
        .results
        .iter()
        .filter(|(_, o)| *o != accuracycoin::Outcome::Pass)
        .map(|(t, o)| {
            (
                page_key(t.result),
                format!("{:04X} {} [{o:?}]", t.result, t.name),
            )
        })
        .collect();
    let ran: Vec<u8> = (0..=0xff).collect();
    let verdict = ledger::judge(&ledger, &ran, &failures);
    assert_eq!(
        report.status,
        accuracycoin::RunStatus::Complete,
        "\n{described}"
    );
    assert!(verdict.is_ok(), "\n{}", verdict.describe(&ledger));
}

/// The ledger keys entries by a byte; for AccuracyCoin that byte is the low
/// half of the result address, which is unique across the 130 tests.
fn page_key(result_addr: u16) -> u8 {
    (result_addr & 0xff) as u8
}

// ---------------------------------------------------------------------------
// Gate 4 — riscv-arch-test
// ---------------------------------------------------------------------------

/// The official RISC-V architectural certification tests, signature-diffed
/// against the Sail reference model. `tests/conformance/riscv.rs` has the long
/// form, including which extension directories are deliberately not run.
#[test]
fn riscv_arch_test() {
    let suite = "riscv-arch-test";
    let fetch = "scripts/fetch-testdata.sh riscv-arch-test";
    let root = gated!(
        suite,
        harness::require(harness::testdata_root().join("riscv-arch-test"), fetch)
    );

    // The corpus records what it was built from and for. Printing it is not
    // decoration: a signature diff against a reference generated for a
    // differently configured hart is a wrong answer, not a failure, and these
    // three lines are what makes that visible in a log.
    for (file, label) in [
        ("version.txt", "suite"),
        ("isa.txt", "built for ISA"),
        ("reference.txt", "reference model"),
    ] {
        if let Ok(text) = std::fs::read_to_string(root.join(file)) {
            println!("{suite}: {label}: {}", text.trim());
        }
    }
    if let Ok(text) = std::fs::read_to_string(root.join("skipped.txt")) {
        let n = text.lines().filter(|l| !l.trim().is_empty()).count();
        println!("{suite}: {n} test(s) not built — this hart's ISA excludes them");
    }
    // Not the same thing at all, and this is the line that keeps them apart.
    // A test the ISA selector excluded is a fact about the hart; a test that
    // would not build or whose reference would not generate is a hole in the
    // measurement, and it shrinks the denominator without shrinking the ratio.
    match std::fs::read_to_string(root.join("notbuilt.txt")) {
        Ok(text) => {
            let broken: Vec<&str> = text.lines().filter(|l| !l.trim().is_empty()).collect();
            if !broken.is_empty() {
                println!(
                    "{suite}: WARNING — {} test(s) could not be built or referenced and are \
                     absent from this run:",
                    broken.len()
                );
                for line in broken.iter().take(10) {
                    println!("      {line}");
                }
                println!("      see {}", root.join("notbuilt.txt").display());
            }
        }
        Err(_) => println!(
            "{suite}: note: no notbuilt.txt — this corpus predates the fetch script \
             recording which tests it could not build"
        ),
    }

    // The directory exists, so a listing that fails is a broken corpus rather
    // than an absent one, and skipping on it would measure nothing.
    let mut tests = match riscv::collect(&root) {
        Ok(tests) => tests,
        Err(e) => panic!("{} exists but cannot be listed: {e}", root.display()),
    };
    assert!(
        !tests.is_empty(),
        "{} exists but holds no built test images — the fetch was incomplete.\n\
         Re-run: {fetch}",
        root.display()
    );

    if let Ok(only) = std::env::var("RSEMU_ARCH_TEST_ONLY") {
        tests.retain(|t| only.split(',').any(|f| t.name.contains(f.trim())));
        println!(
            "note: RSEMU_ARCH_TEST_ONLY narrowed the run to {} test(s)",
            tests.len()
        );
        assert!(
            !tests.is_empty(),
            "RSEMU_ARCH_TEST_ONLY matched no test under {}",
            root.display()
        );
    }

    // A test image with no reference beside it cannot be judged, and dropping
    // it would silently shrink the denominator — which is the whole failure
    // mode this directory exists to prevent.
    let orphans: Vec<&str> = tests
        .iter()
        .filter(|t| !t.reference.exists())
        .map(|t| t.name.as_str())
        .collect();
    assert!(
        orphans.is_empty(),
        "{} test image(s) have no reference signature ({} ...).\n\
         The corpus is half-generated. Re-run: {fetch} --force",
        orphans.len(),
        orphans[..orphans.len().min(5)].join(", ")
    );

    let runner = match riscv::require_runner() {
        Ok(runner) => runner,
        Err(skip) => {
            // No hart in this build — but the corpus is here, so prove it is
            // intact and that the reference format is understood. A fetch that
            // produced truncated signatures should not wait for a
            // feature-enabled build to be discovered.
            let first = &tests[0];
            match harness::read(&first.reference)
                .map(|bytes| riscv::parse_signature(&String::from_utf8_lossy(&bytes)))
            {
                Ok(Ok(sig)) => println!(
                    "note: corpus is readable — {} has a {}-word reference signature",
                    first.name,
                    sig.len()
                ),
                Ok(Err(e)) => panic!("{}: {e}", first.reference.display()),
                Err(e) => panic!("cannot read the corpus: {e}"),
            }
            skip.report(suite);
            return;
        }
    };

    let threads = std::thread::available_parallelism()
        .map(|n| n.get())
        .unwrap_or(1)
        .min(tests.len());
    println!(
        "{suite}: {} test image(s) across {threads} thread(s)",
        tests.len()
    );

    let ran: Vec<String> = tests.iter().map(|t| t.name.clone()).collect();
    let queue = Mutex::new(tests);
    let failures: Mutex<Vec<riscv::Failure>> = Mutex::new(Vec::new());
    let passed = Mutex::new(0usize);
    let effort = Mutex::new(riscv::Effort::default());

    std::thread::scope(|scope| {
        for _ in 0..threads {
            scope.spawn(|| {
                loop {
                    let Some(test) = queue.lock().unwrap().pop() else {
                        break;
                    };
                    let (failure, one) = run_one_arch_test(runner.as_ref(), &test);
                    effort.lock().unwrap().add(one);
                    match failure {
                        Some(f) => failures.lock().unwrap().push(f),
                        None => *passed.lock().unwrap() += 1,
                    }
                }
            });
        }
    });

    let mut failures = failures.into_inner().unwrap();
    failures.sort_by(|a, b| a.test.cmp(&b.test));
    let passed = passed.into_inner().unwrap();
    let total = passed + failures.len();
    // "0 of 0 passed" is the last shape a vacuous pass can take: the images
    // were found, listed and matched to references, and not one ran.
    assert!(total > 0, "{suite}: no test image ran");
    let effort = effort.into_inner().unwrap();
    // The second half of that. Every test could have halted immediately with
    // an empty signature and still reported 181 of 181; these two numbers are
    // what say otherwise, so they are asserted rather than merely printed.
    assert!(
        effort.words > 0 && effort.instret > 0,
        "{suite}: {total} test(s) ran but compared {} signature word(s) \
         across {} retired instruction(s)",
        effort.words,
        effort.instret
    );

    let headline = format!(
        "{suite}: {passed}/{total} signatures match the reference \
         ({} signature words, {} guest instructions)",
        effort.words, effort.instret
    );
    let mut body = format!("{headline}\n\n");
    for f in &failures {
        let _ = writeln!(body, "{f}");
    }
    println!("{headline}");
    for f in &failures {
        println!("  FAIL {f}");
    }
    harness::write_report("riscv-arch-test.txt", &body);

    let path = ledger_path(suite);
    let ledger = match ledger::NamedLedger::load(&path) {
        Ok(l) => l,
        Err(e) => panic!("{}: {e}", path.display()),
    };
    let names: Vec<String> = failures.iter().map(|f| f.test.clone()).collect();
    let verdict = ledger::judge_named(&ledger, &ran, &names);
    if verdict.excused > 0 {
        println!(
            "  {} failure(s) excused by {}",
            verdict.excused,
            path.display()
        );
    }
    assert!(verdict.is_ok(), "\n{}", verdict.describe(&ledger));
}

/// Run one image and turn anything but a matching signature into a [`Failure`].
fn run_one_arch_test(
    runner: &dyn riscv::Runner,
    test: &riscv::Test,
) -> (Option<riscv::Failure>, riscv::Effort) {
    let mut effort = riscv::Effort::default();
    let fail = |reason: String| {
        Some(riscv::Failure {
            test: test.name.clone(),
            reason,
        })
    };
    let image = match harness::read(&test.elf) {
        Ok(image) => image,
        Err(e) => return (fail(e), effort),
    };
    let reference = match harness::read(&test.reference) {
        Ok(bytes) => match riscv::parse_signature(&String::from_utf8_lossy(&bytes)) {
            Ok(sig) => sig,
            Err(e) => return (fail(format!("{}: {e}", test.reference.display())), effort),
        },
        Err(e) => return (fail(e), effort),
    };

    let (layout, outcome) = runner.run(&image, riscv::STEP_LIMIT);
    let failure = match outcome {
        riscv::Outcome::Halted {
            signature,
            instret: retired,
        } => {
            effort.instret = retired;
            effort.words = signature.len() as u64;
            // The image's own address for the signature, so a differing word
            // can be turned into an address and looked up in a disassembly of
            // the test without recomputing anything.
            let at = layout.map_or(String::new(), |l| {
                format!("begin_signature {:#x}: ", l.begin_signature)
            });
            riscv::compare(&signature, &reference).and_then(|why| fail(format!("{at}{why}")))
        }
        riscv::Outcome::Timeout {
            pc,
            mcause,
            mepc,
            mtval,
        } => fail(format!(
            "no result after {} instructions, pc {pc:#x} \
             (mcause {mcause:#x} mepc {mepc:#x} mtval {mtval:#x})",
            riscv::STEP_LIMIT
        )),
        riscv::Outcome::BadImage(why) => fail(format!("not a usable test image: {why}")),
    };
    (failure, effort)
}

// ---------------------------------------------------------------------------
// Always-on checks
// ---------------------------------------------------------------------------

/// Which parser reads each committed ledger.
///
/// A table rather than a guess, because the two ledger formats look alike from
/// a distance and a file read by the wrong parser either fails loudly (good) or
/// parses to nothing (not good). [`every_ledger_parses`] asserts that this
/// table and the directory listing agree in both directions, so a ledger no
/// suite reads cannot sit there looking load-bearing.
const LEDGERS: &[(&str, bool)] = &[
    // (file stem, keyed by test name rather than by opcode)
    ("accuracycoin", false),
    // Same shape as `cpu-arm-v7m-fp` below: there is no permissively licensed
    // ARMv7-A A32 corpus, so the A-profile core's ARMv6/ARMv7 additions are
    // measured by `src/cpu/arm/aprofile/tests_v7.rs` and this is the list of
    // what they deliberately leave out.
    ("cpu-arm-aprofile-a32", true),
    // ARMv6-M (Cortex-M0/M0+/SC000) in the ARMv7E-M core: no
    // permissively licensed v6-M corpus exists, so this is the list of what
    // `src/cpu/arm/v7m/v6mtests.rs`, the clang-built v6-M corpus and the
    // LLVM encoding cross-check deliberately leave out.
    ("cpu-arm-v6m", true),
    // The ARMv7-M part presets whose manuals are not public -- the SC300
    // today: what `Config::SC300` declines, measured by
    // `src/cpu/arm/v7m/tests.rs` and the ARMv7-M suite it shares with the
    // Cortex-M3.
    ("cpu-arm-v7m", true),
    // No downloadable VFP corpus exists to key this one to a run: the ARMv7E-M
    // floating-point unit is measured by its in-tree ledger table, its
    // differential against the A64 core's wrapper and the `clang`-built corpus,
    // all of which live in `src/cpu/arm/v7m`. The file is here because it is a
    // known-gaps list in the same format and under the same rule — it only ever
    // shrinks — and the parser check below is what keeps it honest.
    ("cpu-arm-v7m-fp", true),
    // The Armv8-M Mainline (Cortex-M33) additions to the same core: no
    // permissively licensed v8-M corpus exists either, so this is the list of
    // what `src/cpu/arm/v7m/v8mtests.rs` and the built corpus deliberately
    // leave out -- TrustZone first.
    ("cpu-arm-v8m", true),
    // The Xtensa core: no Xtensa corpus exists to download, so this is keyed
    // by the hand-encoded programs in `src/cpu/xtensa/conformance.rs`, whose
    // runner reads this file and enforces both halves of the shrink-only rule.
    ("cpu-xtensa", true),
    ("riscv-arch-test", true),
    ("sst-6502", false),
    ("sst-65816", false),
    ("sst-nes6502", false),
    ("sst-spc700", false),
];

/// The ledgers must parse even when nothing runs.
///
/// A ledger with a typo in it would otherwise be discovered on the day someone
/// finally has a corpus, a core and a deadline.
#[test]
fn every_ledger_parses() {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/conformance/ledgers");
    let entries = std::fs::read_dir(&dir).expect("the ledger directory is committed");
    let mut found: Vec<String> = Vec::new();
    for entry in entries {
        let path = entry.unwrap().path();
        if path.extension().and_then(|e| e.to_str()) != Some("txt") {
            continue;
        }
        let stem = path
            .file_stem()
            .map(|s| s.to_string_lossy().into_owned())
            .unwrap_or_default();
        let named = match LEDGERS.iter().find(|(name, _)| *name == stem) {
            Some((_, named)) => *named,
            None => panic!(
                "{} is not in main.rs's LEDGERS table, so no suite reads it. \
                 Add it there or delete the file.",
                path.display()
            ),
        };
        if named {
            ledger::NamedLedger::load(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
        } else {
            ledger::Ledger::load(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
        }
        found.push(stem);
    }
    found.sort();
    let expected: Vec<&str> = LEDGERS.iter().map(|(name, _)| *name).collect();
    assert_eq!(
        found, expected,
        "the ledger directory and main.rs's LEDGERS table disagree"
    );
}

/// Every seam this build *can* bind **is** bound.
///
/// The check that makes an unwired harness impossible to mistake for a
/// fetch-nothing one. It needs no gate, no corpus and no environment: whether
/// a component is compiled in is a build fact, and whether the adapter for it
/// exists is a fact about this directory. `nestest` reported `SKIP` for months
/// because those two facts were reported through the same channel; here they
/// are not, and a plain `cargo test --all-features` fails the day someone
/// removes an adapter.
///
/// It deliberately does not look at `RSEMU_CONFORMANCE`. A seam that is broken
/// should fail on the developer's laptop, not only on the machine that has the
/// corpora.
#[test]
fn every_seam_this_build_can_bind_is_bound() {
    if cpu::cpu_is_built() {
        assert!(
            cpu::have_cpu(),
            "`{}` are on but tests/conformance/cpu.rs binds no core",
            cpu::CPU_FEATURES
        );
        // Not just constructible: it has to execute. A core that is bound but
        // wired to nothing would still report a green skip-free run of zero.
        let mut core = cpu::new_cpu(cpu::Variant::Ricoh2A03).expect("just checked");
        let mut bus = mock::RamBus::with(&[(0x0200, 0xa9), (0x0201, 0x42)]);
        core.set_regs(cpu::Regs {
            pc: 0x0200,
            s: 0xfd,
            p: 0x24,
            ..cpu::Regs::default()
        });
        let cycles = core.step(&mut bus);
        assert_eq!((cycles, core.regs().a, core.regs().pc), (2, 0x42, 0x0202));
    } else {
        println!(
            "note: this build cannot drive a 6502 ({} not all on)",
            cpu::CPU_FEATURES
        );
    }

    if riscv::cpu_is_built() {
        assert!(
            riscv::have_cpu(),
            "`{}` are on but tests/conformance/riscv.rs binds no hart",
            riscv::CPU_FEATURES
        );
        // Same standard as the 6502 above: bound is not enough, it has to
        // execute. `addi a0, x0, 42` then `addi a0, a0, -1`, so a core that
        // ran zero instructions and a core that ran one are told apart too.
        let runner = riscv::new_runner().expect("just checked");
        let code: Vec<u8> = [0x02a0_0513u32, 0xfff5_0513u32]
            .iter()
            .flat_map(|w| w.to_le_bytes())
            .collect();
        assert_eq!(runner.probe(&code, 1, 10), 42);
        assert_eq!(runner.probe(&code, 2, 10), 41);
    } else {
        println!(
            "note: this build cannot drive a RISC-V hart ({} not all on)",
            riscv::CPU_FEATURES
        );
    }

    if machine::machine_is_built() {
        let rom = machine::blank_nrom();
        match machine::new_nes(&rom) {
            Ok(mut nes) => {
                nes.run_frames(1);
            }
            Err(e) => panic!(
                "`{}` are on but no NES could be built: {e}",
                machine::MACHINE_FEATURES
            ),
        }
    } else {
        println!(
            "note: this build cannot run a NES ({} not all on)",
            machine::MACHINE_FEATURES
        );
    }
}

/// Corpora must never be committed. This is a licensing rule before it is a
/// size one, so it gets an assertion rather than a note in a README.
#[test]
fn no_corpus_is_committed() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR"));
    let output = std::process::Command::new("git")
        .arg("-C")
        .arg(root)
        .args(["ls-files", "--", "testdata"])
        .output();
    // A git that ran and *failed* has an empty stdout, which would otherwise
    // read as "nothing is tracked" — a pass that checked nothing. Both that
    // and a git that would not run at all are reported as what they are.
    let output = match output {
        Ok(output) if output.status.success() => output,
        Ok(output) => {
            println!(
                "note: `git ls-files` exited {}, skipping the committed-corpus check: {}",
                output.status,
                String::from_utf8_lossy(&output.stderr).trim()
            );
            return;
        }
        Err(e) => {
            println!("note: git is unavailable ({e}), skipping the committed-corpus check");
            return;
        }
    };
    let tracked = String::from_utf8_lossy(&output.stdout);
    assert!(
        tracked.trim().is_empty(),
        "these corpus files are tracked by git and must not be:\n{tracked}"
    );
}
