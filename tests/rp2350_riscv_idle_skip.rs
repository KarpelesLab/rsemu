//! Sleep skipping on the `rp2350a-riscv` board (the `idle-skip` property of
//! `cpu.riscv`) is **exact**: a board whose Hazard3s step over the time they
//! spend asleep in `wfi` and `h3.block` is, at every instant it can be
//! looked at, the board that stepped through it a cycle at a time.
//!
//! The Arm board's proof (`tests/rp2350_idle_skip.rs`) is built from
//! hand-assembled loops, because the Cortex-M33 also skips *idle loops* and
//! each shape of loop is a case. A Hazard3 here skips sleep and nothing else,
//! so the proof is the plain one: real firmware — the ROM and the pico-sdk
//! fixtures that sleep in every way the SDK does — on two boards that differ
//! in that one property, compared at every millisecond:
//!
//! * what each has printed;
//! * each core's cycle count, program counter and whether it is asleep;
//! * the hash of the whole machine's state.
//!
//! and one sanity check the comparison alone would not give: the board that
//! skips really did, and the other really did not.
//!
//! The fixtures: `hello` (core 0 in `sleep_ms`, core 1 parked in the ROM's
//! `h3.block` for the whole run), `timing` (sleeps of every length under a
//! repeating timer and with core 1 waking in bursts), `multicore` (the two
//! cores handing work to each other, which is where a skip that ran past a
//! wake-up would show) and `system` (a watchdog reboot in the middle).
//!
//! ```sh
//! RSEMU_RP2350_DIR=testdata/rp2350 cargo test --release --test rp2350_riscv_idle_skip -- --nocapture
//! ```

#![cfg(feature = "machine-rp2350a-riscv")]

use std::path::PathBuf;
use std::sync::Arc;

use rsemu::core::Captured;
use rsemu::core::clock::GlobalTime;
use rsemu::cpu::riscv::Hart;
use rsemu::host::chardev::{CharPort, ports};
use rsemu::machine::{Machine, catalog};

/// The corpus directory, or `None` (with a note) when it was not fetched or
/// holds no RISC-V build.
fn corpus() -> Option<PathBuf> {
    let Some(dir) = std::env::var_os("RSEMU_RP2350_DIR") else {
        eprintln!("RSEMU_RP2350_DIR is not set: skipping (scripts/fetch-testdata.sh rp2350)");
        return None;
    };
    let dir = PathBuf::from(dir);
    if !dir.join("build-sdk-riscv").is_dir() {
        eprintln!(
            "{} has no build-sdk-riscv: skipping (scripts/fetch-testdata.sh rp2350 builds it \
             where a RISC-V toolchain is to be had)",
            dir.display()
        );
        return None;
    }
    Some(dir)
}

struct Board {
    machine: Machine,
    cpus: Vec<Arc<Hart>>,
    console: Arc<CharPort>,
}

/// The catalog board around `rom` and `firmware`, with the cores'
/// `idle-skip` as given.
fn board(rom: &[u8], firmware: &[u8], idle_skip: bool) -> Board {
    let entry = catalog::machine("rp2350a-riscv").expect("this build ships the board");
    assert!(entry.source.contains("idle-skip = true"));
    let source = if idle_skip {
        entry.source.to_string()
    } else {
        entry
            .source
            .replace("idle-skip = true", "idle-skip = false")
    };
    let cores: Arc<Captured<Hart>> = Arc::new(Captured::new());
    let kept = Arc::clone(&cores);
    let mut bindings = catalog::bindings().expect("this build's bindings");
    bindings.replace("cpu.riscv", move |props| {
        let cpu = Arc::new(Hart::from_props(props)?);
        kept.push(&cpu);
        Ok(cpu)
    });
    let mut options = catalog::build_options()
        .expect("the catalog agrees with itself")
        .with_bindings(bindings);
    options.realize.media.insert("bootrom", rom.to_vec());
    options.realize.media.insert("firmware", firmware.to_vec());
    let registry = catalog::registry().expect("a registry");
    let machine = rsemu::machine::build(entry.name, &source, &registry, &options)
        .unwrap_or_else(|e| panic!("rp2350a-riscv does not realize: {e}"));
    let console = ports::open(&options.realize.hosts, "console").expect("UART0 opened it");
    Board {
        machine,
        cpus: cores.all(),
        console,
    }
}

impl Board {
    fn run_ms(&mut self) -> String {
        self.machine
            .run_for(GlobalTime::from_nanos(1_000_000))
            .expect("it runs");
        String::from_utf8_lossy(&self.console.drain()).into_owned()
    }

    /// What can be seen of each core from outside.
    fn cores(&self) -> Vec<(u64, u64, bool)> {
        self.cpus
            .iter()
            .map(|cpu| (cpu.cycles(), cpu.pc(), cpu.is_asleep()))
            .collect()
    }

    fn skipped(&self) -> u64 {
        self.cpus.iter().map(|cpu| cpu.sleep_skipped()).sum()
    }
}

/// Run fixture `name` for `ms` milliseconds on a board that skips and one
/// that does not, and hold them to each other at every one.
fn compare(name: &str, ms: u64) {
    let Some(dir) = corpus() else { return };
    let rom = std::fs::read(dir.join("bootrom-a2/bootrom-combined.bin")).expect("the ROM image");
    let firmware = std::fs::read(dir.join(format!("build-sdk-riscv/{name}.bin")))
        .unwrap_or_else(|e| panic!("{name}.bin: {e} (rerun scripts/fetch-testdata.sh rp2350)"));
    let mut skipping = board(&rom, &firmware, true);
    let mut stepping = board(&rom, &firmware, false);
    let mut printed = String::new();
    for at in 1..=ms {
        let (a, b) = (skipping.run_ms(), stepping.run_ms());
        assert_eq!(a, b, "{name}: the consoles differ in millisecond {at}");
        printed.push_str(&a);
        assert_eq!(
            skipping.cores(),
            stepping.cores(),
            "{name}: (cycles, pc, asleep) of each core after {at} ms"
        );
        assert_eq!(
            skipping.machine.state_hash().expect("it hashes"),
            stepping.machine.state_hash().expect("it hashes"),
            "{name}: the machines' states differ after {at} ms"
        );
    }
    assert!(
        printed.contains(&format!("rp2350: {name}")),
        "{name}: the firmware never started: {printed:?}"
    );
    assert_eq!(stepping.skipped(), 0, "{name}: skipping is off on this one");
    let skipped = skipping.skipped();
    let total: u64 = skipping.cpus.iter().map(|cpu| cpu.cycles()).sum();
    eprintln!("{name}: {skipped} of {total} cycles were stepped over in {ms} ms");
    // Core 1 is asleep in the ROM from its first few hundred cycles on, in
    // every one of these, for at least the time it takes core 0 to boot.
    assert!(
        skipped > total / 8,
        "{name}: only {skipped} of {total} cycles were skipped"
    );
}

#[test]
fn a_board_asleep_is_the_same_board_skipped_or_stepped() {
    compare("hello", 150);
}

#[test]
fn sleeps_of_every_length_under_a_timer_and_a_second_core() {
    compare("timing", 700);
}

#[test]
fn two_cores_waking_each_other() {
    compare("multicore", 400);
}

#[test]
fn a_watchdog_reboot_in_the_middle() {
    compare("system", 400);
}
