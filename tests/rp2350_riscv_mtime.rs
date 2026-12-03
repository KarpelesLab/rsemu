//! **The RISC-V twin of `tests/rp2350_mtime.rs`**: the same fixture source,
//! built for the Hazard3 cores (`build-sdk-riscv/`), on the `rp2350a-riscv`
//! board, held to the same assertions. Only the board's name and the corpus
//! directory differ from that file; keep the two in step. What follows is
//! that file's own account.
//!
//! The SIO's RISC-V platform timer on the `rp2350a` board, through
//! pico-sdk's `hardware_riscv_platform_timer` (`tests/fixtures/rp2350-sdk/
//! mtime.c`) started by the real boot ROM: `MTIME` counts the 1 µs `RISCV`
//! tick that `runtime_init` starts, stands still with `EN` clear, counts on
//! from a written value, and a core's `MTIMECMP` raises `SIO_IRQ_MTIMECMP`
//! on the tick of the match, waking a core in `WFI`.
//!
//! Neither the ROM nor the built fixture is in this repository; the test
//! runs when `RSEMU_RP2350_DIR` names the directory
//! `scripts/fetch-testdata.sh rp2350` left behind:
//!
//! ```sh
//! RSEMU_RP2350_DIR=testdata/rp2350 cargo test --release --test rp2350_riscv_mtime -- --nocapture
//! ```

#![cfg(feature = "machine-rp2350a-riscv")]

use std::path::PathBuf;

use rsemu::core::clock::GlobalTime;
use rsemu::host::chardev::ports;
use rsemu::machine::catalog;

/// The board this file is about, and where its firmware was built.
const BOARD: &str = "rp2350a-riscv";
const BUILD: &str = "build-sdk-riscv";

fn source() -> String {
    let entry = catalog::machine(BOARD).expect("this build ships the board");
    entry.source.to_string()
}

/// The corpus directory, or `None` (with a note) when it was not fetched.
fn corpus() -> Option<PathBuf> {
    let Some(dir) = std::env::var_os("RSEMU_RP2350_DIR") else {
        eprintln!("RSEMU_RP2350_DIR is not set: skipping (scripts/fetch-testdata.sh rp2350)");
        return None;
    };
    let dir = PathBuf::from(dir);
    if !dir.join(BUILD).join("mtime.bin").is_file() {
        eprintln!(
            "{} has no {BUILD}/mtime.bin: skipping (scripts/fetch-testdata.sh rp2350 builds it)",
            dir.display()
        );
        return None;
    }
    Some(dir)
}

#[test]
fn the_platform_timer_counts_and_interrupts() {
    let Some(dir) = corpus() else { return };
    let firmware = std::fs::read(dir.join(BUILD).join("mtime.bin")).expect("the built fixture");
    let rom =
        std::fs::read(dir.join("bootrom-a2/bootrom-combined.bin")).expect("the boot ROM image");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("bootrom", rom);
    options.realize.media.insert("firmware", firmware);
    let registry = catalog::registry().expect("a registry");
    let mut machine = rsemu::machine::build(BOARD, &source(), &registry, &options)
        .unwrap_or_else(|e| panic!("{BOARD} does not realize: {e}"));
    let console = ports::open(&options.realize.hosts, "console").expect("UART0 opened it");

    let mut out = String::new();
    for _ in 0..3000 {
        machine
            .run_for(GlobalTime::from_nanos(1_000_000))
            .expect("it runs");
        out.push_str(&String::from_utf8_lossy(&console.drain()));
        if out.contains("done\r\n") {
            break;
        }
    }
    println!("{out}");
    assert!(out.contains("done\r\n"), "it did not finish: {out:?}");
    let has = |line: &str| {
        assert!(out.lines().any(|l| l == line), "missing {line:?} in {out}");
    };
    let number = |prefix: &str, after: &str| -> u64 {
        let line = out
            .lines()
            .find(|l| l.starts_with(prefix))
            .unwrap_or_else(|| panic!("no {prefix:?} line in {out}"));
        let rest = &line[line.find(after).expect("the field") + after.len()..];
        rest.split(' ').next().unwrap().parse().expect("a number")
    };

    // MTIME_CTRL at its reset value: EN, both DBGPAUSE bits.
    has("ctrl=d");
    // A microsecond a count: ten thousand of each, to within the reads.
    let counted = number("counted ", "counted ");
    let us = number("counted ", "in ");
    assert!(counted.abs_diff(us) <= 2, "{counted} counts in {us} us");
    assert!((10_000..=10_010).contains(&us), "{us}");
    // Stopped, nothing; running again, a millisecond.
    let stopped = number("stopped ", "stopped ");
    let then = number("stopped ", "then ");
    assert_eq!(stopped, 0);
    assert!((1000..=1003).contains(&then), "{then}");
    has("set hi=12345 lo>=100 1");
    // The comparator matched on its tick: the handler read MTIME at most a
    // count or two past it, 500 us after arming.
    has("fired=1 late=0 after=500 us");
    let late = number("woke=", "late=");
    assert!(late <= 1, "woke {late} counts late");
    has("woke=2 late=0");
}
