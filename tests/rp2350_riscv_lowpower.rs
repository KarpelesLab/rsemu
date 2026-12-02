//! `tests/rp2350_lowpower.rs` on the `rp2350a-riscv` board: the DORMANT
//! state as the same firmware, built for the Hazard3 cores, enters and
//! leaves it.
//!
//! ```sh
//! RSEMU_RP2350_DIR=testdata/rp2350 cargo test --release --test rp2350_riscv_lowpower -- --nocapture
//! ```
//!
//! What firmware can observe is the same as on the Arm board: the
//! oscillator stops, `STABLE` reads 0, the timers stand still, and the sleep
//! ends when the pin or the always-on alarm says so. What differs is under
//! it. The Hazard3 model has no `hold` input, so the harts are not stopped:
//! pico-sdk's wait for `STABLE` is executed rather than skipped, and a
//! dormant RISC-V board costs the host a busy loop. For the same reason
//! POWMAN cannot power the switched core down here and the firmware does
//! not ask it to.

#![cfg(feature = "machine-rp2350a-riscv")]

use std::path::PathBuf;
use std::sync::Arc;

use rsemu::core::Captured;
use rsemu::core::clock::GlobalTime;
use rsemu::cpu::riscv::Hart;
use rsemu::dev::rp2::pins::{PIN_BANK, PinBank};
use rsemu::host::chardev::{CharPort, ports};
use rsemu::machine::{Machine, catalog};

/// The corpus directory, or `None` (with a note) when it was not fetched.
fn corpus() -> Option<PathBuf> {
    let Some(dir) = std::env::var_os("RSEMU_RP2350_DIR") else {
        eprintln!("RSEMU_RP2350_DIR is not set: skipping (scripts/fetch-testdata.sh rp2350)");
        return None;
    };
    Some(PathBuf::from(dir))
}

struct Board {
    machine: Machine,
    cpus: Vec<Arc<Hart>>,
    console: Arc<CharPort>,
    pins: Arc<PinBank>,
    out: String,
}

fn board(rom_dir: &str, revision: u64) -> Option<Board> {
    let dir = corpus()?;
    let rom = std::fs::read(dir.join(rom_dir).join("bootrom-combined.bin")).expect("the ROM");
    let firmware = std::fs::read(dir.join("build-sdk-riscv/lowpower.bin")).expect("lowpower.bin");
    let entry = catalog::machine("rp2350a-riscv").expect("this build ships the board");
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
        .with_bindings(bindings)
        .with_param("revision", revision.to_string());
    options.realize.media.insert("bootrom", rom);
    options.realize.media.insert("firmware", firmware);
    let registry = catalog::registry().expect("a registry");
    let machine = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("rp2350a-riscv does not realize: {e}"));
    let console = ports::open(&options.realize.hosts, "console").expect("UART0 opened it");
    let pins = machine
        .device("io_bank0")
        .expect("io_bank0")
        .device()
        .export(PIN_BANK)
        .and_then(|export| export.opaque().cloned())
        .and_then(|handle| handle.downcast::<PinBank>().ok())
        .expect("the bank is published");
    Some(Board {
        machine,
        cpus: cores.all(),
        console,
        pins,
        out: String::new(),
    })
}

impl Board {
    fn run_ms(&mut self, ms: u64) {
        for _ in 0..ms {
            self.machine
                .run_for(GlobalTime::from_nanos(1_000_000))
                .expect("it runs");
            self.out
                .push_str(&String::from_utf8_lossy(&self.console.drain()));
        }
    }

    /// Run until `needle` is on the console; panics after `ms`.
    #[track_caller]
    fn until(&mut self, needle: &str, ms: u64) {
        for _ in 0..ms {
            if self.out.contains(needle) {
                return;
            }
            self.run_ms(1);
        }
        assert!(
            self.out.contains(needle),
            "no `{needle}` in {ms} ms:\n{}\n{}",
            self.out,
            self.whereabouts()
        );
    }

    fn whereabouts(&self) -> String {
        self.cpus
            .iter()
            .enumerate()
            .map(|(n, cpu)| {
                format!(
                    "core {n}: pc={:#010x} ra={:#010x}",
                    cpu.pc(),
                    cpu.x(1) as u32
                )
            })
            .collect::<Vec<_>>()
            .join("\n")
    }
}

/// The decimal after `key=` on the line that starts with `prefix`.
fn number(out: &str, prefix: &str, key: &str) -> u64 {
    let line = out
        .lines()
        .find(|line| line.starts_with(prefix))
        .unwrap_or_else(|| panic!("no `{prefix}` line in:\n{out}"));
    line.split_whitespace()
        .filter_map(|pair| pair.split_once('='))
        .find(|(k, _)| *k == key)
        .unwrap_or_else(|| panic!("no `{key}` in `{line}`"))
        .1
        .parse()
        .unwrap_or_else(|e| panic!("`{line}`: {e}"))
}

fn run(rom_dir: &str, revision: u64) {
    let Some(mut b) = board(rom_dir, revision) else {
        return;
    };

    // 1: dormant on the crystal until GPIO 6 rises.
    b.until("pin: sleeping", 500);
    b.run_ms(40);
    assert!(!b.out.contains("pin: woke"));
    b.pins.set_external(6, Some(true));
    b.until("pin: woke", 100);
    b.pins.set_external(6, Some(false));
    let (aon, us) = (
        number(&b.out, "pin: woke", "aon_ms"),
        number(&b.out, "pin: woke", "timer_us"),
    );
    // Forty milliseconds asleep and the crystal's start-up (6 ms, pico-sdk's
    // STARTUP delay) on the clock that kept running; next to nothing on the
    // one that stopped.
    assert!((40..=60).contains(&aon), "{aon} ms on the always-on timer");
    assert!(us < 2_000, "{us} us on a timer whose clock had stopped");

    // 2: until the always-on alarm, 30 ms on.
    b.until("alarm: woke", 200);
    let (aon, us) = (
        number(&b.out, "alarm: woke", "aon_ms"),
        number(&b.out, "alarm: woke", "timer_us"),
    );
    assert!((30..=45).contains(&aon), "{aon} ms on the always-on timer");
    assert!(us < 2_000, "{us} us on a timer whose clock had stopped");

    // 3: dormant on the ring oscillator until GPIO 7 is high — and it stays
    // high, so the second attempt does not sleep.
    b.until("level: sleeping", 200);
    b.run_ms(20);
    assert!(!b.out.contains("level: woke"));
    b.pins.set_external(7, Some(true));
    b.until("again: woke", 100);
    b.pins.set_external(7, None);
    let aon = number(&b.out, "level: woke", "aon_ms");
    assert!((20..=30).contains(&aon), "{aon} ms on the always-on timer");
    let aon = number(&b.out, "again: woke", "aon_ms");
    assert!(aon <= 1, "a level that is already there: {aon} ms");

    // The Arm firmware goes on to power the switched core down; this one
    // is finished.
    b.until("done", 500);
    eprintln!("{}", b.out);
}

#[test]
fn dormant_firmware_wakes_when_the_part_would_on_a2() {
    run("bootrom-a2", 2);
}

#[test]
fn dormant_firmware_wakes_when_the_part_would_on_a4() {
    run("bootrom-a4", 3);
}
