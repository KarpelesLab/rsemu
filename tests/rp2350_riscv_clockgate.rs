//! `tests/rp2350_clockgate.rs` on the `rp2350a-riscv` board: the top-level
//! clock gates and the SLEEP state, as the same firmware, built for the
//! Hazard3 cores, uses them (datasheet §6.5.1, §6.5.2).
//!
//! ```sh
//! RSEMU_RP2350_DIR=testdata/rp2350 cargo test --release --test rp2350_riscv_clockgate -- --nocapture
//! ```
//!
//! `tests/fixtures/rp2350-sdk/clockgate.c` sleeps three times and measures
//! each sleep with TIMER0, with the always-on timer and with a free-running
//! PWM counter:
//!
//! | sleep | `SLEEP_EN` | TIMER0 | PWM |
//! | --- | --- | --- | --- |
//! | deep, until a TIMER0 alarm 20 ms on | `CLK_REF_TICKS`, `CLK_SYS_TIMER0` | 20 ms | stood still |
//! | deep, until the always-on alarm 30 ms on | `CLK_REF_POWMAN` | stood still | stood still |
//! | `wfi` without deep sleep, the same alarm | the same | 30 ms | counted |
//!
//! The first two are pico-extras' `sleep_goto_sleep_for` and
//! `sleep_goto_sleep_until`: core 0 asleep in `wfi` with `msleep.POWERDOWN`
//! (pico-extras' `processor_deep_sleep` on RISC-V), core 1 in the boot ROM's
//! `h3.block` wait, which sets `POWERDOWN` and `SLEEPONBLOCK`. The third never enters SLEEP, so
//! `WAKE_EN` stays in force. While the second lasts the test reads
//! `ENABLED0/1` from outside — they read `SLEEP_EN` — and watches TIMER0
//! stand still.

#![cfg(feature = "machine-rp2350a-riscv")]

use std::path::PathBuf;
use std::sync::Arc;

use rsemu::core::Captured;
use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::cpu::riscv::Hart;
use rsemu::host::chardev::{CharPort, ports};
use rsemu::machine::{Machine, catalog};

const MACHINE: &str = "rp2350a-riscv";
const CORPUS: &str = "build-sdk-riscv";

const CLOCKS_ENABLED0: u64 = 0x4001_00bc;
const CLOCKS_ENABLED1: u64 = 0x4001_00c0;
const TIMER0_TIMERAWL: u64 = 0x400b_0028;
/// `CLOCKS_SLEEP_EN0_CLK_REF_POWMAN_BITS`.
const CLK_REF_POWMAN: u64 = 1 << 23;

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
    out: String,
}

fn board(rom_dir: &str, revision: u64) -> Option<Board> {
    let dir = corpus()?;
    let rom = std::fs::read(dir.join(rom_dir).join("bootrom-combined.bin")).expect("the ROM");
    let firmware = std::fs::read(dir.join(CORPUS).join("clockgate.bin")).expect("clockgate.bin");
    let entry = catalog::machine(MACHINE).expect("this build ships the board");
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
        .unwrap_or_else(|e| panic!("{MACHINE} does not realize: {e}"));
    let console = ports::open(&options.realize.hosts, "console").expect("UART0 opened it");
    Some(Board {
        machine,
        cpus: cores.all(),
        console,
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

    /// Whether `needle` is on the console with the rest of its line: the
    /// UART takes line time per character, so a prefix can arrive before
    /// the numbers that follow it.
    fn has_line(&self, needle: &str) -> bool {
        self.out
            .find(needle)
            .is_some_and(|at| self.out[at..].contains('\n'))
    }

    /// Run until `needle`'s whole line is on the console; panics after `ms`.
    #[track_caller]
    fn until(&mut self, needle: &str, ms: u64) {
        for _ in 0..ms {
            if self.has_line(needle) {
                return;
            }
            self.run_ms(1);
        }
        assert!(
            self.has_line(needle),
            "no `{needle}` in {ms} ms:\n{}\ncores at {:x?}",
            self.out,
            self.cpus.iter().map(|c| c.pc()).collect::<Vec<_>>()
        );
    }

    fn peek(&self, addr: u64) -> u64 {
        self.machine
            .space("mem")
            .expect("mem")
            .read(addr, Width::U32, MemAttrs::DEBUG)
            .expect("a word read")
    }
}

/// The decimal after `key=` on the line that starts with `prefix`.
fn number(out: &str, prefix: &str, key: &str) -> u64 {
    let line = out
        .lines()
        .find(|line| line.starts_with(prefix))
        .unwrap_or_else(|| panic!("no `{prefix}` line in:\n{out}"));
    let value = line
        .split_whitespace()
        .filter_map(|pair| pair.split_once('='))
        .find(|(k, _)| *k == key)
        .unwrap_or_else(|| panic!("no `{key}` in `{line}`"))
        .1;
    u64::from_str_radix(value, if key.starts_with("enabled") { 16 } else { 10 })
        .unwrap_or_else(|e| panic!("`{line}`: {e}"))
}

fn run(rom_dir: &str, revision: u64) {
    let Some(mut b) = board(rom_dir, revision) else {
        return;
    };
    b.until("awake:", 1000);
    // Awake, `ENABLED` is `WAKE_EN`: everything, at reset.
    b.until("timer: sleeping", 100);
    assert_eq!(number(&b.out, "awake:", "enabled0"), 0xffff_ffff);
    assert_eq!(number(&b.out, "awake:", "enabled1"), 0x7fff_ffff);

    // 1: the timer's gates open, the PWM's closed.
    b.until("timer: woke", 100);
    let us = number(&b.out, "timer: woke", "us");
    let aon = number(&b.out, "timer: woke", "aon_ms");
    let pwm = number(&b.out, "timer: woke", "pwm");
    assert!(
        (20_000..=20_100).contains(&us),
        "{us} us on a running timer"
    );
    assert!((19..=21).contains(&aon), "{aon} ms on the always-on timer");
    assert!(pwm <= 5, "a PWM whose clock was gated counted {pwm}");

    // 2: only POWMAN's clock. Inside it, ENABLED reads SLEEP_EN and the
    // timer does not move.
    b.until("aon: sleeping", 100);
    b.run_ms(10);
    assert!(!b.out.contains("aon: woke"), "{}", b.out);
    assert_eq!(b.peek(CLOCKS_ENABLED0), CLK_REF_POWMAN, "ENABLED0 asleep");
    assert_eq!(b.peek(CLOCKS_ENABLED1), 0, "ENABLED1 asleep");
    let before = b.peek(TIMER0_TIMERAWL);
    b.run_ms(5);
    assert_eq!(b.peek(TIMER0_TIMERAWL), before, "TIMER0 stands still");
    b.until("aon: woke", 100);
    let us = number(&b.out, "aon: woke", "us");
    let aon = number(&b.out, "aon: woke", "aon_ms");
    let pwm = number(&b.out, "aon: woke", "pwm");
    assert!(us <= 20, "{us} us on a timer whose clock was gated");
    assert!((30..=31).contains(&aon), "{aon} ms on the always-on timer");
    assert!(pwm <= 5, "a PWM whose clock was gated counted {pwm}");

    // 3: the same gates, no deep sleep: no SLEEP state, nothing stops.
    b.until("light: woke", 100);
    let us = number(&b.out, "light: woke", "us");
    let pwm = number(&b.out, "light: woke", "pwm");
    assert!((29_000..=31_000).contains(&us), "{us} us awake");
    assert!(pwm > 15_000, "a running PWM counted only {pwm}");
    b.until("done", 100);
    // Awake again, ENABLED is WAKE_EN once more.
    assert_eq!(b.peek(CLOCKS_ENABLED0), 0xffff_ffff);
    eprintln!("{}", b.out);
}

#[test]
fn the_clock_gates_stop_what_sleep_en_leaves_out_on_a2() {
    run("bootrom-a2", 2);
}

#[test]
fn the_clock_gates_stop_what_sleep_en_leaves_out_on_a4() {
    run("bootrom-a4", 3);
}
