//! The RP2350's low-power states on the `rp2350a` board, as pico-sdk
//! firmware enters and leaves them (datasheet §6.2 and §6.5).
//!
//! ```sh
//! RSEMU_RP2350_DIR=testdata/rp2350 cargo test --release --test rp2350_lowpower -- --nocapture
//! ```
//!
//! `tests/fixtures/rp2350-sdk/lowpower.c` puts the chip's clocks on one
//! oscillator and stops it — `xosc_dormant`, then the ring oscillator's
//! `DORMANT` register — four times, timing each sleep with the always-on
//! timer, which keeps counting, and with TIMER0, which counts a clock that
//! has stopped. The test is the outside world: it raises a pin some
//! milliseconds after the firmware says it is going to sleep.
//!
//! | sleep | wakes on | the always-on timer says | TIMER0 says |
//! | --- | --- | --- | --- |
//! | crystal dormant | GPIO 6 rising, 40 ms later | at least 40 ms | almost nothing |
//! | crystal dormant | the always-on alarm, 30 ms on | 30 ms and the crystal's start-up | almost nothing |
//! | ring oscillator dormant | GPIO 7 high, 20 ms later | at least 20 ms | — |
//! | the same again | the level, still high | nothing: it never slept | — |
//!
//! Then it asks POWMAN to power the switched core down with an alarm 80 ms
//! out. Nothing executes until the alarm; the pin it left driving stays
//! high; and what boots next is the ROM, from a chip-level reset that
//! `CHIP_RESET` calls a power-down and `LAST_SWCORE_PWRUP` blames on the
//! alarm, with POWMAN's scratch registers and its clock intact.
//!
//! The last test holds the board dormant for a minute: it executes
//! nothing, so the host pays for the scheduler's rounds and no more, as it
//! does for a board asleep in `wfi`.

#![cfg(feature = "machine-rp2350a")]

use std::path::PathBuf;
use std::sync::Arc;

use rsemu::core::Captured;
use rsemu::core::clock::GlobalTime;
use rsemu::cpu::arm::v7m::ArmV7m;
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
    cpus: Vec<Arc<ArmV7m>>,
    console: Arc<CharPort>,
    pins: Arc<PinBank>,
    out: String,
}

fn board(rom_dir: &str, revision: u64) -> Option<Board> {
    let dir = corpus()?;
    let rom = std::fs::read(dir.join(rom_dir).join("bootrom-combined.bin")).expect("the ROM");
    let firmware = std::fs::read(dir.join("build-sdk/lowpower.bin")).expect("lowpower.bin");
    let entry = catalog::machine("rp2350a").expect("this build ships the board");
    let cores: Arc<Captured<ArmV7m>> = Arc::new(Captured::new());
    let kept = Arc::clone(&cores);
    let mut bindings = catalog::bindings().expect("this build's bindings");
    bindings.replace("cpu.arm.v7m", move |props| {
        let cpu = Arc::new(ArmV7m::from_props(props)?);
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
        .unwrap_or_else(|e| panic!("rp2350a does not realize: {e}"));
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

    /// Run until the line with `needle` is on the console; panics after
    /// `ms`.
    #[track_caller]
    fn until(&mut self, needle: &str, ms: u64) {
        // The whole line: the UART sends it a character at a time.
        let line = |out: &str| {
            out.find(needle)
                .is_some_and(|at| out[at..].contains("\r\n"))
        };
        for _ in 0..ms {
            if line(&self.out) {
                return;
            }
            self.run_ms(1);
        }
        assert!(
            line(&self.out),
            "no `{needle}` in {ms} ms:\n{}\n{}",
            self.out,
            self.whereabouts()
        );
    }

    fn whereabouts(&self) -> String {
        self.cpus
            .iter()
            .enumerate()
            .map(|(n, cpu)| format!("core {n}: pc={:#010x} lr={:#010x}", cpu.pc(), cpu.reg(14)))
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

/// The same, for a hexadecimal field.
fn hex(out: &str, prefix: &str, key: &str) -> u64 {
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
    u64::from_str_radix(value, 16).unwrap_or_else(|e| panic!("`{line}`: {e}"))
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
    // The alarm was armed before `alarm: sleeping` was printed, and that
    // line takes 1.5 ms on UART0 before the measurement starts.
    assert!((28..=45).contains(&aon), "{aon} ms on the always-on timer");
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

    // 4: the switched core powered down for 80 ms.
    b.until("powering down", 200);
    assert!(!b.out.contains("refused"), "{}", b.out);
    b.run_ms(55);
    assert!(!b.out.contains("stage 1"), "nothing runs without power");
    assert!(b.pins.pin_level(4), "an isolated pad holds its level");
    b.until("standing:", 500);
    let stage = "stage 1:";
    assert_eq!(
        hex(&b.out, stage, "chip_reset"),
        0x0200_0000,
        "HAD_SWCORE_PD"
    );
    assert_eq!(hex(&b.out, stage, "last_pwrup"), 0x40, "the alarm");
    assert_eq!(hex(&b.out, stage, "state") & 0xff, 0, "everything is on");
    assert_eq!(hex(&b.out, stage, "aon1"), 0x5ca1_ab1e, "POWMAN's scratch");
    assert_eq!(
        hex(&b.out, stage, "pad4"),
        0x116,
        "every pad comes back isolated"
    );
    // Eighty milliseconds without power, then the ROM's boot (about 60 ms
    // with the A2 image and 200 ms with A4, as it runs here) and the SDK's
    // start-up before the firmware can look at the clock again.
    let slept = number(&b.out, stage, "slept_ms");
    assert!(
        (80..=600).contains(&slept),
        "{slept} ms across the power-down"
    );
    assert!(b.pins.pin_level(4), "and its pin has not moved");

    // 5: a GPIO power-up source already standing — GPIO 9 pulled up, high
    // wakes — makes POWMAN ignore the request (REQ_IGNORED), and
    // CURRENT_PWRUP_REQ names it.
    let line = b.out.lines().find(|l| l.starts_with("standing:")).unwrap();
    assert!(!line.contains("rc=0 "), "{line}");
    assert_eq!(hex(&b.out, "standing:", "req"), 1 << 2, "PWRUP1");

    // 6: down again with SRAM1 kept and GPIO 8 rising the only way back.
    b.until("gpio: powering down", 200);
    b.run_ms(30);
    assert!(!b.out.contains("stage 2"), "nothing wakes it but the pin");
    b.pins.set_external(8, Some(true));
    b.until("done", 500);
    eprintln!("{}", b.out);
    let stage = "stage 2:";
    assert_eq!(
        hex(&b.out, stage, "chip_reset"),
        0x0200_0000,
        "HAD_SWCORE_PD"
    );
    assert_eq!(hex(&b.out, stage, "last_pwrup"), 0x02, "PWRUP0");
    assert_eq!(
        hex(&b.out, stage, "sram1"),
        0x5a5a_0001,
        "SRAM1 kept its power"
    );
    assert_ne!(hex(&b.out, stage, "sram0"), 0x5a5a_0000, "SRAM0 lost its");
}

#[test]
fn dormant_and_powered_down_firmware_wakes_when_the_part_would_on_a2() {
    run("bootrom-a2", 2);
}

#[test]
fn dormant_and_powered_down_firmware_wakes_when_the_part_would_on_a4() {
    run("bootrom-a4", 3);
}

/// Composes with idle skipping: with both cores held there is nothing to
/// interpret, so a dormant board costs the host what one asleep in `wfi`
/// does — the scheduler's rounds — and guest time goes by a few hundred
/// times faster than the wall clock. A minute of it here, and the sleep
/// is still the same sleep at the end: the pin ends it.
#[test]
fn a_minute_dormant_is_still_one_sleep() {
    let Some(mut b) = board("bootrom-a2", 2) else {
        return;
    };
    b.until("pin: sleeping", 500);
    b.run_ms(5);
    let started = std::time::Instant::now();
    b.machine
        .run_for(GlobalTime::from_nanos(60_000_000_000))
        .expect("it runs");
    eprintln!("a minute dormant: {:?} of host time", started.elapsed());
    b.run_ms(1);
    assert!(!b.out.contains("pin: woke"));
    b.pins.set_external(6, Some(true));
    b.until("pin: woke", 100);
    let aon = number(&b.out, "pin: woke", "aon_ms");
    let us = number(&b.out, "pin: woke", "timer_us");
    assert!(aon >= 60_000, "{aon} ms on the always-on timer");
    assert!(us < 2_000, "{us} us on a timer whose clock had stopped");
}
