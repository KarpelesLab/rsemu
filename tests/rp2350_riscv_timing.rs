//! **The RISC-V twin of `tests/rp2350_timing.rs`**: the same fixture source,
//! built for the Hazard3 cores (`build-sdk-riscv/`), on the `rp2350a-riscv`
//! board, held to the same assertions — the firmware is architecture-neutral
//! C, and what it measures and prints does not depend on which pair of
//! processors the chip is running on. Only the board's name, the corpus
//! directory and the processor type differ from that file; keep the two in
//! step. What follows is that file's own account.
//!
//! How long pico-sdk's waits take on the `rp2350a-riscv` board, measured by the
//! firmware itself (`tests/fixtures/rp2350-sdk/timing.c`) with the system
//! timer: `sleep_ms`, `sleep_us` and `busy_wait_us` of several lengths, and
//! how late an alarm's callback runs — alone, with a 1 ms repeating timer,
//! with a PWM wrap interrupt at 100 Hz and at 10 kHz, and with the second
//! core spinning and then sleeping in a loop of its own.
//!
//! On hardware a sleep returns within microseconds of its target whatever
//! else is happening. Here it did not: `rp.timer` was read where the
//! scheduling round began rather than where the reading core stood, so
//! `busy_wait_until` — the tail of every `sleep_until` — ended on a round
//! boundary, and an alarm armed mid-round was looked at when the round
//! closed. Every wait shorter than a round took a round (`sleep_us(50)`
//! measured 1000 µs), and `sleep_ms(105)` among other interrupts measured
//! 105 407 µs. `tests/rp2350_sleep.rs` is the same defect in a dozen
//! instructions; this is the proof that the SDK's own path is right.
//!
//! Neither the ROM nor the built fixture is in this repository; the test
//! runs when `RSEMU_RP2350_DIR` names the directory
//! `scripts/fetch-testdata.sh rp2350` left behind:
//!
//! ```sh
//! RSEMU_RP2350_DIR=testdata/rp2350 cargo test --release --test rp2350_timing -- --nocapture
//! ```

#![cfg(feature = "machine-rp2350a-riscv")]

use std::path::PathBuf;

use rsemu::core::clock::GlobalTime;
use rsemu::host::chardev::ports;
use rsemu::machine::catalog;

/// How far past its target a wait on core 0 may return, and how long after
/// its target an alarm's callback may read the time, in microseconds.
///
/// A microsecond is 150 processor cycles. What stands between the target and
/// the reading is `busy_wait_until`'s last trip round its loop and the call
/// that reads the time — a few dozen cycles — plus, for an alarm, exception
/// entry and the alarm pool's handler on the way to the callback (a few
/// hundred), plus whatever unrelated handler happened to run just then: the
/// PWM's is a few dozen cycles and a repeating timer's goes through the
/// alarm pool again. Three thousand cycles is room for several of those back
/// to back, and a thirtieth of the smallest error the defect produced.
const SLACK_US: u64 = 20;

/// The sets the fixture measures, in order.
const SETS: [&str; 6] = [
    "alone",
    "repeating",
    "pwm100",
    "pwm10k",
    "core1-spin",
    "core1-sleep",
];

/// The corpus directory, or `None` (with a note) when it was not fetched.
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

/// Run the fixture on the catalog's `rp2350a-riscv` and return what it printed up
/// to `done`.
fn run_fixture() -> Option<String> {
    let dir = corpus()?;
    let firmware =
        std::fs::read(dir.join("build-sdk-riscv/timing.bin")).expect("the built fixture");
    let rom =
        std::fs::read(dir.join("bootrom-a2/bootrom-combined.bin")).expect("the boot ROM image");
    let entry = catalog::machine("rp2350a-riscv").expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("bootrom", rom);
    options.realize.media.insert("firmware", firmware);
    let registry = catalog::registry().expect("a registry");
    let mut machine = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("rp2350a-riscv does not realize: {e}"));
    let console = ports::open(&options.realize.hosts, "console").expect("UART0 opened it");
    let mut out = String::new();
    for _ in 0..4000 {
        machine
            .run_for(GlobalTime::from_nanos(1_000_000))
            .expect("it runs");
        out.push_str(&String::from_utf8_lossy(&console.drain()));
        if out.contains("done\r\n") {
            break;
        }
    }
    Some(out)
}

/// Every `<set> <kind> <asked> <measured>` line of one set and kind.
fn measured(out: &str, set: &str, kind: &str) -> Vec<(u64, u64)> {
    out.lines()
        .filter_map(|line| {
            let mut words = line.split_whitespace();
            (words.next()? == set && words.next()? == kind).then_some(())?;
            Some((words.next()?.parse().ok()?, words.next()?.parse().ok()?))
        })
        .collect()
}

/// The number after `key` on the line starting with `line`.
fn count(out: &str, line: &str, key: &str) -> u64 {
    let text = out
        .lines()
        .find(|l| l.starts_with(line))
        .unwrap_or_else(|| panic!("no `{line}` line in {out:?}"));
    let mut words = text.split_whitespace().skip_while(|w| *w != key);
    words
        .nth(1)
        .and_then(|v| v.parse().ok())
        .unwrap_or_else(|| panic!("no `{key} <n>` in {text:?}"))
}

#[test]
fn pico_sdk_sleeps_and_alarms_keep_time_whatever_else_is_running() {
    let Some(out) = run_fixture() else { return };
    println!("{out}");
    assert!(out.contains("done\r\n"), "it did not finish: {out:?}");

    for set in SETS {
        // A wait: never short, and over by no more than the slack.
        for (kind, scale, lengths) in [
            ("sleep_ms", 1000, 3),
            ("sleep_us", 1, 4),
            ("busy_wait_us", 1, 3),
        ] {
            let waits = measured(&out, set, kind);
            assert_eq!(waits.len(), lengths, "{set} {kind}: {out:?}");
            for (asked, took) in waits {
                let asked = asked * scale;
                assert!(
                    (asked..=asked + SLACK_US).contains(&took),
                    "{set}: {kind} of {asked} us took {took} us"
                );
            }
        }
        // An alarm's callback: `late` is unsigned, so one that ran before
        // its target is out of range the other way.
        for kind in ["alarm-wfi", "alarm-spin"] {
            let alarms = measured(&out, set, kind);
            assert_eq!(alarms.len(), 3, "{set} {kind}: {out:?}");
            for (delay, late) in alarms {
                assert!(
                    late <= SLACK_US,
                    "{set}: the callback of a {delay} us alarm ran {late} us late ({kind})"
                );
            }
        }
    }

    // The background really was running. One set is 156.6 ms of waits and
    // then the time its lines take on the console — each `printf` waits for
    // its line to leave UART0, ten bits a character at the fixture's 921600
    // baud (a divisor of 10 + 11/64: 10.85 µs) — that many 1 ms callbacks,
    // 10 ms wraps and 100 µs wraps, give or take the ends.
    let set_us = |set: &str| {
        let chars: u64 = out
            .lines()
            .filter(|line| line.split_whitespace().next() == Some(set))
            .map(|line| line.trim_end_matches('\r').len() as u64 + 2)
            .sum();
        156_600 + chars * 1085 / 100
    };
    let callbacks = count(&out, "repeating callbacks", "callbacks");
    let want = set_us("repeating") / 1000;
    assert!(
        (want - 2..=want + 1).contains(&callbacks),
        "{callbacks} callbacks, want {want}"
    );
    let wraps = count(&out, "pwm100 wraps", "wraps");
    let want = set_us("pwm100") / 10_000;
    assert!(
        (want - 1..=want + 1).contains(&wraps),
        "{wraps} wraps at 100 Hz, want {want}"
    );
    let wraps = count(&out, "pwm10k wraps", "wraps");
    let want = set_us("pwm10k") / 100;
    assert!(
        (want - 5..=want + 5).contains(&wraps),
        "{wraps} wraps at 10 kHz, want {want}"
    );
    assert!(count(&out, "core1 spins", "spins") > 100_000);

    // Core 1's own 700 µs sleeps, while core 0 was measuring. Core 1's
    // alarm goes through the default alarm pool, which is core 0's — an
    // interrupt forced on core 0 to add it, and `SEV` back to end core 1's
    // `WFE` when it fires. Each of those two hops is one core waking the
    // other, and the scheduler runs the cores of a round one after the
    // other, so each used to land on a round boundary and these sleeps ran
    // up to 1300 µs over. The board's cores are coupled now (`interleave`,
    // `core::sched::TickCursor::couple`): a wake-up reaches a sleeping core
    // on its own cycle, and these are held to what core 0's are.
    let sleeps = count(&out, "core1 sleeps", "sleeps");
    let worst = count(&out, "core1 sleeps", "worst");
    // A set is 156.6 ms of waits, the calls between them and its lines on
    // the console; the count is read a moment after it ends.
    let set = set_us("core1-sleep");
    assert!(
        (set / (700 + SLACK_US)..=set / 700 + 2).contains(&sleeps),
        "core 1 slept {sleeps} times in {set} us"
    );
    assert!(
        worst <= SLACK_US,
        "core 1's worst sleep_us(700) was {worst} us over"
    );
}
