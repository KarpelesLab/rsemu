//! **The RISC-V twin of `tests/rp2350_multicore.rs`**: the same fixture source,
//! built for the Hazard3 cores (`build-sdk-riscv/`), on the `rp2350a-riscv`
//! board, held to the same assertions — the firmware is architecture-neutral
//! C, and what it measures and prints does not depend on which pair of
//! processors the chip is running on. Only the board's name, the corpus
//! directory and the processor type differ from that file; keep the two in
//! step. What follows is that file's own account.
//!
//! What one core of the `rp2350a-riscv` board does to the other, and how long it
//! takes to get there, measured by pico-sdk firmware itself
//! (`tests/fixtures/rp2350-sdk/multicore.c`) with the system timer: core 1's
//! own `sleep_us`, a ping-pong through the inter-core FIFO, a `queue_t`
//! between a blocking producer and a blocking consumer, a semaphore and a
//! mutex handed to a core blocked on them, and `multicore_lockout`.
//!
//! Every one of these is a core asleep in `WFE` being woken by the other —
//! a `SEV` after an unlock, the FIFO's interrupt — and on hardware each
//! takes a microsecond or a few. The scheduler gives each core one turn a
//! round, so before the cores were coupled (`interleave` on `cpu.riscv`,
//! `core::sched::TickCursor::couple`) each wake-up landed on a round
//! boundary: a FIFO round trip took 1.33 ms, a queue item 333 µs, a
//! lockout 1.8 ms to start, and core 1's `sleep_us(700)` overran by up to
//! 1300 µs. `tests/rp2350_crosscore.rs` is
//! the same thing in a dozen instructions; this is the SDK's own paths.
//!
//! Neither the ROM nor the built fixture is in this repository; the test
//! runs when `RSEMU_RP2350_DIR` names the directory
//! `scripts/fetch-testdata.sh rp2350` left behind:
//!
//! ```sh
//! RSEMU_RP2350_DIR=testdata/rp2350 cargo test --release --test rp2350_multicore -- --nocapture
//! ```

#![cfg(feature = "machine-rp2350a-riscv")]

use std::path::PathBuf;

use rsemu::core::clock::GlobalTime;
use rsemu::host::chardev::ports;
use rsemu::machine::catalog;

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
/// to `done`, and the machine's state hash where it stopped.
fn run_fixture() -> Option<(String, u64)> {
    let dir = corpus()?;
    let firmware =
        std::fs::read(dir.join("build-sdk-riscv/multicore.bin")).expect("the built fixture");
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
    let hash = machine.state_hash().expect("deterministic threading");
    Some((out, hash))
}

/// The number after `key` on the line starting with `line`.
fn number(out: &str, line: &str, key: &str) -> u64 {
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

/// How far past its target a sleep on core 1 may return, in microseconds.
///
/// What `tests/rp2350_timing.rs` allows core 0, and for its reasons. Core 1
/// makes two hops core 0 does not — the interrupt it forces on core 0 to
/// have its alarm added to core 0's pool, and the `SEV` that comes back
/// when it fires — and each is exact to the instruction while the core it
/// is aimed at is asleep and within a slice, two microseconds, when it is
/// executing. Measured: 0 µs, every time.
const SLEEP_SLACK_US: u64 = 20;

/// The longest a hand-off to a core blocked on a lock may take, and the
/// furthest *before* the release the waiter may read the time, in
/// microseconds.
///
/// Measured: 0 µs. The second bound is not zero because of what taking
/// turns means for memory: two cores both executing stand up to a slice
/// apart, so the one behind can read a word the other stored up to two
/// microseconds before, on its own clock, it was stored. That is the whole
/// of what coupling leaves inexact, and it is below what this timer shows.
const HANDOFF_US: i64 = 3;

#[test]
fn pico_sdk_hand_offs_between_the_cores_take_microseconds() {
    let Some((out, hash)) = run_fixture() else {
        return;
    };
    println!("{out}");
    assert!(out.contains("done\r\n"), "it did not finish: {out:?}");

    // Core 1's sleeps, with core 0 asleep and with core 0 spinning: never
    // short — which would be a very large number here — and over by no more
    // than the slack.
    for tag in ["idle", "busy"] {
        for asked in [50, 700, 2500] {
            let line = format!("core1 sleep_us {tag} {asked} ");
            let worst = number(&out, &line, "worst");
            assert!(
                worst <= SLEEP_SLACK_US,
                "core 1's worst sleep_us({asked}) with core 0 {tag} was {worst} us over"
            );
        }
    }

    // A round trip through the FIFO: two pushes, two wake-ups from `WFE`
    // and two pops. The SDK inlines all of it, so a trip is some forty
    // instructions a core, one core after the other: measured 312 ns, 47
    // processor cycles. That is what this model's cycle counts make of the
    // code — it charges no wake-up latency and no flash access time, so the
    // hardware will be somewhat slower — and it is four thousand times
    // nearer than the two rounds, 1.33 ms, a trip took uncoupled. The
    // bounds are a core's own share of the work below and five times the
    // measurement above.
    assert_eq!(number(&out, "ping trips", "value"), 500);
    let trip = number(&out, "ping trips", "ns_per_trip");
    assert!(
        (150..=1_500).contains(&trip),
        "a FIFO round trip took {trip} ns"
    );

    // Two thousand items through a queue of four: every item arrived, and
    // in a time that says neither end waited a round for the other.
    // Measured 1.1 µs an item — spin locks, a copy and a `SEV` at each end
    // — against 333 µs uncoupled.
    assert_eq!(number(&out, "queue items", "sum"), 2000 * 2001 / 2);
    let item = number(&out, "queue items", "ns_per_item");
    assert!((200..=4_000).contains(&item), "a queue item took {item} ns");

    // A semaphore and a mutex released to a core blocked on them, from the
    // release to the waiter reading the time. The differences are signed:
    // see `HANDOFF_US`.
    for what in ["sem", "mutex"] {
        let line = format!("{what} handoffs");
        for key in ["best", "worst"] {
            let late = number(&out, &line, key) as u32 as i32;
            assert!(
                (-HANDOFF_US..=HANDOFF_US).contains(&i64::from(late)),
                "a {what} hand-off took {late} us ({key})"
            );
        }
    }

    // Locking the other core out and letting it go: an interrupt through
    // the FIFO and an answer through it, with the victim asleep and with it
    // executing. Measured 3 µs to start — exception entry, the handler,
    // the answer — and 1 µs to end; 1.8 ms and 0.7 ms to start uncoupled.
    for tag in ["asleep", "busy"] {
        let line = format!("lockout {tag}");
        let (start, end) = (number(&out, &line, "start"), number(&out, &line, "end"));
        assert!(
            start <= 10 && end <= 10,
            "a lockout with the victim {tag} took {start} us to start and {end} us to end"
        );
    }
    assert!(number(&out, "core1 spins", "spins") > 1_000);

    // The same firmware on the same board is the same machine.
    let (again, hash_again) = run_fixture().expect("the corpus was there a moment ago");
    assert_eq!(out, again);
    assert_eq!(hash, hash_again);
}
