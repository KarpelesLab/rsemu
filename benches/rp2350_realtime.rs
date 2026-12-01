//! What ten seconds of an `rp2350a` cost the host, by what its firmware is
//! doing — and whether idle skipping (`core::idle`, the `idle-skip` property
//! of `cpu.arm.v7m`) changed anything but that cost.
//!
//! `benches/board_realtime.rs` times the STM32 boards under firmware it
//! assembles itself. This board boots Raspberry Pi's mask ROM and runs
//! pico-sdk programs, neither of which is in the repository, so this one
//! runs only when `RSEMU_RP2350_DIR` names the directory
//! `scripts/fetch-testdata.sh rp2350` left behind, and prints a note and
//! exits otherwise.
//!
//! # What it runs
//!
//! One row per firmware shape, each twice — the board as the catalog ships
//! it but with idle skipping forced off, then forced on:
//!
//! | row | what the firmware ends up doing |
//! | --- | --- |
//! | `hello` | both cores asleep: core 0 in `wfi`, core 1 in the ROM's `wfe` |
//! | `system` | the same, after a flash, watchdog and multicore exercise |
//! | `timing` | core 0 in `wfi`, core 1 in a loop of `sleep_us(700)` |
//! | `perf_sleep` | core 0 in a loop of `sleep_ms(10)` beside a 1 ms repeating timer |
//! | `perf_pwm` | core 0 in `wfi`, woken at 10 kHz by a PWM wrap interrupt |
//! | `perf_busy` | core 0 in `busy_wait_us`: a real loop reading the timer |
//! | `perf_compute` | core 0 computing flat out, core 1 never launched |
//! | `perf_pingpong` | a word going round the inter-core FIFO, each core asleep in `wfe` until the other answers |
//! | `perf_dual` | both cores computing flat out |
//!
//! # What it reports
//!
//! Host seconds for the span, the multiple of real time that is, how many
//! skips each core made and how many of its cycles they covered, and — for
//! `perf_compute` — guest instructions per host second, from the cycles core
//! 0 was charged and the cycles an instruction of that loop costs (measured
//! by stepping the core by hand once the timed span is over).
//!
//! Then the check that matters: the two runs of a row must end with the
//! same console output and the same machine state hash. Idle skipping is
//! exact or it is a defect, and a row that differs exits non-zero.
//!
//! ```text
//! RSEMU_RP2350_DIR=testdata/rp2350 cargo bench --bench rp2350_realtime
//! RSEMU_RP2350_DIR=testdata/rp2350 cargo bench --bench rp2350_realtime -- --millis 2000 --only timing
//! RSEMU_RP2350_DIR=testdata/rp2350 cargo bench --bench rp2350_realtime -- --skip on
//! RSEMU_RP2350_DIR=testdata/rp2350 cargo bench --bench rp2350_realtime -- --smoke
//! RSEMU_RP2350_DIR=testdata/rp2350 cargo bench --bench rp2350_realtime -- --interleave 0
//! ```
//!
//! `--interleave <cycles>` sets both cores' `interleave` property whatever
//! the machine file says — zero uncouples them — which is how the cost of
//! coupling, and of a slice, is measured (`core::sched::TickCursor::couple`).
//! It changes what the firmware sees, so hashes are comparable only between
//! runs at one setting.
//!
//! **`cargo bench` only**, for the reason `benches/frame_time.rs` gives.

use std::path::PathBuf;
use std::sync::Arc;
use std::time::Instant;

use rsemu::core::Captured;
use rsemu::core::clock::GlobalTime;
use rsemu::cpu::arm::v7m::ArmV7m;
use rsemu::host::chardev::{CharPort, ports};
use rsemu::machine::{Machine, catalog};

/// The fixtures, in the order of the table above.
const ROWS: [&str; 9] = [
    "hello",
    "system",
    "timing",
    "perf_sleep",
    "perf_pwm",
    "perf_busy",
    "perf_compute",
    "perf_pingpong",
    "perf_dual",
];

struct Board {
    machine: Machine,
    cpus: Vec<Arc<ArmV7m>>,
    console: Arc<CharPort>,
}

/// The catalog's `rp2350a` around `rom` and a flash holding `firmware`, with
/// idle skipping set to `skip` on both cores whatever the machine file says,
/// and `interleave` too when one is given.
fn board(rom: Vec<u8>, firmware: Vec<u8>, skip: bool, interleave: Option<u64>) -> Board {
    let entry = catalog::machine("rp2350a").expect("this build ships the board");
    let cores: Arc<Captured<ArmV7m>> = Arc::new(Captured::new());
    let kept = Arc::clone(&cores);
    let mut bindings = catalog::bindings().expect("this build's bindings");
    bindings.replace("cpu.arm.v7m", move |props| {
        let mut cpu = ArmV7m::from_props(props)?;
        if let Some(cycles) = interleave {
            cpu.set_interleave(cycles);
        }
        let cpu = Arc::new(cpu);
        cpu.set_idle_skip(skip);
        kept.push(&cpu);
        Ok(cpu)
    });
    let mut options = catalog::build_options()
        .expect("the catalog agrees with itself")
        .with_bindings(bindings);
    options.realize.media.insert("bootrom", rom);
    options.realize.media.insert("firmware", firmware);
    let registry = catalog::registry().expect("a registry");
    let machine = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("rp2350a does not realize: {e}"));
    let console = ports::open(&options.realize.hosts, "console").expect("UART0 opened it");
    Board {
        machine,
        cpus: cores.all(),
        console,
    }
}

/// What one run of one row came to.
struct Outcome {
    host: f64,
    hash: u64,
    /// The snapshot the hash is of, for saying where two differ.
    saved: Vec<u8>,
    console: Vec<u8>,
    /// Per core: cycles charged, skips made, cycles those covered.
    cores: Vec<(u64, u64, u64)>,
    /// Cycles per instruction on core 0 where the run ended.
    cycles_per_insn: f64,
}

fn run(rom: &[u8], firmware: &[u8], skip: bool, millis: u64, interleave: Option<u64>) -> Outcome {
    let mut b = board(rom.to_vec(), firmware.to_vec(), skip, interleave);
    let started = Instant::now();
    b.machine
        .run_for(GlobalTime::from_nanos(millis * 1_000_000))
        .expect("it runs");
    let host = started.elapsed().as_secs_f64();
    let hash = b.machine.state_hash().expect("deterministic threading");
    let saved = b.machine.save().expect("it saves");
    let console = b.console.drain();
    let cores = b
        .cpus
        .iter()
        .map(|cpu| {
            let (skips, skipped, _) = cpu.idle_stats();
            (cpu.cycles(), skips, skipped)
        })
        .collect();
    // After everything that is compared: stepping by hand moves the core.
    let cpu = &b.cpus[0];
    let before = cpu.cycles();
    const STEPS: u64 = 10_000;
    for _ in 0..STEPS {
        cpu.step();
    }
    let cycles_per_insn = (cpu.cycles() - before) as f64 / STEPS as f64;
    Outcome {
        host,
        hash,
        saved,
        console,
        cores,
        cycles_per_insn,
    }
}

/// Say which chunks of two snapshots differ, and where in each: the chunk a
/// byte belongs to is the last one whose instance path appears before it.
fn whereabouts(off: &[u8], on: &[u8]) {
    if off.len() != on.len() {
        println!(
            "  the snapshots differ in length: {} and {}",
            off.len(),
            on.len()
        );
        return;
    }
    let Ok(reader) = rsemu::core::state::StateReader::new(off) else {
        println!("  the snapshot does not parse");
        return;
    };
    let mut starts: Vec<(usize, &str)> = reader
        .chunks()
        .filter_map(|c| {
            let needle = c.path.as_bytes();
            off.windows(needle.len())
                .position(|w| w == needle)
                .map(|at| (at, c.path))
        })
        .collect();
    starts.sort_unstable();
    let mut last = None;
    for (i, (a, b)) in off.iter().zip(on).enumerate() {
        if a == b {
            continue;
        }
        let chunk = starts.iter().rev().find(|(at, _)| *at <= i);
        let (at, path) = chunk.copied().unwrap_or((0, "<header>"));
        if last != Some(path) {
            last = Some(path);
            let lo = i.saturating_sub(8);
            let hi = (i + 24).min(off.len());
            println!("  {path} + {}:", i - at);
            println!("    off {:02x?}", &off[lo..hi]);
            println!("    on  {:02x?}", &on[lo..hi]);
        }
    }
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let value = |flag: &str| {
        args.iter()
            .position(|a| a == flag)
            .and_then(|i| args.get(i + 1))
            .cloned()
    };
    let smoke = args.iter().any(|a| a == "--smoke");
    let millis: u64 = value("--millis")
        .map(|v| v.parse().expect("--millis takes a number"))
        .unwrap_or(if smoke { 300 } else { 10_000 });
    let only = value("--only");
    // `--skip on` or `--skip off` times one of the two and compares nothing.
    let mode = value("--skip");
    let interleave: Option<u64> =
        value("--interleave").map(|v| v.parse().expect("--interleave takes a number"));

    let Some(dir) = std::env::var_os("RSEMU_RP2350_DIR").map(PathBuf::from) else {
        println!("RSEMU_RP2350_DIR is not set: nothing to run (scripts/fetch-testdata.sh rp2350)");
        return;
    };
    let rom = std::fs::read(dir.join("bootrom-a2/bootrom-combined.bin")).expect("the ROM image");

    println!("rp2350a, {millis} ms of guest time per run, release build, one thread");
    println!(
        "{:<13} {:>5} {:>9} {:>8}  {:>22} {:>22}  {:>16}",
        "firmware",
        "skip",
        "host s",
        "x real",
        "core0 skips/cycles",
        "core1 skips/cycles",
        "state hash"
    );
    let mut differ = Vec::new();
    for name in ROWS {
        if only.as_deref().is_some_and(|o| !name.contains(o)) {
            continue;
        }
        let Ok(firmware) = std::fs::read(dir.join(format!("build-sdk/{name}.bin"))) else {
            println!("{name:<13} not in the corpus (rerun scripts/fetch-testdata.sh rp2350)");
            continue;
        };
        let modes: &[(bool, &str)] = match mode.as_deref() {
            Some("off") => &[(false, "off")],
            Some("on") => &[(true, "on")],
            _ => &[(false, "off"), (true, "on")],
        };
        let runs: Vec<Outcome> = modes
            .iter()
            .map(|&(skip, _)| run(&rom, &firmware, skip, millis, interleave))
            .collect();
        for (&(_, skip), o) in modes.iter().zip(&runs) {
            let core = |n: usize| {
                o.cores
                    .get(n)
                    .map(|&(_, skips, skipped)| format!("{skips}/{skipped}"))
                    .unwrap_or_default()
            };
            println!(
                "{:<13} {:>5} {:>9.3} {:>8.2}  {:>22} {:>22}  {:016x}",
                name,
                skip,
                o.host,
                millis as f64 / 1000.0 / o.host,
                core(0),
                core(1),
                o.hash
            );
        }
        if name == "perf_compute" {
            for (&(_, skip), o) in modes.iter().zip(&runs) {
                let cycles = o.cores[0].0 as f64;
                println!(
                    "{:<13} {:>5} {:>9.1} M guest instructions per host second on core 0 \
                     ({:.2} cycles an instruction)",
                    "",
                    skip,
                    cycles / o.cycles_per_insn / o.host / 1e6,
                    o.cycles_per_insn
                );
            }
        }
        let [off, on] = &runs[..] else {
            continue;
        };
        let same_cycles = off.cores.iter().zip(&on.cores).all(|(a, b)| a.0 == b.0);
        if off.hash != on.hash || off.console != on.console || !same_cycles {
            println!(
                "{name:<13} DIFFERS with idle skipping on: hash {}, console {}, cycles {}",
                if off.hash == on.hash {
                    "same"
                } else {
                    "differs"
                },
                if off.console == on.console {
                    "same"
                } else {
                    "differs"
                },
                if same_cycles { "same" } else { "differ" },
            );
            whereabouts(&off.saved, &on.saved);
            differ.push(name);
        }
    }
    if !differ.is_empty() {
        eprintln!("idle skipping changed what these rows computed: {differ:?}");
        std::process::exit(1);
    }
}
