//! Every reset an RP2350 can give itself, on the `rp2350a` board with the
//! real boot ROM and pico-sdk firmware: what each one restarts, and what it
//! leaves alone.
//!
//! ```sh
//! RSEMU_RP2350_DIR=testdata/rp2350 cargo test --release --test rp2350_reboot -- --nocapture
//! ```
//!
//! `tests/fixtures/rp2350-sdk/reboot.c` keeps a pass counter in POWMAN's
//! `SCRATCH0`, which nothing short of a power-on clears, and on each pass
//! prints the reset record it finds and arranges the next reset:
//!
//! | pass | arrived by | what the datasheet says it finds |
//! | --- | --- | --- |
//! | 0 | power-on | `REASON` 0, `CHIP_RESET.HAD_POR`, every pad isolated |
//! | 1 | `watchdog_enable` timing out | `REASON.TIMER`; the watchdog and POWMAN scratch intact (§7.2) |
//! | 2 | `watchdog_reboot` | `REASON.FORCE` |
//! | — | a watchdog event with `PSM.WDSEL = SIO`, `RESETS.WDSEL = PWM` | the SIO blank, PWM held in reset, and everything else — the processors, the clocks, the timer, the UART it prints on — as it was (§7.4, §7.5.2) |
//! | 3 | `watchdog_reboot` with one pad isolated | that pad still isolated and its pin still high; the other pad reset but not isolated (§9.7) |
//! | 4 | `POWMAN.WDSEL.RESET_RSM` | `HAD_WATCHDOG_RESET_RSM`; `REASON`, the watchdog scratch and `PSM.WDSEL` cleared; POWMAN's scratch kept (§7.3.1) |
//! | 5 | `POWMAN.WDSEL.RESET_SWCORE` | `HAD_WATCHDOG_RESET_SWCORE`; every pad isolated again with its pin where it was (§9.7) |
//! | 6 | `watchdog_reboot` | `REASON.FORCE` |
//! | 7 | `SYSRESETREQ` on core 0 | `REASON` 0 (§12.9, `REASON`) |
//!
//! Both ROM releases run it. The RISC-V twin is
//! `tests/rp2350_riscv_reboot.rs`.

#![cfg(feature = "machine-rp2350a")]

use std::collections::BTreeMap;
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
}

fn board(rom: Vec<u8>, firmware: Vec<u8>, revision: u64) -> Board {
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
    Board {
        machine,
        cpus: cores.all(),
        console,
        pins,
    }
}

/// The `key=value` pairs of the first line that starts with `prefix`.
fn fields(out: &str, prefix: &str) -> BTreeMap<String, String> {
    let line = out
        .lines()
        .find(|line| line.starts_with(prefix))
        .unwrap_or_else(|| panic!("no `{prefix}` line in:\n{out}"));
    line.split_whitespace()
        .filter_map(|pair| pair.split_once('='))
        .map(|(k, v)| (k.to_string(), v.to_string()))
        .collect()
}

/// Assert `line[key] == want`, naming the line.
#[track_caller]
fn want(line: &BTreeMap<String, String>, what: &str, key: &str, value: &str) {
    assert_eq!(
        line.get(key).map(String::as_str),
        Some(value),
        "{what}: {key}"
    );
}

const POR: &str = "00010000";
const HAD_WATCHDOG_RESET_SWCORE: &str = "01000000";
const HAD_WATCHDOG_RESET_RSM: &str = "10000000";
/// pico-sdk's `watchdog_enable`: every stage but `ROSC` and `XOSC`.
const SDK_WDSEL: &str = "01fffff3";

fn run(rom_dir: &str, revision: u64) {
    let Some(dir) = corpus() else { return };
    let rom = std::fs::read(dir.join(rom_dir).join("bootrom-combined.bin")).expect("the ROM");
    let firmware = std::fs::read(dir.join("build-sdk/reboot.bin")).expect("reboot.bin");
    let mut b = board(rom, firmware, revision);

    let mut out = String::new();
    // The two pins, sampled every millisecond from the first time each is
    // seen high: neither may ever fall again but for the one reset that is
    // meant to drop the transparent one.
    let (mut latched_high, mut latched_fell) = (false, false);
    for _ in 0..4000 {
        b.machine
            .run_for(GlobalTime::from_nanos(1_000_000))
            .expect("it runs");
        out.push_str(&String::from_utf8_lossy(&b.console.drain()));
        let level = b.pins.pin_level(5);
        latched_fell |= latched_high && !level;
        latched_high |= level;
        if out.contains("done") {
            break;
        }
    }
    let whereabouts = b
        .cpus
        .iter()
        .enumerate()
        .map(|(n, cpu)| format!("core {n}: pc={:#010x} lr={:#010x}", cpu.pc(), cpu.reg(14)))
        .collect::<Vec<_>>()
        .join("\n");
    eprintln!("{out}");
    assert!(out.contains("done"), "it never finished\n{whereabouts}");

    // 0: power-on.
    let s = fields(&out, "stage 0:");
    for (key, value) in [
        ("reason", "0"),
        ("wd", "0"),
        ("wden", "0"),
        ("wdscr0", "00000000"),
        ("chip_reset", POR),
        ("psm_wdsel", "00000000"),
        ("pad4", "116"),
        ("pad5", "116"),
    ] {
        want(&s, "power-on", key, value);
    }

    // 1: the watchdog timed out. Both scratch sets survive a reset the
    // power-on state machine makes.
    let s = fields(&out, "stage 1:");
    for (key, value) in [
        ("reason", "1"),
        ("wd", "1"),
        ("wden", "1"),
        ("wdscr0", "11110000"),
        ("aon1", "aa55aa55"),
        ("chip_reset", POR),
        ("psm_wdsel", SDK_WDSEL),
        ("resets_wdsel", "00000000"),
    ] {
        want(&s, "after a watchdog timeout", key, value);
    }

    // 2: `watchdog_reboot`.
    let s = fields(&out, "stage 2:");
    for (key, value) in [("reason", "2"), ("wd", "1"), ("wden", "0")] {
        want(&s, "after watchdog_reboot", key, value);
    }

    // A watchdog event that selects the SIO stage and the PWM block.
    let before = fields(&out, "before:");
    want(&before, "before the subset", "sio_out", "00000030");
    want(&before, "before the subset", "sio_oe", "00000030");
    want(&before, "before the subset", "pwm_top", "1234");
    want(&before, "before the subset", "pin4", "1");
    let s = fields(&out, "subset: reason=");
    for (key, value) in [
        // The SIO restarted: its GPIO registers are blank, so the
        // transparent pin fell to its pull-down — and the isolated one did
        // not move.
        ("sio_out", "00000000"),
        ("sio_oe", "00000000"),
        ("pin4", "0"),
        // PWM is held in reset and reads zero.
        ("pwm_top", "0000"),
    ] {
        want(&s, "after the subset event", key, value);
    }
    let s = fields(&out, "subset: resets_new=");
    for (key, value) in [
        // Bit 16, PWM, and no other.
        ("resets_new", "00010000"),
        ("clk_sys_same", "1"),
        ("timer_ran", "1"),
        ("wdscr0", "22220000"),
    ] {
        want(&s, "after the subset event", key, value);
    }

    // 3: a full reboot. `RESETS` reset the pads, which spares `ISO`: the
    // transparent pad is at its reset value less `ISO`, the isolated one is
    // still isolated.
    let s = fields(&out, "stage 3:");
    for (key, value) in [("reason", "2"), ("pad4", "016"), ("pad5", "116")] {
        want(&s, "after a reboot with a pad isolated", key, value);
    }

    // 4: a chip-level reset. The watchdog was reset with everything under
    // the power-on state machine; POWMAN's scratch was not.
    let s = fields(&out, "stage 4:");
    for (key, value) in [
        ("reason", "0"),
        ("wd", "0"),
        ("wdscr0", "00000000"),
        ("aon1", "aa55aa55"),
        ("chip_reset", HAD_WATCHDOG_RESET_RSM),
        ("psm_wdsel", "00000000"),
        ("pad4", "016"),
        ("pad5", "116"),
    ] {
        want(&s, "after POWMAN.WDSEL.RESET_RSM", key, value);
    }

    // 5: the switched core was reset: every pad is isolated again.
    let s = fields(&out, "stage 5:");
    for (key, value) in [
        ("reason", "0"),
        ("aon1", "aa55aa55"),
        ("chip_reset", HAD_WATCHDOG_RESET_SWCORE),
        ("pad4", "116"),
        ("pad5", "116"),
    ] {
        want(&s, "after POWMAN.WDSEL.RESET_SWCORE", key, value);
    }

    // 6, 7: SYSRESETREQ clears the reason the reboot before it left, and
    // nothing else — POWMAN still says what the last chip-level reset was.
    let s = fields(&out, "stage 6:");
    want(&s, "before SYSRESETREQ", "reason", "2");
    let s = fields(&out, "stage 7:");
    want(&s, "after SYSRESETREQ", "reason", "0");
    want(
        &s,
        "after SYSRESETREQ",
        "chip_reset",
        HAD_WATCHDOG_RESET_SWCORE,
    );

    // The pins, from outside. The isolated one went high in pass 2 and
    // stayed there through five resets; the other was driven high again in
    // pass 4 and latched there by the switched core's reset.
    assert!(latched_high && !latched_fell, "the isolated pin moved");
    assert!(b.pins.pin_level(5), "the isolated pin is high");
    assert!(
        b.pins.pin_level(4),
        "the pin the isolation signal latched is high"
    );
}

#[test]
fn each_reset_restarts_what_the_part_restarts_on_a2() {
    run("bootrom-a2", 2);
}

#[test]
fn each_reset_restarts_what_the_part_restarts_on_a4() {
    run("bootrom-a4", 3);
}
