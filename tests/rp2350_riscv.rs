//! The `rp2350a-riscv` board running what a real one runs: Raspberry Pi's mask
//! ROM, from its RISC-V entry point, and a pico-sdk program built for the
//! Hazard3 cores (`PICO_PLATFORM=rp2350-riscv`).
//!
//! Neither is in this repository. `scripts/fetch-testdata.sh rp2350` downloads
//! the released boot ROM image (BSD-3-Clause) and builds
//! `tests/fixtures/rp2350-sdk` against a pinned pico-sdk (BSD-3-Clause) a
//! second time, for RISC-V, into `build-sdk-riscv/`; this test runs when
//! `RSEMU_RP2350_DIR` names the directory that left behind:
//!
//! ```sh
//! RSEMU_RP2350_DIR=testdata/rp2350 cargo test --release --test rp2350_riscv -- --nocapture
//! ```
//!
//! The assertions are `tests/rp2350_sdk.rs`'s, on the same sources: the
//! fixture is architecture-neutral C, and what it prints on a Hazard3 is what
//! it prints on a Cortex-M33.
//!
//! What it proves is the whole chain on the other pair of processors. The
//! ROM's RISC-V half is a few kilobytes of native code — the reset path, the
//! trap vector, core 1's holding pen in `h3.block` — around an interpreter
//! for the Arm half's boot path, so getting to `main` takes every extension
//! the part has: the ROM is built with Zcmp pushes and pops, Zcb, the
//! bit-manipulation extensions and Hazard3's own `h3.bextm`. Then the SDK's
//! runtime: the Xh3irq interrupt controller behind `meip`, the timer and UART0.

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

/// Build the catalog's `rp2350a-riscv` around `rom` and a flash holding
/// `firmware`, as silicon `revision` (`SYSINFO.CHIP_ID`'s top nibble).
fn board(rom: Vec<u8>, firmware: Vec<u8>, revision: u64) -> Board {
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
    Board {
        machine,
        cpus: cores.all(),
        console,
    }
}

impl Board {
    /// Run until `needle` has appeared on the console or `ms` of guest time
    /// have passed; returns everything printed.
    fn run_until(&mut self, needle: &str, ms: u64) -> String {
        let mut out = String::new();
        for _ in 0..ms {
            self.machine
                .run_for(GlobalTime::from_nanos(1_000_000))
                .expect("it runs");
            out.push_str(&String::from_utf8_lossy(&self.console.drain()));
            if out.contains(needle) {
                break;
            }
        }
        out
    }

    /// Where each core is, for a failure message.
    fn whereabouts(&self) -> String {
        self.cpus
            .iter()
            .enumerate()
            .map(|(n, cpu)| {
                let csrs = cpu.csrs();
                format!(
                    "core {n}: pc={:#010x} ra={:#010x} sp={:#010x} a0={:#x} a1={:#x} \
                     mcause={:#x} mepc={:#010x} asleep={}",
                    cpu.pc(),
                    cpu.x(1) as u32,
                    cpu.x(2) as u32,
                    cpu.x(10) as u32,
                    cpu.x(11) as u32,
                    csrs.mcause,
                    csrs.mepc,
                    cpu.is_asleep(),
                )
            })
            .collect::<Vec<_>>()
            .join("\n")
    }
}

/// The board with `rom` (a directory under the corpus) on silicon `revision`
/// and the fixture program `name` in flash; `None` without the corpus.
fn fixture(rom: &str, revision: u64, name: &str) -> Option<Board> {
    let dir = corpus()?;
    let firmware = std::fs::read(dir.join(format!("build-sdk-riscv/{name}.bin")))
        .unwrap_or_else(|e| panic!("{name}.bin: {e} (rerun scripts/fetch-testdata.sh rp2350)"));
    let image = std::fs::read(dir.join(rom).join("bootrom-combined.bin")).expect("the ROM image");
    Some(board(image, firmware, revision))
}

/// Boot `rom` (a directory under the corpus) on silicon `revision` and check
/// what the fixture prints.
fn hello_on(rom: &str, revision: u64) {
    let Some(mut b) = fixture(rom, revision, "hello") else {
        return;
    };
    // stdio translates `\n` to CRLF.
    let out = b.run_until("done\r\n", 2000);
    assert!(
        out.contains("rp2350: hello\r\n") && out.contains("done\r\n"),
        "{rom}: console: {out:?}\n{}",
        b.whereabouts()
    );
    // `sleep_ms(10)` between the lines: the timer counts microseconds once
    // the SDK has started its tick, on a clk_ref that is by then the crystal.
    // And before it the line itself, which `printf` waits to see leave
    // UART0: ten bits a character, CR LF included, at 115200 baud.
    let ticks: Vec<(u64, u64)> = out
        .lines()
        .filter(|l| l.starts_with("tick "))
        .filter_map(|l| {
            let at = l.split(" at ").nth(1)?.strip_suffix(" us")?.parse().ok()?;
            Some((at, l.len() as u64 + 2))
        })
        .collect();
    assert_eq!(ticks.len(), 3, "{rom}: {out:?}");
    for pair in ticks.windows(2) {
        let gap = pair[1].0 - pair[0].0;
        let line = pair[0].1 * 868 / 10;
        assert!(
            (10_000 + line..10_200 + line).contains(&gap),
            "{rom}: sleep_ms(10) and a {line} us line took {gap} us"
        );
    }
    // Core 1 never left the ROM: it is parked in the launch handshake, asleep
    // in `h3.block`, which is where `multicore_launch_core1` expects to find
    // it.
    assert!(b.cpus[1].pc() < 0x8000, "{rom}: {}", b.whereabouts());
    assert!(b.cpus[1].is_asleep(), "{rom}: {}", b.whereabouts());
}

#[test]
fn the_a2_boot_rom_launches_a_riscv_pico_sdk_image_that_prints_on_uart0() {
    hello_on("bootrom-a2", 2);
}

/// The A4 image carries a RISC-V half too, at the same entry point.
#[test]
fn the_a4_boot_rom_launches_the_same_image() {
    hello_on("bootrom-a4", 3);
}

/// `tests/fixtures/rp2350-sdk/system.c`: everything firmware gets from the ROM
/// *after* it has been launched — see `tests/rp2350_sdk.rs`, whose expected
/// output this is, line for line. On RISC-V each ROM call the SDK makes is
/// the Arm routine run under the ROM's interpreter; `multicore_launch_core1`
/// goes through core 1's native holding pen and the two cores' `unblock`
/// wires; and the watchdog reboot comes back through the RISC-V entry point,
/// because the sockets still hold Hazard3s (`rp.otp`'s `arch`).
#[test]
fn the_second_core_flash_programming_and_a_watchdog_reboot_all_go_through_the_rom() {
    for (rom, revision) in [("bootrom-a2", 2), ("bootrom-a4", 3)] {
        let Some(mut b) = fixture(rom, revision, "system") else {
            return;
        };
        let out = b.run_until("done\r\n", 3000);
        let lines: Vec<&str> = out.lines().collect();
        let uid = lines
            .iter()
            .find_map(|l| l.strip_prefix("flash uid: "))
            .unwrap_or_else(|| panic!("{rom}: {out:?}\n{}", b.whereabouts()));
        assert_eq!(
            uid, "e6 61 4c 77 5b 8a 4b 01",
            "{rom}: the machine's unique-id"
        );
        let rest: Vec<&str> = lines
            .iter()
            .copied()
            .filter(|l| !l.starts_with("flash uid: "))
            .collect();
        assert_eq!(
            rest,
            [
                "core0: cpuid=0",
                "core1 says c0de0001",
                "3 squared is 9",
                "4 squared is 16",
                "5 squared is 25",
                // A W25Q32: Winbond, 0x4016.
                "jedec: ef 40 16",
                "erased: ff ff",
                "programmed: match",
                // One word of flags, then PACKAGE_SEL = 1: an RP2350A.
                "sys_info: n=4 flags=00000001 package=00000001",
                "rebooting",
                "rebooted: watchdog=1 enable=0 scratch0=5ec0d0e5",
                // 0 ^ 0xa5, 1 ^ 0xa5, 254 ^ 0xa5, 255 ^ 0xa5.
                "flash after reboot: a5 a4 5b 5a",
                "done",
            ],
            "{rom}\n{}",
            b.whereabouts()
        );
    }
}
