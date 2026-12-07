//! The shipped boards with more than one processor, run under `parallel`
//! threading: each processor on a host thread of its own, at the same
//! instant, and the board still doing what it does in `deterministic`.
//!
//! `tests/parallel_smp_boards.rs` proves the mode on a fixture made for it;
//! this file is the catalog's own multiprocessors — the K210's two harts,
//! the ESP32's and the ESP32-S3's two Xtensa cores, the RP2350's two cores of
//! either architecture, and the PC's two x86 processors. Two of those boards
//! couple their cores in `deterministic` (`interleave`) and used to be
//! refused in `parallel`; they now run there uncoupled, a processor asleep
//! pacing itself against the one awake (`core::sched::Peers`).
//!
//! # What it asserts, and what it cannot
//!
//! No state hash: a parallel run is a sample (`docs/techniques/
//! parallel-execution.md`). Instead, per board:
//!
//! * **Two processors executed at once.** The scheduler counts how many
//!   runnables were inside their `run` calls at one instant
//!   (`Scheduler::most_in_flight`); two is two host threads in guest code
//!   together, which nothing but a dispatched round with a worker can make.
//! * **The board still works**: the K210's two harts each finish their loop
//!   and lose no atomic increment between them (an equality no interleaving
//!   permits, as in `tests/parallel_smp_boards.rs`); the Espressif boards'
//!   bare-metal program prints what it prints in `deterministic` and starts
//!   the APP CPU; pico-sdk's multicore fixture, given the corpus, finishes.

#![cfg(all(
    feature = "std",
    any(
        feature = "machine-k210",
        feature = "machine-esp32",
        feature = "machine-esp32s3",
        feature = "machine-rp2350a",
        feature = "machine-rp2350a-riscv",
        all(feature = "machine-pc-at-smp", feature = "fw-pcbios"),
        feature = "cpu-arm-a64"
    )
))]

#[cfg(any(feature = "machine-esp32", feature = "machine-esp32s3"))]
#[allow(dead_code)]
#[path = "esp32/program.rs"]
mod program;

#[cfg(any(
    feature = "machine-k210",
    feature = "machine-esp32",
    feature = "machine-esp32s3",
    feature = "machine-rp2350a",
    feature = "machine-rp2350a-riscv",
    all(feature = "machine-pc-at-smp", feature = "fw-pcbios")
))]
use rsemu::core::clock::GlobalTime;
use rsemu::core::sched::ThreadingMode;
#[cfg(any(
    feature = "machine-k210",
    feature = "machine-esp32",
    feature = "machine-esp32s3",
    feature = "machine-rp2350a",
    feature = "machine-rp2350a-riscv",
    all(feature = "machine-pc-at-smp", feature = "fw-pcbios")
))]
use rsemu::machine::BuildOptions;
use rsemu::machine::{Machine, catalog};

/// Build the catalog's `name` in `parallel` threading with `workers` host
/// threads, after `setup` has bound its media. The options come back for
/// the host objects the board opened. Every catalog board's test uses it;
/// the fixture's (`cpu-arm-a64` alone) builds its board itself.
#[cfg(any(
    feature = "machine-k210",
    feature = "machine-esp32",
    feature = "machine-esp32s3",
    feature = "machine-rp2350a",
    feature = "machine-rp2350a-riscv",
    all(feature = "machine-pc-at-smp", feature = "fw-pcbios")
))]
fn parallel(
    name: &str,
    workers: usize,
    setup: impl FnOnce(&mut BuildOptions),
) -> (Machine, BuildOptions) {
    let entry = catalog::machine(name).unwrap_or_else(|| panic!("this build ships {name}"));
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.threading = Some(ThreadingMode::Parallel);
    options.realize.scheduler.workers = workers;
    setup(&mut options);
    let registry = catalog::registry().expect("a registry");
    let m = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("{name} does not build in parallel threading: {e}"));
    assert_eq!(m.threading_mode(), ThreadingMode::Parallel);
    (m, options)
}

/// Whether two processors were inside their `run` calls at once.
fn two_at_once(m: &Machine) -> bool {
    m.scheduler().most_in_flight() >= 2
}

// ---------------------------------------------------------------------------
// K210: two RV64 harts, one crystal
// ---------------------------------------------------------------------------

#[cfg(feature = "machine-k210")]
mod k210 {
    use super::*;
    use rsemu::core::space::MemAttrs;
    use rsemu::core::value::Width;

    // Encodings from *The RISC-V Instruction Set Manual, Volume I:
    // Unprivileged ISA* (RV32I/RV64I and the "A" extension); `mhartid` from
    // volume II.
    const A0: u32 = 10;
    const A1: u32 = 11;
    const A2: u32 = 12;
    const A3: u32 = 13;
    const A4: u32 = 14;
    const A5: u32 = 15;
    const A6: u32 = 16;
    const A7: u32 = 17;

    const fn addi(rd: u32, rs1: u32, imm: i32) -> u32 {
        (((imm as u32) & 0xfff) << 20) | (rs1 << 15) | (rd << 7) | 0x13
    }
    const fn lui(rd: u32, imm: u32) -> u32 {
        ((imm & 0xf_ffff) << 12) | (rd << 7) | 0x37
    }
    const fn auipc(rd: u32, imm: u32) -> u32 {
        ((imm & 0xf_ffff) << 12) | (rd << 7) | 0x17
    }
    const fn lw(rd: u32, rs1: u32, off: i32) -> u32 {
        (((off as u32) & 0xfff) << 20) | (rs1 << 15) | (0b010 << 12) | (rd << 7) | 0x03
    }
    const fn sw(rs2: u32, rs1: u32, off: i32) -> u32 {
        let imm = (off as u32) & 0xfff;
        ((imm >> 5) << 25) | (rs2 << 20) | (rs1 << 15) | (0b010 << 12) | ((imm & 0x1f) << 7) | 0x23
    }
    const fn bne(rs1: u32, rs2: u32, off: i32) -> u32 {
        let imm = (off as u32) & 0x1fff;
        (((imm >> 12) & 1) << 31)
            | (((imm >> 5) & 0x3f) << 25)
            | (rs2 << 20)
            | (rs1 << 15)
            | (0b001 << 12)
            | (((imm >> 1) & 0xf) << 8)
            | (((imm >> 11) & 1) << 7)
            | 0x63
    }
    const fn add(rd: u32, rs1: u32, rs2: u32) -> u32 {
        (rs2 << 20) | (rs1 << 15) | (rd << 7) | 0x33
    }
    const fn slli(rd: u32, rs1: u32, shamt: u32) -> u32 {
        ((shamt & 0x3f) << 20) | (rs1 << 15) | (0b001 << 12) | (rd << 7) | 0x13
    }
    const fn csrr(rd: u32, csr: u32) -> u32 {
        (csr << 20) | (0b010 << 12) | (rd << 7) | 0x73
    }
    const fn amoadd_w(rs2: u32, rs1: u32) -> u32 {
        (rs2 << 20) | (rs1 << 15) | (0b010 << 12) | 0x2f
    }
    const MHARTID: u32 = 0xf14;
    const PARK: u32 = 0x0000_006f;

    /// Where the firmware is loaded and both harts start.
    const ENTRY: u64 = 0x8000_0000;
    /// The data, 64 KiB past the `auipc` that finds it.
    const DATA: u64 = ENTRY + 4 + 0x1_0000;
    /// The word both harts increment atomically.
    const SHARED: u64 = DATA;
    /// The private counters, a word per hart.
    const PRIVATE: u64 = DATA + 0x100;
    /// The word both increment plainly: the witness that they collided.
    const PLAIN: u64 = DATA + 0x200;
    /// Iterations per hart.
    const N: u64 = 200_000;

    /// `tests/parallel_smp_boards.rs`'s loop, its data found relative to
    /// the code (`auipc`) so that it runs wherever it is loaded.
    fn firmware() -> Vec<u8> {
        let mut c = vec![csrr(A7, MHARTID), auipc(A0, 0x10)];
        c.push(addi(A5, A0, 0x200));
        c.push(addi(A3, A0, 0x100));
        c.push(slli(A6, A7, 2));
        c.push(add(A3, A3, A6));
        c.push(addi(A1, 0, 1));
        let n = N as u32;
        let hi = (n.wrapping_add(0x800) >> 12) & 0xf_ffff;
        c.push(lui(A2, hi));
        c.push(addi(A2, A2, n.wrapping_sub(hi << 12) as i32));
        let top = c.len();
        c.push(amoadd_w(A1, A0));
        c.push(lw(A4, A5, 0));
        c.push(addi(A4, A4, 1));
        c.push(sw(A4, A5, 0));
        c.push(lw(A4, A3, 0));
        c.push(addi(A4, A4, 1));
        c.push(sw(A4, A3, 0));
        c.push(addi(A2, A2, -1));
        let here = c.len();
        c.push(bne(A2, 0, (top as i32 - here as i32) * 4));
        c.push(PARK);
        c.iter().flat_map(|w| w.to_le_bytes()).collect()
    }

    fn word(m: &Machine, at: u64) -> u64 {
        m.space("mem")
            .expect("the board's space")
            .read(at, Width::U32, MemAttrs::DEBUG)
            .expect("a mapped word")
    }

    #[test]
    fn the_k210_runs_its_two_harts_on_two_threads_and_loses_no_atomic() {
        let (mut m, _) = parallel("k210", 2, |o| {
            o.realize.media.insert("firmware", firmware());
            o.realize.media.insert("flash", Vec::new());
        });
        let mut done = false;
        for _ in 0..20_000 {
            m.run_for(GlobalTime::from_nanos(100_000)).expect("it runs");
            if word(&m, PRIVATE) == N && word(&m, PRIVATE + 4) == N {
                done = true;
                break;
            }
        }
        assert!(done, "both harts finished their {N} iterations");
        let plain = word(&m, PLAIN);
        println!(
            "k210: the plain counter lost {} of {}, the atomic one {}",
            2 * N - plain,
            2 * N,
            2 * N - word(&m, SHARED)
        );
        assert_eq!(word(&m, SHARED), 2 * N, "no AMOADD lost between the harts");
        assert!(
            two_at_once(&m),
            "both harts were inside their run calls at once"
        );
    }
}

// ---------------------------------------------------------------------------
// ESP32 and ESP32-S3: two Xtensa cores, coupled in `deterministic`
// ---------------------------------------------------------------------------

#[cfg(any(feature = "machine-esp32", feature = "machine-esp32s3"))]
mod espressif {
    use super::*;
    use rsemu::core::space::MemAttrs;
    use rsemu::core::value::Width;
    use rsemu::host::chardev::ports;

    use super::program::{APP_MAGIC, Chip, expected, image, slot};

    /// The bare-metal program `tests/esp32_board.rs` runs — UART, timer
    /// alarms in `WAITI`, SPI DMA to the panel, then the APP CPU released
    /// and parked in `WAITI` — on `name` in `parallel`, for ten
    /// milliseconds: what it prints is what it prints in `deterministic`,
    /// the APP CPU ran, and the two cores were in flight at once.
    fn runs(name: &str, chip: Chip) {
        let mut flash = vec![0xff; 0x1_0000];
        flash.extend_from_slice(&image(chip, 0x1_0000));
        let (mut m, options) = parallel(name, 2, |o| {
            o.realize.media.insert("flash", flash);
        });
        let console = ports::open(&options.realize.hosts, "console").expect("UART0 opened it");
        m.run_for(GlobalTime::from_nanos(10_000_000))
            .expect("it runs");
        let mut out = Vec::new();
        console.drain_into(&mut out);
        assert_eq!(
            String::from_utf8_lossy(&out),
            expected(chip),
            "what it prints in deterministic"
        );
        let app = m
            .space("mem")
            .expect("the memory space")
            .read(
                u64::from(chip.dram + slot::APP_MARK),
                Width::U32,
                MemAttrs::DEBUG,
            )
            .expect("a mapped word");
        assert_eq!(app, u64::from(APP_MAGIC), "the APP CPU ran");
        assert!(two_at_once(&m), "the two cores were in flight at once");
    }

    #[cfg(feature = "machine-esp32")]
    #[test]
    fn the_esp32_runs_its_two_cores_on_two_threads() {
        runs("esp32", super::program::ESP32);
    }

    #[cfg(feature = "machine-esp32s3")]
    #[test]
    fn the_esp32s3_runs_its_two_cores_on_two_threads() {
        runs("esp32s3", super::program::ESP32S3);
    }
}

// ---------------------------------------------------------------------------
// RP2350: two Cortex-M33s, or two Hazard3s, coupled in `deterministic`
// ---------------------------------------------------------------------------

/// pico-sdk's multicore fixture (`tests/fixtures/rp2350-sdk/multicore.c`,
/// built by `scripts/fetch-testdata.sh rp2350`) on `board` in `parallel`:
/// every hand-off between the cores — the FIFO, a queue, a semaphore, a
/// mutex, `multicore_lockout` — still completes, with the two cores on two
/// threads. How long each takes is `tests/rp2350_multicore.rs`'s business,
/// in `deterministic`; here a hand-off is whatever the host makes it.
#[cfg(any(feature = "machine-rp2350a", feature = "machine-rp2350a-riscv"))]
fn rp2350_multicore(board: &str, build: &str) {
    let Some(dir) = std::env::var_os("RSEMU_RP2350_DIR").map(std::path::PathBuf::from) else {
        eprintln!("RSEMU_RP2350_DIR is not set: skipping (scripts/fetch-testdata.sh rp2350)");
        return;
    };
    let Ok(firmware) = std::fs::read(dir.join(build).join("multicore.bin")) else {
        eprintln!("no {build}/multicore.bin under {}: skipping", dir.display());
        return;
    };
    let rom = std::fs::read(dir.join("bootrom-a2/bootrom-combined.bin")).expect("the boot ROM");
    let (mut m, options) = parallel(board, 2, |o| {
        o.realize.media.insert("bootrom", rom);
        o.realize.media.insert("firmware", firmware);
    });
    let console = rsemu::host::chardev::ports::open(&options.realize.hosts, "console")
        .expect("UART0 opened it");
    let mut out = String::new();
    for _ in 0..4000 {
        m.run_for(GlobalTime::from_nanos(1_000_000))
            .expect("it runs");
        out.push_str(&String::from_utf8_lossy(&console.drain()));
        if out.contains("done\r\n") {
            break;
        }
    }
    println!("{out}");
    assert!(out.contains("done\r\n"), "it did not finish: {out:?}");
    assert!(
        out.lines()
            .any(|l| l.starts_with("ping trips") && l.contains("value 500")),
        "every FIFO round trip came back: {out:?}"
    );
    assert!(two_at_once(&m), "the two cores were in flight at once");
}

#[cfg(feature = "machine-rp2350a")]
#[test]
fn the_rp2350a_hands_off_between_its_cores_on_two_threads() {
    rp2350_multicore("rp2350a", "build-sdk");
}

#[cfg(feature = "machine-rp2350a-riscv")]
#[test]
fn the_rp2350a_riscv_hands_off_between_its_harts_on_two_threads() {
    rp2350_multicore("rp2350a-riscv", "build-sdk-riscv");
}

// ---------------------------------------------------------------------------
// The PC: two x86 processors
// ---------------------------------------------------------------------------

/// `pc-at-smp` on rsemu's own BIOS, which leaves the application processor
/// waiting for a start-up IPI: it waits on a thread of its own, beside the
/// bootstrap processor's.
#[cfg(all(feature = "machine-pc-at-smp", feature = "fw-pcbios"))]
#[test]
fn pc_at_smp_runs_its_two_processors_on_two_threads() {
    let source = catalog::machine("pc-at-smp")
        .expect("this build ships the board")
        .source;
    let (mut m, _) = parallel("pc-at-smp", 2, |o| {
        // As `tests/pc_at_smp.rs` builds it: rsemu's own BIOS, assembled
        // for this board, and every drive empty.
        let bios = rsemu::fw::pcbios::image_for_machine("pc-at-smp.machine", source)
            .expect("the two-processor board resolves");
        o.realize.media.insert("bios", bios);
        o.realize.media.insert("vgabios", Vec::new());
        o.realize.media.insert("optionrom", vec![0u8; 65536]);
        for slot in [
            "floppy", "disk", "hd0", "hd1", "cdrom", "hd2", "hd3", "cd0", "cd1",
        ] {
            o.realize.media.insert(slot, Vec::new());
        }
    });
    m.run_for(GlobalTime::from_nanos(20_000_000))
        .expect("it runs");
    assert!(two_at_once(&m), "the two processors were in flight at once");
}

// ---------------------------------------------------------------------------
// Two A64 cores: a spinlock released by a plain store, and LSE increments
// ---------------------------------------------------------------------------

/// `machines/tests/smp-parallel-a64.machine` — two Neoverse N1 cores on one
/// crystal, `threading parallel` in the file, the shape of `arm64-virt-smp`
/// — running the lock a kernel takes: a byte acquired with `SWPAB`,
/// released by a plain `STLRB` (Linux's `queued_spin_unlock`), around an
/// unlocked increment, beside an `STADD` on a word of its own. A byte, so
/// that it holds in every build: a wider lock needs `ram-wide`
/// (`tests/a64_lse_atomicity.rs` says why). Before a locked read-modify-write's store became a
/// compare-exchange against what it read (`Exec::store_exchange`), a release
/// landing inside a waiter's `SWPAB` was overwritten with the lock taken and
/// both cores spun for ever.
#[cfg(feature = "cpu-arm-a64")]
#[test]
fn two_a64_cores_share_a_spinlock_and_lose_no_increment() {
    use rsemu::core::space::MemAttrs;
    use rsemu::core::value::Width;

    const BOARD: &str = include_str!("../machines/tests/smp-parallel-a64.machine");
    const RAM: u64 = 0x0010_0000;
    const N: u64 = 20_000;
    // `movz xd, #0x10, lsl #16`: the RAM's base.
    let base = |rd: u32| 0xd2a0_0200 | rd;
    let program: Vec<u32> = vec![
        base(0),                                          // x0: the lock
        base(3),                                          // x3: the guarded counter,
        0x9104_0063,                                      //   add x3, x3, #0x100
        base(7),                                          // x7: the LSE counter,
        0x9108_00e7,                                      //   add x7, x7, #0x200
        base(8),                                          // x8: cores finished,
        0x910c_0108,                                      //   add x8, x8, #0x300
        0xd280_0021,                                      // movz x1, #1
        0xd280_0000 | ((N as u32) << 5) | 2,              // movz x2, #N
        0x38a1_8005,                                      // top: swpab w1, w5, [x0]
        0x3500_0005 | (0x7_ffff << 5),                    // cbnz w5, top
        0xf940_0064,                                      // ldr x4, [x3]
        0x9100_0484,                                      // add x4, x4, #1
        0xf900_0064,                                      // str x4, [x3]
        0x089f_fc1f,                                      // stlrb wzr, [x0]
        0xf821_00ff,                                      // stadd x1, [x7]
        0xf100_0442,                                      // subs x2, x2, #1
        0x5400_0001 | (((-8i32) as u32 & 0x7_ffff) << 5), // b.ne top
        0xf821_011f,                                      // stadd x1, [x8]
        0x1400_0000,                                      // b .
    ];
    let image: Vec<u8> = program.iter().flat_map(|w| w.to_le_bytes()).collect();
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.scheduler.workers = 2;
    options.realize.media.insert("code", image);
    let registry = catalog::registry().expect("a registry");
    let mut m = rsemu::machine::build("smp-parallel-a64.machine", BOARD, &registry, &options)
        .unwrap_or_else(|e| panic!("the fixture does not realize: {e}"));
    assert_eq!(m.threading_mode(), ThreadingMode::Parallel);
    let word = |m: &Machine, at: u64| {
        m.space("mem")
            .expect("the fixture's one space")
            .read(RAM + at, Width::U64, MemAttrs::DEBUG)
            .expect("a mapped word")
    };
    let mut done = false;
    for _ in 0..200_000 {
        m.run_quantum().expect("the machine advances");
        if word(&m, 0x300) == 2 {
            done = true;
            break;
        }
    }
    m.run_quantum().expect("a round");
    assert!(
        done,
        "both cores finished: a lost release leaves the lock taken and both spinning"
    );
    assert_eq!(
        word(&m, 0x100),
        2 * N,
        "two cores were inside the lock at once"
    );
    assert_eq!(word(&m, 0x200), 2 * N, "an LSE increment was lost");
    assert!(two_at_once(&m), "the two cores were in flight at once");
}
