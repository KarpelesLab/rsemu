//! **The RISC-V twin of `tests/rp2350_hstx.rs`**: the same fixture source,
//! built for the Hazard3 cores (`build-sdk-riscv/`), on the `rp2350a-riscv`
//! board, held to the same assertions — the firmware is architecture-neutral
//! C, and what it measures and prints does not depend on which pair of
//! processors the chip is running on. Only the board's name and the corpus
//! directory differ from that file; keep the two in step. What follows is
//! that file's own account.
//!
//! The `rp2350a` board's HSTX under pico-sdk firmware
//! (`tests/fixtures/rp2350-sdk/hstx.c`) started by the real boot ROM, with a
//! DVI monitor plugged into GPIO 12–19 (`-p dvi=true`).
//!
//! The firmware drives the block the two ways pico-examples does:
//!
//! * **polled**, without the command expander, the way `hstx/spi_lcd` does —
//!   and reads its own bits back off the pins;
//! * **DVI by DMA**, which is pico-examples' `hstx/dvi_out_hstx_encoder`
//!   (BSD-3-Clause) with a computed picture: two chained DMA channels paced
//!   by `DREQ_HSTX`, reloaded from their interrupt, feeding command lists and
//!   RGB332 scanlines through the expander and its TMDS encoder.
//!
//! What the test checks is what the monitor received: 640×480 in an 800×525
//! raster with the sync widths the firmware asked for, and every pixel of
//! two different pictures, decoded back from TMDS.
//!
//! Neither the ROM nor the built fixture is in this repository; the test
//! runs when `RSEMU_RP2350_DIR` names the directory
//! `scripts/fetch-testdata.sh rp2350` left behind:
//!
//! ```sh
//! RSEMU_RP2350_DIR=testdata/rp2350 cargo test --release --test rp2350_riscv_hstx -- --nocapture
//! ```

#![cfg(feature = "machine-rp2350a-riscv")]

use std::path::PathBuf;
use std::sync::Arc;

use rsemu::core::Captured;
use rsemu::core::clock::GlobalTime;
use rsemu::dev::rp2::dvi::{DviSink, Timing};
use rsemu::host::chardev::ports;
use rsemu::machine::catalog;

/// The board this file is about, and where its firmware was built.
const BOARD: &str = "rp2350a-riscv";
const BUILD: &str = "build-sdk-riscv";

/// The corpus directory, or `None` (with a note) when it was not fetched.
fn corpus() -> Option<PathBuf> {
    let Some(dir) = std::env::var_os("RSEMU_RP2350_DIR") else {
        eprintln!("RSEMU_RP2350_DIR is not set: skipping (scripts/fetch-testdata.sh rp2350)");
        return None;
    };
    let dir = PathBuf::from(dir);
    if !dir.join(BUILD).join("hstx.bin").is_file() {
        eprintln!(
            "{} has no {BUILD}/hstx.bin: skipping (scripts/fetch-testdata.sh rp2350 builds it)",
            dir.display()
        );
        return None;
    }
    Some(dir)
}

/// The value after `key=` on the line starting with `line`.
fn field(out: &str, line: &str, key: &str) -> u64 {
    let text = out
        .lines()
        .find(|l| l.starts_with(line))
        .unwrap_or_else(|| panic!("no `{line}` line in {out:?}"));
    text.split_whitespace()
        .find_map(|word| word.strip_prefix(key)?.strip_prefix('='))
        .and_then(|v| v.parse().ok())
        .unwrap_or_else(|| panic!("no `{key}=` in {text:?}"))
}

/// The fixture's `picture()`, and what its RGB332 byte is on a monitor: the
/// top three bits on lane 2, the next three on lane 1, the bottom two on
/// lane 0, each left-justified in its byte.
fn expected(x: u32, y: u32, frame: u32) -> [u8; 3] {
    let p = (((x >> 1) ^ (y * 3) ^ ((x * y) >> 7)) as u8).wrapping_add((frame * 0x55) as u8);
    [p & 0xe0, (p << 3) & 0xe0, (p << 6) & 0xc0]
}

/// Which of the fixture's pictures the monitor is showing, if it is wholly
/// one of them.
fn showing(monitor: &DviSink) -> Option<u32> {
    let (width, height) = monitor.geometry();
    let mut row = vec![[0u8; 3]; width as usize];
    let mut frame = None;
    for y in 0..height {
        monitor.read_row(y, &mut row);
        for (x, pixel) in row.iter().enumerate() {
            let is = (0..2).find(|&f| *pixel == expected(x as u32, y, f));
            // Rows whose pixels fit both pictures decide nothing.
            let both = expected(x as u32, y, 0) == expected(x as u32, y, 1);
            match (is, frame) {
                (None, _) => return None,
                (Some(_), _) if both => {}
                (Some(f), None) => frame = Some(f),
                (Some(f), Some(g)) if f != g => return None,
                _ => {}
            }
        }
    }
    frame
}

#[test]
fn pico_sdk_firmware_drives_the_hstx_polled_and_as_dvi() {
    let Some(dir) = corpus() else { return };
    let firmware = std::fs::read(dir.join(BUILD).join("hstx.bin")).expect("the built fixture");
    let rom =
        std::fs::read(dir.join("bootrom-a2/bootrom-combined.bin")).expect("the boot ROM image");
    let entry = catalog::machine(BOARD).expect("this build ships the board");

    // Keep hold of the monitor: a machine hands back devices, not types.
    let monitors: Arc<Captured<DviSink>> = Arc::new(Captured::new());
    let kept = Arc::clone(&monitors);
    let mut bindings = catalog::bindings().expect("this build's bindings");
    bindings.replace("rp.dvi-sink", move |props| {
        let monitor = Arc::new(DviSink::new(props)?);
        kept.push(&monitor);
        Ok(monitor)
    });
    let mut options = catalog::build_options()
        .expect("the catalog agrees with itself")
        .with_bindings(bindings)
        .with_param("dvi", "true");
    options.realize.media.insert("bootrom", rom);
    options.realize.media.insert("firmware", firmware);
    let registry = catalog::registry().expect("a registry");
    let mut machine = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("{BOARD} does not realize: {e}"));
    let console = ports::open(&options.realize.hosts, "console").expect("UART0 opened it");
    let monitor = monitors.take().expect("the board has a monitor");
    assert_eq!(monitor.geometry(), (640, 480));

    let mut out = String::new();
    let mut first = None;
    for _ in 0..3000 {
        machine
            .run_for(GlobalTime::from_nanos(1_000_000))
            .expect("it runs");
        out.push_str(&String::from_utf8_lossy(&console.drain()));
        if first.is_none() && monitor.generation() == 1 {
            first = Some(showing(&monitor));
        }
        if out.contains("done\r\n") {
            break;
        }
    }
    println!("{out}");
    assert!(out.contains("done\r\n"), "it did not finish: {out:?}");
    let has = |line: &str| {
        assert!(out.lines().any(|l| l == line), "missing {line:?} in {out}");
    };

    // -- polled ------------------------------------------------------------
    // The reset values, straight after `reset_block`; an empty FIFO.
    has("reset csr=10050600 shift=01000100 tmds=00000000 stat=200");
    // Nine words into eight: full, and the overflow flag, which clears.
    has("prefill stat=508");
    has("cleared stat=108");
    // Disabled: data low, its inverse high, the clock low, its inverse high.
    has("idle pins=a");
    // Three thousand words of 32 bits at a bit a cycle of clk_hstx, the
    // processor keeping the FIFO full: the transmitter sets the pace.
    let hz = field(&out, "hstx hz", "hz");
    assert_eq!(hz, 150_000_000, "pico-sdk puts clk_hstx on clk_sys");
    let us = field(&out, "ones us", "us");
    let ideal = 3000 * 32 * 1_000_000 / hz;
    assert!(
        (ideal - 2..=ideal + ideal / 50).contains(&us),
        "3000 words took {us} us, {ideal} at the bit rate"
    );
    // Ones on the data pin whenever it was read, mid-stream.
    assert!(field(&out, "ones us", "high") >= 2990, "{out}");
    // Stalled on the last bit: a one, the FIFO empty.
    has("after ones pins=9 stat=200");
    assert!(field(&out, "zeros low", "low") >= 990, "{out}");
    assert!(field(&out, "zeros low", "inverted") >= 990, "{out}");
    has("after zeros pins=a");
    // The last bit out of an LSB-first word is bit 31.
    has("after msb pins=9");
    has("disabled pins=a");

    // -- DVI ---------------------------------------------------------------
    assert_eq!(field(&out, "dvi frames", "frames"), 5);
    assert_eq!(
        field(&out, "dvi frames", "wof"),
        0,
        "the FIFO never overflowed"
    );
    // The interrupt runs two lines ahead of the wire, and five frames of
    // 525 lines of 800 pixels of five cycles each are 70 ms at 150 MHz.
    let us = field(&out, "dvi frames", "us");
    assert!((69_800..=70_100).contains(&us), "five frames took {us} us");
    // Two interrupts for each of 480 lines and one for each of 45.
    let irqs = field(&out, "dvi frames", "irqs");
    assert!(
        (5 * 1005 - 4..=5 * 1005 + 4).contains(&irqs),
        "{irqs} DMA interrupts"
    );

    // What the monitor made of it.
    assert_eq!(
        first,
        Some(Some(0)),
        "the first complete frame is the first picture"
    );
    assert!(monitor.generation() >= 4, "{} frames", monitor.generation());
    assert_eq!(
        monitor.timing(),
        Timing {
            h_active: 640,
            h_total: 800,
            h_sync: 96,
            v_active: 480,
            v_total: 525,
            v_sync: 2,
            h_polarity: false,
            v_polarity: false,
        }
    );
    assert_eq!(
        showing(&monitor),
        Some(1),
        "and now the second, every pixel"
    );

    // The processor asleep, the picture goes on: 20 ms is a frame and a bit
    // at this mode's 71 Hz.
    let before = monitor.generation();
    machine
        .run_for(GlobalTime::from_nanos(20_000_000))
        .expect("it runs");
    assert!(monitor.generation() > before);
    assert_eq!(showing(&monitor), Some(1));
}
