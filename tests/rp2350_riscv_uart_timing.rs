//! **The RISC-V twin of `tests/rp2350_uart_timing.rs`**: the same fixture
//! source, built for `rp2350-riscv`, on the `rp2350a-riscv` board — the
//! RP2350's UARTs keeping time, driven by pico-sdk firmware
//! (`tests/fixtures/rp2350-sdk/uart_timing.c`) started by the real boot ROM.
//!
//! Neither the ROM nor the built fixture is in this repository; the test
//! runs when `RSEMU_RP2350_DIR` names the directory
//! `scripts/fetch-testdata.sh rp2350` left behind, and skips (with a note)
//! when that corpus was built before the fixture existed:
//!
//! ```sh
//! RSEMU_RP2350_DIR=testdata/rp2350 cargo test --release --test rp2350_riscv_uart_timing -- --nocapture
//! ```
//!
//! What it proves, through `hardware_uart` and `printf` rather than register
//! pokes, at 115200 baud from a 150 MHz clk_peri — a frame of ten bits of
//! 1302 cycles, 86.8 µs (datasheet §12.1.3):
//!
//! * the FIFO drains one frame at a time: of 64 characters written as fast
//!   as `TXFF` allows, the last is accepted after 31 frames (the FIFO holds
//!   32, §12.1.2, and the shift register one more) and `BUSY` clears after
//!   64;
//! * `TXFE` sets as the last character leaves the FIFO and `BUSY` stays
//!   until its stop bit (§12.1.8, `UARTFR`);
//! * `UARTEN` cleared in the middle of a character lets it finish and holds
//!   the next in the FIFO until the UART is enabled again;
//! * the transmit interrupt is a transition through its level (§12.1.6.3):
//!   not raised by enabling it on an idle UART, raised when the FIFO drains
//!   through half full;
//! * the receive timeout fires 32 bit periods after the last character
//!   received, in loopback (§12.1.6.4);
//! * a line of stdio takes its characters' time.

#![cfg(feature = "machine-rp2350a-riscv")]

use std::path::PathBuf;

use rsemu::core::clock::GlobalTime;
use rsemu::host::chardev::ports;
use rsemu::machine::catalog;

/// The fixture, or `None` (with a note) when the corpus was not fetched or
/// predates it.
fn fixture() -> Option<(PathBuf, Vec<u8>)> {
    let Some(dir) = std::env::var_os("RSEMU_RP2350_DIR") else {
        eprintln!("RSEMU_RP2350_DIR is not set: skipping (scripts/fetch-testdata.sh rp2350)");
        return None;
    };
    let dir = PathBuf::from(dir);
    let Ok(firmware) = std::fs::read(dir.join("build-sdk-riscv/uart_timing.bin")) else {
        eprintln!(
            "{} has no build-sdk-riscv/uart_timing.bin: skipping (scripts/fetch-testdata.sh rp2350 \
             builds it)",
            dir.display()
        );
        return None;
    };
    Some((dir, firmware))
}

/// Run the fixture on the catalog's `rp2350a-riscv` and return what it printed up
/// to `done`.
fn run_fixture() -> Option<String> {
    let (dir, firmware) = fixture()?;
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
    for _ in 0..3000 {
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

/// What the fixture must report, on either board: every interval within a
/// few microseconds of the frames it is made of.
fn check(out: &str) {
    assert!(out.contains("rp2350: uart timing"), "{out:?}");
    assert!(out.contains("done\r\n"), "{out:?}");
    let within = |got: u64, frames_tenths: u64, slack: u64, what: &str| {
        // A frame is 86.8 µs: in tenths of a frame, 8.68 µs each.
        let want = frames_tenths * 868 / 100;
        assert!(
            got >= want.saturating_sub(1) && got <= want + slack,
            "{what}: {got} us, want {want} us"
        );
    };
    within(field(out, "tx64", "written"), 310, 8, "the 64th write");
    within(field(out, "tx64", "done"), 640, 8, "64 frames");
    assert_eq!(field(out, "flags", "txfe0"), 0, "{out:?}");
    assert_eq!(field(out, "flags", "busy0"), 1, "{out:?}");
    assert_eq!(field(out, "flags", "txfe1"), 1, "{out:?}");
    assert_eq!(field(out, "flags", "busy1"), 1, "{out:?}");
    assert_eq!(field(out, "gate", "busy"), 1, "{out:?}");
    assert_eq!(field(out, "gate", "txfe"), 0, "{out:?}");
    within(field(out, "gate", "resumed"), 10, 6, "the held character");
    assert_eq!(field(out, "txirq", "idle"), 0, "{out:?}");
    within(field(out, "txirq", "at"), 30, 8, "the transmit interrupt");
    assert_eq!(field(out, "rt", "rx"), 3, "{out:?}");
    // Three frames, then 32 bit periods: 3.2 frames.
    within(field(out, "rt", "at"), 62, 12, "the receive timeout");
    // Forty characters and CR LF.
    within(field(out, "console", "us"), 420, 12, "a line of stdio");
}

#[test]
fn pico_sdk_firmware_sees_the_uart_keep_time() {
    let Some(out) = run_fixture() else {
        return;
    };
    eprintln!("{out}");
    check(&out);
}
