//! **The RISC-V twin of `tests/rp2350_uart_rx.rs`**: the same fixture source,
//! built for `rp2350-riscv`, on the `rp2350a-riscv` board — the UART receiving
//! from the host at the line's rate,
//! driven by pico-sdk firmware (`tests/fixtures/rp2350-sdk/uart_rx.c`)
//! started by the real boot ROM.
//!
//! Neither the ROM nor the built fixture is in this repository; the test
//! runs when `RSEMU_RP2350_DIR` names the directory
//! `scripts/fetch-testdata.sh rp2350` left behind, and skips (with a note)
//! when that corpus was built before the fixture existed:
//!
//! ```sh
//! RSEMU_RP2350_DIR=testdata/rp2350 cargo test --release --test rp2350_riscv_uart_rx -- --nocapture
//! ```
//!
//! What it proves, at 115200 baud from a 150 MHz clk_peri — a frame of ten
//! bits of 1302 cycles, 86.8 µs (datasheet §12.1.3) — with the host
//! sending bursts to UART1's port:
//!
//! * a reader fast enough sees every character, each a frame after the last;
//! * a reader that looks away keeps the FIFO's 32 (§12.1.2) and loses the
//!   rest to an overrun, `OERIS` set (§12.1.8);
//! * the receive interrupt comes at its `RXIFLSEL` level (§12.1.6.2): at an
//!   eighth, three interrupts for twelve characters, four frames apart;
//! * `DMAONERR` holds the receive DMA request while the overrun interrupt
//!   stands, and lets it go when `UARTICR` clears it (§12.1.5).

#![cfg(feature = "machine-rp2350a-riscv")]

use std::path::PathBuf;

use rsemu::core::clock::GlobalTime;
use rsemu::host::chardev::ports;
use rsemu::machine::catalog;

/// What the host sends after each `ready` line.
const BURSTS: [(&str, &[u8]); 4] = [
    ("ready fast", b"0123456789abcdef"),
    ("ready slow", b"0123456789:;<=>?@ABCDEFGHIJKLMNOPQRSTUVW"),
    ("ready irq", b"abcdefghijkl"),
    ("ready dma", b"0123456789:;<=>?@ABCDEFGHIJKLMNOPQRSTUVW"),
];

/// The fixture, or `None` (with a note) when the corpus was not fetched or
/// predates it.
fn fixture() -> Option<(PathBuf, Vec<u8>)> {
    let Some(dir) = std::env::var_os("RSEMU_RP2350_DIR") else {
        eprintln!("RSEMU_RP2350_DIR is not set: skipping (scripts/fetch-testdata.sh rp2350)");
        return None;
    };
    let dir = PathBuf::from(dir);
    let Ok(firmware) = std::fs::read(dir.join("build-sdk-riscv/uart_rx.bin")) else {
        eprintln!(
            "{} has no build-sdk-riscv/uart_rx.bin: skipping (scripts/fetch-testdata.sh rp2350 builds \
             it)",
            dir.display()
        );
        return None;
    };
    Some((dir, firmware))
}

/// Run the fixture on the catalog's `rp2350a-riscv`, feeding each burst on its
/// cue, and return what it printed up to `done`.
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
    let uart1 = ports::open(&options.realize.hosts, "uart1").expect("UART1 opened it");
    let mut out = String::new();
    let mut fed = 0;
    for _ in 0..3000 {
        machine
            .run_for(GlobalTime::from_nanos(1_000_000))
            .expect("it runs");
        out.push_str(&String::from_utf8_lossy(&console.drain()));
        if let Some((cue, burst)) = BURSTS.get(fed)
            && out.contains(&format!("{cue}\r\n"))
        {
            assert_eq!(uart1.feed(burst), burst.len());
            fed += 1;
        }
        if out.contains("done\r\n") {
            break;
        }
    }
    Some(out)
}

/// The value after `key=` on the line starting with `line`.
fn field(out: &str, line: &str, key: &str) -> String {
    let text = out
        .lines()
        .find(|l| l.starts_with(line))
        .unwrap_or_else(|| panic!("no `{line}` line in {out:?}"));
    text.split_whitespace()
        .find_map(|word| word.strip_prefix(key)?.strip_prefix('='))
        .unwrap_or_else(|| panic!("no `{key}=` in {text:?}"))
        .to_string()
}

fn number(out: &str, line: &str, key: &str) -> u64 {
    field(out, line, key)
        .parse()
        .unwrap_or_else(|_| panic!("`{key}=` on `{line}` is not a number"))
}

/// What the fixture must report, on either board.
fn check(out: &str) {
    assert!(out.contains("rp2350: uart rx"), "{out:?}");
    assert!(out.contains("done\r\n"), "{out:?}");
    // A frame apart: 86.8 µs, read on a microsecond timer.
    assert_eq!(field(out, "fast", "text"), "0123456789abcdef");
    let (min, max) = (number(out, "fast", "min"), number(out, "fast", "max"));
    assert!(
        (86..=87).contains(&min) && (86..=87).contains(&max),
        "{out:?}"
    );
    // The FIFO's 32, the 32nd being 'O', and an overrun.
    assert_eq!(number(out, "slow", "got"), 32, "{out:?}");
    assert_eq!(number(out, "slow", "oe"), 1, "{out:?}");
    assert_eq!(number(out, "slow", "last"), u64::from(b'O'), "{out:?}");
    // Three interrupts, four frames (347.2 µs) apart, nothing left over.
    assert_eq!(number(out, "irq", "count"), 3, "{out:?}");
    for gap in ["gap1", "gap2"] {
        let got = number(out, "irq", gap);
        assert!((346..=348).contains(&got), "{gap}: {got} us in {out:?}");
    }
    assert_eq!(number(out, "irq", "left"), 0, "{out:?}");
    // Held while the overrun interrupt stood; the FIFO's 32 once cleared.
    assert_eq!(number(out, "dma", "held"), 0, "{out:?}");
    assert_eq!(number(out, "dma", "after"), 32, "{out:?}");
    assert_eq!(number(out, "dma", "first"), u64::from(b'0'), "{out:?}");
}

#[test]
fn pico_sdk_firmware_receives_the_host_at_line_rate_on_risc_v() {
    let Some(out) = run_fixture() else {
        return;
    };
    eprintln!("{out}");
    check(&out);
}
