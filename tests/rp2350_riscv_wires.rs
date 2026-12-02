//! **The RISC-V twin of `tests/rp2350_wires.rs`**: the same fixture source,
//! built for the Hazard3 cores (`build-sdk-riscv/`), on the `rp2350a-riscv`
//! board, held to the same assertions — the firmware is architecture-neutral
//! C, and what it measures and prints does not depend on which pair of
//! processors the chip is running on. Only the board's name and the corpus
//! directory differ from that file; keep the two in step. What follows is
//! that file's own account.
//!
//! Peripherals on the `rp2350a` board talking to each other over jumper
//! wires, bit by bit, under pico-sdk firmware
//! (`tests/fixtures/rp2350-sdk/wires.c`) started by the real boot ROM.
//!
//! The board is the catalog's plus five jumpers.
//!
//! GP4, UART1's TX, goes to GP1, UART0's RX. What UART0 receives is then
//! decoded from UART1's waveform at UART0's own bit rate, so the test can
//! ask for what a real pair of UARTs does when the rates agree and when they
//! do not: the characters; wrong characters and a framing error from a
//! transmitter at half the rate; nothing from one three times too fast; a
//! break; a parity error; and a receive interrupt nine and a half bit times
//! after the start bit.
//!
//! SPI0's SCK, CSn and TX go to SPI1's, and SPI1's TX back to SPI0's RX:
//! pico-examples' `spi/spi_master_slave` with both halves on one chip. SPI1
//! is made a slave with `spi_set_slave` and answers SPI0 bit for bit, in
//! mode 0 and mode 3, and a GPIO interrupt on the slave's clock pin counts
//! the edges of a slower byte.
//!
//! Neither the ROM nor the built fixture is in this repository; the test
//! runs when `RSEMU_RP2350_DIR` names the directory
//! `scripts/fetch-testdata.sh rp2350` left behind:
//!
//! ```sh
//! RSEMU_RP2350_DIR=testdata/rp2350 cargo test --release --test rp2350_riscv_wires -- --nocapture
//! ```

#![cfg(feature = "machine-rp2350a-riscv")]

use std::path::PathBuf;

use rsemu::core::clock::GlobalTime;
use rsemu::host::chardev::ports;
use rsemu::machine::catalog;

/// The board this file is about, and where its firmware was built.
const BOARD: &str = "rp2350a-riscv";
const BUILD: &str = "build-sdk-riscv";

/// What the breadboard adds.
const BREADBOARD: &str = r#"
  wire io_bank0.gpio4  -> io_bank0.gpio1
  wire io_bank0.gpio18 -> io_bank0.gpio14
  wire io_bank0.gpio17 -> io_bank0.gpio13
  wire io_bank0.gpio19 -> io_bank0.gpio12
  wire io_bank0.gpio15 -> io_bank0.gpio16
}
"#;

fn source() -> String {
    let entry = catalog::machine(BOARD).expect("this build ships the board");
    let body = entry
        .source
        .trim_end()
        .strip_suffix('}')
        .expect("a machine block ends with a brace");
    format!("{body}{BREADBOARD}")
}

/// The corpus directory, or `None` (with a note) when it was not fetched.
fn corpus() -> Option<PathBuf> {
    let Some(dir) = std::env::var_os("RSEMU_RP2350_DIR") else {
        eprintln!("RSEMU_RP2350_DIR is not set: skipping (scripts/fetch-testdata.sh rp2350)");
        return None;
    };
    let dir = PathBuf::from(dir);
    if !dir.join(BUILD).join("wires.bin").is_file() {
        eprintln!(
            "{} has no {BUILD}/wires.bin: skipping (scripts/fetch-testdata.sh rp2350 builds it)",
            dir.display()
        );
        return None;
    }
    Some(dir)
}

#[test]
fn peripherals_talk_to_each_other_over_jumpers() {
    let Some(dir) = corpus() else { return };
    let firmware = std::fs::read(dir.join(BUILD).join("wires.bin")).expect("the built fixture");
    let rom =
        std::fs::read(dir.join("bootrom-a2/bootrom-combined.bin")).expect("the boot ROM image");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("bootrom", rom);
    options.realize.media.insert("firmware", firmware);
    let registry = catalog::registry().expect("a registry");
    let mut machine = rsemu::machine::build(BOARD, &source(), &registry, &options)
        .unwrap_or_else(|e| panic!("{BOARD} does not realize: {e}"));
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
    println!("{out}");
    assert!(out.contains("done\r\n"), "it did not finish: {out:?}");
    let has = |line: &str| {
        assert!(out.lines().any(|l| l == line), "missing {line:?} in {out}");
    };

    // The same rate at both ends: "jumper!", clean.
    has("same n=7: 06a 075 06d 070 065 072 021");
    // 0x55 at half the rate is 0 1010 1010 1 with every bit doubled: a
    // first frame of 0 0110 0110 whose stop bit is low, and from the next
    // falling edge a second of 0 0110 0111 with a good one. The framing
    // error stands in UARTRSR, which is where this PL011's UARTDR gets its
    // error bits, until it is cleared.
    has("slow n=2: 166 1e6");
    has("slow ris=080");
    // Three times too fast, a start bit is over before its middle.
    has("fast n=0:");
    // Two milliseconds of low is one break, once.
    has("break n=1: 500");
    // 'p' with an even parity bit read as odd, 'q' with both ends agreeing.
    has("parity n=2: 270 071");
    // The receive interrupt, nine and a half bit times of 8.68 us after
    // the character was written.
    let line = out
        .lines()
        .find(|l| l.starts_with("irq char=7a us="))
        .unwrap_or_else(|| panic!("no interrupt line in {out}"));
    let us: u64 = line["irq char=7a us=".len()..].parse().expect("a number");
    assert!((82..=90).contains(&us), "the interrupt came after {us} us");

    // SPI0 to SPI1 and back, eight bytes each way: the master read what
    // the slave had queued (seed × 3 + 5i) and the slave heard what the
    // master sent (seed + i). Eight bytes at 1 MHz are 64 us.
    for (mode, master, slave) in [
        ("spi mode0", "e0..03", "a0..a7"),
        ("spi mode3", "93..b6", "31..38"),
    ] {
        let line = out
            .lines()
            .find(|l| l.starts_with(mode))
            .unwrap_or_else(|| panic!("no `{mode}` line in {out}"));
        let want = format!("{mode} ok master={master} slave={slave} n=8 us=");
        assert!(line.starts_with(&want), "{line:?} is not {want:?}…");
        let us: u64 = line[want.len()..].parse().expect("a number");
        assert!((64..=80).contains(&us), "{mode}: eight bytes took {us} us");
    }
    // An empty slave sends zeros and still hears; and a GPIO interrupt on
    // the slave's clock pin took each of the eight rising edges of a byte
    // sent at 50 kHz, which is 160 us of it.
    let line = out
        .lines()
        .find(|l| l.starts_with("spi empty "))
        .unwrap_or_else(|| panic!("no `spi empty` line in {out}"));
    let want = "spi empty master=00 slave=5a edges=8 us=";
    assert!(line.starts_with(want), "{line:?} is not {want:?}…");
    let us: u64 = line[want.len()..].parse().expect("a number");
    assert!((160..=175).contains(&us), "a byte at 50 kHz took {us} us");
    // Its clock pin muxed away, it hears nothing, and the master reads
    // eight times over the one bit the selected slave put on its TX pin:
    // the top bit of 0x99.
    has("spi unmuxed master=ff readable=0");
}
