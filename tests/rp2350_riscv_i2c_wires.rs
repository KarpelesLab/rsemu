//! **The RISC-V twin of `tests/rp2350_i2c_wires.rs`**: the same fixture
//! source, built for the Hazard3 cores (`build-sdk-riscv/`), on the
//! `rp2350a-riscv` board, held to the same assertions — the firmware is
//! architecture-neutral C. Only the board's name and the corpus directory
//! differ from that file; keep the two in step. What follows is that file's
//! own account.
//!
//! I2C at bit level on the `rp2350a` board: pico-sdk firmware
//! (`tests/fixtures/rp2350-sdk/i2c_wires.c`) started by the real boot ROM,
//! with I2C0 a `pico_i2c_slave`, I2C1 and a PIO program its masters, and
//! the three joined by jumpers as a breadboard joins them — each line one
//! net with a pull-up.
//!
//! * pico-examples' `i2c/slave_mem_i2c`: I2C1 writes a message into the
//!   slave's memory, sets the address without a STOP and reads it back in
//!   two parts with repeated STARTs; the slave stretches the clock for each
//!   byte it is asked for, until its interrupt handler supplies it.
//! * A bus scan from I2C1 finds the slave's address and nothing else.
//! * A GPIO interrupt on both lines decodes what I2C1 puts on them: START,
//!   address, data, the acknowledges, STOP, and a NACKed address.
//! * pico-examples' `pio/i2c` master writes and reads the hardware slave,
//!   and gets a NACK from an address nobody has.
//! * pico-examples' `pio/spi` master against SPI1 as a hardware slave, in
//!   mode 3 and mode 0.
//!
//! Neither the ROM nor the built fixture is in this repository; the test
//! runs when `RSEMU_RP2350_DIR` names the directory
//! `scripts/fetch-testdata.sh rp2350` left behind:
//!
//! ```sh
//! RSEMU_RP2350_DIR=testdata/rp2350 cargo test --release --test rp2350_riscv_i2c_wires -- --nocapture
//! ```

#![cfg(feature = "machine-rp2350a-riscv")]

use std::path::PathBuf;

use rsemu::core::clock::GlobalTime;
use rsemu::host::chardev::ports;
use rsemu::machine::catalog;

/// The board this file is about, and where its firmware was built.
const BOARD: &str = "rp2350a-riscv";
const BUILD: &str = "build-sdk-riscv";

/// What the breadboard adds: two I2C nets of three pins each, and the SPI
/// jumpers. A jumper on an open-drain bus carries a level both ways, so it
/// is written both ways: every pin on the net drives it and reads it back.
const BREADBOARD: &str = r#"
  wire io_bank0.gpio6  -> io_bank0.gpio4 { pull = "up" }
  wire io_bank0.gpio8  -> io_bank0.gpio4 { pull = "up" }
  wire io_bank0.gpio4  -> io_bank0.gpio6
  wire io_bank0.gpio4  -> io_bank0.gpio8
  wire io_bank0.gpio7  -> io_bank0.gpio5 { pull = "up" }
  wire io_bank0.gpio9  -> io_bank0.gpio5 { pull = "up" }
  wire io_bank0.gpio5  -> io_bank0.gpio7
  wire io_bank0.gpio5  -> io_bank0.gpio9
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
    if !dir.join(BUILD).join("i2c_wires.bin").is_file() {
        eprintln!(
            "{} has no {BUILD}/i2c_wires.bin: skipping (scripts/fetch-testdata.sh rp2350 builds it)",
            dir.display()
        );
        return None;
    }
    Some(dir)
}

#[test]
fn i2c_masters_and_a_slave_talk_over_jumpers() {
    let Some(dir) = corpus() else { return };
    let firmware = std::fs::read(dir.join(BUILD).join("i2c_wires.bin")).expect("the built fixture");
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

    // slave_mem_i2c, twice: the message written, the address set without a
    // STOP, and the message read back in two parts.
    for (at, rest) in [(0x00, 0x05), (0x20, 0x25)] {
        has("mem seek count=1");
        has(&format!("mem read {at:02x} count=5 'Hello'"));
        has(&format!(
            "mem read {rest:02x} count=19 ', I2C slave! - 0x{at:02X}'"
        ));
        // The address and twenty-four bytes at 100 kHz, as the part times
        // them: HCNT + SPKLEN + 7 high and LCNT + 1 low (datasheet
        // 12.2.14.1) make each SCL period 1564 cycles of 150 MHz, not the
        // 1500 pico-sdk asked for — 2346 us of bit slots rather than 2250 —
        // and the firmware waits for each byte before it writes the next.
        let line = out
            .lines()
            .find(|l| l.starts_with(&format!("mem write {at:02x} count=25 us=")))
            .unwrap_or_else(|| panic!("no write line for {at:02x} in {out}"));
        let us: u64 = line.rsplit('=').next().unwrap().parse().unwrap();
        assert!((2350..=2600).contains(&us), "25 bytes took {us} us");
    }
    has("scan: 17");
    // START, the address with W and its ACK, three data bytes each
    // acknowledged, STOP; then a NACKed address and its STOP.
    has("sniff count=3 nak=-1: S 2e+ 80+ 42+ 99+ P S 46- P");
    has("sniff mem=42 99");
    has("pio write=0 mem=PIO");
    has("pio seek=0 read=0 'Hello'");
    has("pio nak=-1");
    has("after pio 1 2 IO");
    // The PIO SPI master read what SPI1 had queued (seed × 3 + 5i) and
    // SPI1 heard what the master sent (seed + i).
    has("pio spi mode3 master: 90 95 9a 9f a4 a9 ae b3 slave n=8: 30 31 32 33 34 35 36 37");
    has("pio spi mode0 master: 20 25 2a 2f 34 39 3e 43 slave n=8: 60 61 62 63 64 65 66 67");
}
