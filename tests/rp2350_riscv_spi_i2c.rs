//! **The RISC-V twin of `tests/rp2350_spi_i2c.rs`**: the same fixture source,
//! built for the Hazard3 cores (`build-sdk-riscv/`), on the `rp2350a-riscv`
//! board, held to the same assertions — the firmware is architecture-neutral
//! C, and what it measures and prints does not depend on which pair of
//! processors the chip is running on. Only the board's name, the corpus
//! directory and the processor type differ from that file; keep the two in
//! step. What follows is that file's own account.
//!
//! The RP2350's SPI and I2C controllers under pico-sdk's own drivers.
//!
//! A bare `rp2350a-riscv` has nothing on either bus, so the firmware half of this
//! runs on the catalog board *plus three lines*: an AT24C02 on `i2c0`, a
//! serial flash on `spi0`, and a wire from GP17 to that flash's chip select —
//! which is also the worked example of how a board file attaches a target.
//! `tests/fixtures/rp2350-sdk/bus.c` then does what real firmware does: an
//! I2C bus scan, an EEPROM page write with acknowledge polling and a read
//! back through a repeated START, an SPI loopback, and a JEDEC-ID read, a
//! page program and a read from the flash with the chip select as a plain
//! GPIO.
//!
//! Like `tests/rp2350_sdk.rs`, the firmware test runs when `RSEMU_RP2350_DIR`
//! names the fetched corpus:
//!
//! ```sh
//! RSEMU_RP2350_DIR=testdata/rp2350 cargo test --release --test rp2350_spi_i2c -- --nocapture
//! ```

#![cfg(all(feature = "machine-rp2350a-riscv", feature = "dev-at24c"))]

use std::path::PathBuf;
use std::sync::Arc;

use rsemu::core::Captured;
use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::cpu::riscv::Hart;
use rsemu::host::chardev::{CharPort, ports};
use rsemu::machine::{Machine, catalog};

/// What a board adds to a Pico 2 to put a part on each bus. The EEPROM's
/// write cycle is five ticks of a 1 kHz clock: the datasheet's 5 ms.
const TARGETS: &str = r#"
  object eeprom "atmel.at24c" { clock = xtal / 12000, bus = "i2c0", chip = 0, write-ticks = 5 }
  object nor    "flash.spinor" { size = 1M, bus = "spi0", cs = 0 }
  wire io_bank0.gpio17 -> spi0.csn0 { pull = "up" }
}
"#;

/// The catalog's `rp2350a-riscv` with [`TARGETS`] inside its closing brace.
fn source_with_targets() -> String {
    let entry = catalog::machine("rp2350a-riscv").expect("this build ships the board");
    let body = entry
        .source
        .trim_end()
        .strip_suffix('}')
        .expect("a machine block ends with a brace");
    format!("{body}{TARGETS}")
}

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

struct Board {
    machine: Machine,
    cpus: Vec<Arc<Hart>>,
    console: Arc<CharPort>,
}

/// Build `source` around `rom` and a flash holding `firmware`.
fn board(source: &str, rom: Vec<u8>, firmware: Vec<u8>) -> Board {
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
        .with_bindings(bindings);
    options.realize.media.insert("bootrom", rom);
    options.realize.media.insert("firmware", firmware);
    let registry = catalog::registry().expect("a registry");
    let machine = rsemu::machine::build("rp2350a-riscv", source, &registry, &options)
        .unwrap_or_else(|e| panic!("the board does not realize: {e}"));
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
                format!(
                    "core {n}: pc={:#010x} ra={:#010x} sp={:#010x} a0={:#x} a1={:#x}",
                    cpu.pc(),
                    cpu.x(1) as u32,
                    cpu.x(2) as u32,
                    cpu.x(10) as u32,
                    cpu.x(11) as u32,
                )
            })
            .collect::<Vec<_>>()
            .join("\n")
    }

    fn rd(&self, addr: u64) -> u32 {
        self.machine
            .space("mem")
            .expect("the memory space")
            .read(
                addr,
                Width::U32,
                MemAttrs::DEFAULT.with_secure(true).with_privileged(true),
            )
            .unwrap_or_else(|e| panic!("{addr:#x}: {e:?}")) as u32
    }

    fn wr(&self, addr: u64, value: u32) {
        self.machine
            .space("mem")
            .expect("the memory space")
            .write(
                addr,
                Width::U32,
                u64::from(value),
                MemAttrs::DEFAULT.with_secure(true).with_privileged(true),
            )
            .unwrap_or_else(|e| panic!("{addr:#x}: {e:?}"));
    }
}

const SPI0: u64 = 0x4008_0000;
const SPI1: u64 = 0x4008_8000;
const I2C0: u64 = 0x4009_0000;
const I2C1: u64 = 0x4009_8000;
const RESETS: u64 = 0x4002_0000;
const SET: u64 = 0x2000;
const CLR: u64 = 0x3000;

/// The four blocks answer where the datasheet puts them, on the stock board
/// and on the one with targets, and the atomic aliases reach them.
#[test]
fn the_controllers_are_mapped_and_reset_as_the_datasheet_says() {
    let stock = catalog::machine("rp2350a-riscv").expect("the board").source;
    for source in [stock.to_string(), source_with_targets()] {
        let b = board(&source, vec![0; 32 * 1024], Vec::new());
        // No ROM and no SDK ran, so all four are still held in reset and
        // read zero: release them, as `spi_init` and `i2c_init` would.
        assert_eq!(b.rd(SPI0 + 0xfe0), 0, "held in reset at power-on");
        b.wr(RESETS + CLR, (3 << 4) | (3 << 18));
        for spi in [SPI0, SPI1] {
            assert_eq!(b.rd(spi + 0x0c), 0x3, "SSPSR: TFE | TNF");
            assert_eq!(b.rd(spi + 0x18), 0x8, "SSPRIS: TXRIS");
            assert_eq!(b.rd(spi + 0xfe0), 0x22, "SSPPERIPHID0");
            assert_eq!(b.rd(spi + 0xfe8), 0x34, "SSPPERIPHID2");
            b.wr(spi + SET + 0x04, 0x2);
            assert_eq!(b.rd(spi + 0x04), 0x2, "hw_set_bits(cr1, SSE)");
            b.wr(spi + CLR + 0x04, 0x2);
            assert_eq!(b.rd(spi + 0x04), 0);
        }
        for i2c in [I2C0, I2C1] {
            assert_eq!(b.rd(i2c), 0x65, "IC_CON");
            assert_eq!(b.rd(i2c + 0x04), 0x55, "IC_TAR");
            assert_eq!(b.rd(i2c + 0x70), 0x6, "IC_STATUS: TFE | TFNF");
            assert_eq!(b.rd(i2c + 0xf8), 0x3230_312a, "IC_COMP_VERSION");
            assert_eq!(b.rd(i2c + 0xfc), 0x4457_0140, "IC_COMP_TYPE");
            b.wr(i2c + SET + 0x6c, 0x1);
            assert_eq!(b.rd(i2c + 0x9c), 0x1, "IC_ENABLE_STATUS");
            assert_eq!(b.rd(i2c + 0x34), 0x10, "IC_RAW_INTR_STAT: TX_EMPTY");
            b.wr(i2c + CLR + 0x6c, 0x1);
            assert_eq!(b.rd(i2c + 0x9c), 0);
        }
    }
}

/// `bus.c` on the board with an EEPROM and a flash attached.
#[test]
fn pico_sdk_drives_an_eeprom_and_a_flash() {
    let Some(dir) = corpus() else { return };
    let firmware = std::fs::read(dir.join("build-sdk-riscv/bus.bin")).expect("the built fixture");
    let rom =
        std::fs::read(dir.join("bootrom-a2/bootrom-combined.bin")).expect("the boot ROM image");
    let mut b = board(&source_with_targets(), rom, firmware);
    // stdio translates `\n` to CRLF.
    let out = b.run_until("done\r\n", 4000);
    let lines: Vec<&str> = out.lines().collect();
    let expected = [
        "rp2350: bus",
        // 150 MHz / 1500.
        "i2c baud 100000",
        // One part, at 1010 000.
        "i2c scan: 50",
        // PICO_ERROR_GENERIC: the address was not acknowledged.
        "i2c absent -1",
        "i2c write 5",
        // The EEPROM's write cycle was visible as NACKs.
        "i2c polled yes",
        "i2c read 4: de ad be ef",
        // 150 MHz / (2 * 75), both as returned and as read back.
        "spi baud 1000000 1000000",
        "spi loopback ok",
        // Winbond, W25Q, 2^20 bytes.
        "spi jedec ef 40 14",
        "spi deselected ff ff ff",
        "spi read rsemu",
        "done",
    ];
    assert_eq!(lines, expected, "console: {out:?}\n{}", b.whereabouts());
}
