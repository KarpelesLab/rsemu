//! **The RISC-V twin of `tests/rp2350_pin_waves.rs`**: the same fixture
//! source, built for the Hazard3 cores (`build-sdk-riscv/`), on the
//! `rp2350a-riscv` board, held to the same assertions. Only the board's name
//! and the corpus directory differ from that file; keep the two in step.
//! What follows is that file's own account.
//!
//! Waveforms on pins nobody observes, as pico-sdk firmware
//! (`tests/fixtures/rp2350-sdk/pin_waves.c`) started by the real boot ROM
//! reads them on the `rp2350a` board.
//!
//! The board is the catalog's, with nothing on any pin: no jumper, no GPIO
//! interrupt enabled, no PIO program sampling one. A PWM output and an SPI
//! master's clock and data are then waveforms nobody is told the edges of,
//! and the model works them out only when software reads a register they
//! show through. What software sees must be what it would on the part:
//!
//! * `INTR`'s raw edge bits latch every edge of a PWM output whether or not
//!   anybody read the pin in between (datasheet §9.5) — both edges after
//!   a few periods, none within one phase and only the fall after it, and
//!   both for a pulse of one microsecond in a millisecond that no read
//!   ever looked at;
//! * an instruction forced into a disabled PIO state machine through
//!   `SMx_INSTR` (`pio_sm_exec`) reads the PWM's level of its own cycle,
//!   which agrees with `gpio_get` beside it;
//! * an SPI master's SCK and TX pins polled through `gpio_get_all` while a
//!   byte goes out show its sixteen clock edges and its bits, and an
//!   unpolled byte leaves its clock's edges in `INTR`;
//! * a UART's TX pin polled while a character goes out shows its frame, and
//!   an unpolled character leaves its edges in `INTR`.
//!
//! Neither the ROM nor the built fixture is in this repository; the test
//! runs when `RSEMU_RP2350_DIR` names the directory
//! `scripts/fetch-testdata.sh rp2350` left behind:
//!
//! ```sh
//! RSEMU_RP2350_DIR=testdata/rp2350 cargo test --release --test rp2350_riscv_pin_waves -- --nocapture
//! ```

#![cfg(feature = "machine-rp2350a-riscv")]

use std::path::PathBuf;

use rsemu::core::clock::GlobalTime;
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
    if !dir.join(BUILD).join("pin_waves.bin").is_file() {
        eprintln!(
            "{} has no {BUILD}/pin_waves.bin: skipping (scripts/fetch-testdata.sh rp2350 builds it)",
            dir.display()
        );
        return None;
    }
    Some(dir)
}

/// The number after `key=` on `line`, in `radix`.
fn field(line: &str, key: &str, radix: u32) -> u32 {
    let at = line
        .find(&format!("{key}="))
        .unwrap_or_else(|| panic!("no {key} in {line:?}"));
    let rest = &line[at + key.len() + 1..];
    let end = rest
        .find(|c: char| !c.is_ascii_alphanumeric())
        .unwrap_or(rest.len());
    u32::from_str_radix(&rest[..end], radix).expect("a number")
}

#[test]
fn software_reads_the_waveforms_nobody_observes() {
    let Some(dir) = corpus() else { return };
    let firmware = std::fs::read(dir.join(BUILD).join("pin_waves.bin")).expect("the built fixture");
    let rom =
        std::fs::read(dir.join("bootrom-a2/bootrom-combined.bin")).expect("the boot ROM image");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("bootrom", rom);
    options.realize.media.insert("firmware", firmware);
    let registry = catalog::registry().expect("a registry");
    let source = catalog::machine(BOARD)
        .expect("this build ships the board")
        .source;
    let mut machine = rsemu::machine::build(BOARD, source, &registry, &options)
        .unwrap_or_else(|e| panic!("{BOARD} does not realize: {e}"));
    let console = ports::open(&options.realize.hosts, "console").expect("UART0 opened it");

    let mut out = String::new();
    for _ in 0..500 {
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
    let line = |prefix: &str| -> &str {
        out.lines()
            .find(|l| l.starts_with(prefix))
            .unwrap_or_else(|| panic!("no `{prefix}` line in {out}"))
    };

    // Edge low is bit 0, edge high bit 1.
    assert_eq!(
        field(line("pwm edges="), "edges", 16),
        3,
        "both edges in 3 ms"
    );
    let phase = line("pwm phase ");
    assert_eq!(field(phase, "high", 16), 0, "100 us into the high phase");
    assert_eq!(
        field(phase, "fell", 16),
        1,
        "and 500 us later, the fall only"
    );
    assert_eq!(
        field(line("pwm pulse edges="), "edges", 16),
        3,
        "a pulse no read saw"
    );

    // A forced IN reads the waveform of its own cycle: half high, and the
    // same as gpio_get a few cycles later but within a few edges.
    let pio = line("pio exec ");
    let high = field(pio, "high", 10);
    let agree = field(pio, "agree", 10);
    assert!((150..=250).contains(&high), "{high} of 400 samples high");
    assert!(agree >= 390, "{agree} of 400 agree with gpio_get");

    // Sixteen clock edges and 0xa5 on TX, mode 0; and the latch.
    let spi = line("spi poll ");
    assert_eq!(field(spi, "transitions", 10), 16);
    assert_eq!(field(spi, "bits", 16), 0xa5);
    assert_eq!(field(line("spi intr "), "sck", 16), 3);

    // A UART's TX pin polled through a character, and the latch after one
    // nobody polled.
    assert_eq!(field(line("uart poll "), "transitions", 10), 10);
    assert_eq!(field(line("uart intr "), "tx", 16), 3);
}
