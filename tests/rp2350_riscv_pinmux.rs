//! **The RISC-V twin of `tests/rp2350_pinmux.rs`**: the same fixture source,
//! built for the Hazard3 cores (`build-sdk-riscv/`), on the `rp2350a-riscv`
//! board, held to the same assertions — the firmware is architecture-neutral
//! C, and what it measures and prints does not depend on which pair of
//! processors the chip is running on. Only the board's name, the corpus
//! directory and the processor type differ from that file; keep the two in
//! step. What follows is that file's own account.
//!
//! The RP2350's peripheral signals on its pins, under pico-sdk's own drivers.
//!
//! `tests/fixtures/rp2350-sdk/pinmux.c` does what firmware does with
//! `gpio_set_function` and looks at the consequences: a UART that reaches the
//! console only through a muxed pin (and through `UART_AUX`), a PWM output
//! read back by the SIO, by a second slice's B input, by a GPIO interrupt and
//! by a PIO program, a hardware UART transmitting into pico-examples'
//! `uart_rx.pio` over a jumper, and an I2C and an SPI controller that reach
//! their targets only while their pins are muxed and pulled up.
//!
//! The board is the catalog's `rp2350a-riscv` plus what a breadboard would add: the
//! two bus targets `tests/rp2350_spi_i2c.rs` uses and two jumper wires.
//!
//! Like `tests/rp2350_sdk.rs`, it runs when `RSEMU_RP2350_DIR` names the
//! fetched corpus:
//!
//! ```sh
//! RSEMU_RP2350_DIR=testdata/rp2350 cargo test --release --test rp2350_pinmux -- --nocapture
//! ```

#![cfg(all(
    feature = "machine-rp2350a-riscv",
    feature = "dev-at24c",
    feature = "dev-flash-spinor"
))]

use std::path::PathBuf;
use std::sync::Arc;

use rsemu::core::Captured;
use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::cpu::riscv::Hart;
use rsemu::dev::rp2::pins::{PIN_BANK, PinBank};
use rsemu::host::chardev::{CharPort, ports};
use rsemu::machine::{Machine, catalog};

/// What the breadboard adds: an EEPROM on I2C0 and a flash on SPI0 (chip
/// select on GP17), UART1's TX jumpered to the PIO receiver's pin, and PWM5 A
/// jumpered to PWM6 B.
const BREADBOARD: &str = r#"
  object eeprom "atmel.at24c" { clock = xtal / 12000, bus = "i2c0", chip = 0, write-ticks = 5 }
  object nor    "flash.spinor" { size = 1M, bus = "spi0", cs = 0 }
  wire io_bank0.gpio17 -> spi0.csn0 { pull = "up" }
  wire io_bank0.gpio8  -> io_bank0.gpio9
  wire io_bank0.gpio10 -> io_bank0.gpio13
}
"#;

fn source() -> String {
    let entry = catalog::machine("rp2350a-riscv").expect("this build ships the board");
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
    uart1: Arc<CharPort>,
    pins: Arc<PinBank>,
}

fn board(rom: Vec<u8>, firmware: Vec<u8>) -> Board {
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
    let machine = rsemu::machine::build("rp2350a-riscv", &source(), &registry, &options)
        .unwrap_or_else(|e| panic!("the board does not realize: {e}"));
    let console = ports::open(&options.realize.hosts, "console").expect("UART0 opened it");
    let uart1 = ports::open(&options.realize.hosts, "uart1").expect("UART1 opened it");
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
        uart1,
        pins,
    }
}

impl Board {
    /// Run a millisecond and return what the console printed in it.
    fn step(&mut self) -> String {
        self.machine
            .run_for(GlobalTime::from_nanos(1_000_000))
            .expect("it runs");
        String::from_utf8_lossy(&self.console.drain()).into_owned()
    }

    fn whereabouts(&self) -> String {
        self.cpus
            .iter()
            .enumerate()
            .map(|(n, cpu)| {
                format!(
                    "core {n}: pc={:#010x} ra={:#010x}",
                    cpu.pc(),
                    cpu.x(1) as u32
                )
            })
            .collect::<Vec<_>>()
            .join("\n")
    }
}

/// The number after `prefix` on the line that starts with it.
fn number(lines: &[&str], prefix: &str) -> i64 {
    let line = lines
        .iter()
        .find(|l| l.starts_with(prefix))
        .unwrap_or_else(|| panic!("no line starts with {prefix:?} in {lines:#?}"));
    line[prefix.len()..]
        .split_whitespace()
        .next()
        .and_then(|word| word.parse().ok())
        .unwrap_or_else(|| panic!("no number after {prefix:?} in {line:?}"))
}

fn within(lines: &[&str], prefix: &str, low: i64, high: i64) {
    let n = number(lines, prefix);
    assert!(
        (low..=high).contains(&n),
        "{prefix:?} is {n}, expected {low}..={high}\n{lines:#?}"
    );
}

const RESETS: u64 = 0x4002_0000;
const IO_BANK0: u64 = 0x4002_8000;
const PADS_BANK0: u64 = 0x4003_8000;
const PWM: u64 = 0x400a_8000;
const SIO_GPIO_IN: u64 = 0xd000_0004;
const CLR: u64 = 0x3000;

/// The whole path with no firmware in the way: the registers written by
/// hand on a board whose cores have nothing to run. PWM5's A output on GP10
/// crosses the jumper and clocks slice 6 through its B pin, edge by edge on
/// the scheduler's own clock; PWM7's A output on GP14, which nothing
/// observes, costs no event and still reads as a waveform. (A read made from
/// out here, by no processor, is answered where the pins last stood — the
/// last edge delivered — which is why GP14 is on a period of its own.)
#[test]
fn a_pwm_output_clocks_another_slice_over_a_jumper() {
    let mut b = board(vec![0; 32 * 1024], Vec::new());
    let space = Arc::clone(b.machine.space("mem").expect("the memory space"));
    let wr = |addr: u64, value: u32| {
        space
            .write(
                addr,
                Width::U32,
                u64::from(value),
                MemAttrs::DEFAULT.with_secure(true).with_privileged(true),
            )
            .unwrap_or_else(|e| panic!("{addr:#x}: {e:?}"));
    };
    let rd = |addr: u64| {
        space
            .read(
                addr,
                Width::U32,
                MemAttrs::DEFAULT.with_secure(true).with_privileged(true),
            )
            .unwrap_or_else(|e| panic!("{addr:#x}: {e:?}")) as u32
    };
    // Out of reset: IO_BANK0, PADS_BANK0, PWM.
    wr(RESETS + CLR, 1 << 6 | 1 << 9 | 1 << 16);
    // gpio_set_function(pin, GPIO_FUNC_PWM): input on, not isolated.
    for pin in [10u64, 13, 14] {
        wr(PADS_BANK0 + 4 + 4 * pin, 0x56);
        wr(IO_BANK0 + 8 * pin + 4, 4);
    }
    let slice = |n: u64, reg: u64| PWM + 0x14 * n + reg;
    // Slice 6 counts rising edges of its B pin.
    wr(slice(6, 0x00), 1 | 2 << 4);
    // Slice 7: 97 cycles a period, A high for 20 of them.
    wr(slice(7, 0x10), 96);
    wr(slice(7, 0x0c), 20);
    wr(slice(7, 0x00), 1);
    // Slice 5: 100 cycles a period — 110 kHz off the power-on clk_sys of
    // 11 MHz — with A high for 50 of them.
    wr(slice(5, 0x10), 99);
    wr(slice(5, 0x0c), 50);
    wr(slice(5, 0x00), 1);
    let (mut a_high, mut free_high) = (0, 0);
    for _ in 0..100 {
        // 4103 cycles: each look is three cycles further into the period.
        b.machine
            .run_for(GlobalTime::from_nanos(373_000))
            .expect("it runs");
        let pins = rd(SIO_GPIO_IN);
        a_high += pins >> 10 & 1;
        free_high += pins >> 14 & 1;
    }
    // 410 300 cycles of a hundred each.
    let counted = rd(slice(6, 0x08));
    assert!(
        (4102..=4104).contains(&counted),
        "slice 6 counted {counted}"
    );
    // The jumpered pin follows its source.
    let pins = rd(SIO_GPIO_IN);
    assert_eq!(pins >> 10 & 1, pins >> 13 & 1);
    // Both outputs are waveforms to whoever reads them, at their duties.
    assert!((47..=53).contains(&a_high), "A was high {a_high}/100");
    assert!(
        (14..=28).contains(&free_high),
        "GP14 was high {free_high}/100"
    );
    // Muxed away, GP10 falls to its pull-down and the count stops.
    wr(IO_BANK0 + 8 * 10 + 4, 0x1f);
    b.machine
        .run_for(GlobalTime::from_nanos(1_000_000))
        .expect("it runs");
    assert_eq!(rd(slice(6, 0x08)), counted);
    assert_eq!(rd(SIO_GPIO_IN) >> 10 & 1, 0);
}

#[test]
fn pico_sdk_reaches_the_outside_only_through_muxed_pins() {
    let Some(dir) = corpus() else { return };
    let firmware =
        std::fs::read(dir.join("build-sdk-riscv/pinmux.bin")).expect("the built fixture");
    let rom =
        std::fs::read(dir.join("bootrom-a2/bootrom-combined.bin")).expect("the boot ROM image");
    let mut b = board(rom, firmware);

    let mut out = String::new();
    let (mut fed, mut held, mut released) = (false, false, false);
    for _ in 0..4000 {
        out.push_str(&b.step());
        if !fed && out.contains("rx off\r\n") {
            // Sent while UART0's RX is on no pin: it waits at the far end.
            b.console.feed(b"k");
            fed = true;
        }
        if !held && out.contains("break?\r\n") {
            // Something outside pulls the RX pin to ground.
            b.pins.set_external(1, Some(false));
            held = true;
        }
        if held && !released && out.contains("break ") {
            b.pins.set_external(1, None);
            released = true;
        }
        if out.contains("done\r\n") {
            break;
        }
    }
    let lines: Vec<&str> = out.lines().collect();
    let has = |line: &str| {
        assert!(
            lines.contains(&line),
            "missing {line:?}\nconsole: {out}\n{}",
            b.whereabouts()
        );
    };
    has("done");

    // (a) UART0: silent with TX on no pin or its pad's output overridden
    // off, back through UART_AUX on GP2 and through GP0 again.
    has("uart shown 1");
    has("uart aux");
    has("uart shown 2");
    assert!(!out.contains("HIDDEN"), "an unmuxed UART spoke: {out}");
    // -2 is PICO_ERROR_TIMEOUT; 107 is the 'k' that waited for the pin.
    has("rx off got -2");
    has("rx on got 107");
    // One zero character with BE and FE, from the RX pin held low.
    has("break yes dr 500");

    // (b) PWM5 at 10 kHz: A (GP10) high a quarter of the time, B (GP11)
    // three quarters.
    has("pwm stopped 1 1");
    let sio = lines
        .iter()
        .find(|l| l.starts_with("pwm sio a "))
        .expect("the SIO line");
    let words: Vec<&str> = sio.split_whitespace().collect();
    let (a, free): (i64, i64) = (words[3].parse().unwrap(), words[5].parse().unwrap());
    assert!((440..=560).contains(&a), "SIO saw A high {a}/2000: {sio}");
    assert!(
        (1440..=1560).contains(&free),
        "SIO saw B high {free}/2000: {sio}"
    );
    // The B input of slice 6 over the jumper: 10 ms of a 25 % duty at a
    // divisor of 100, and a hundred edges each way.
    within(&lines, "pwm duty ", 3700, 3800);
    within(&lines, "pwm rising ", 99, 101);
    within(&lines, "pwm falling ", 99, 101);
    // The same edges as GPIO interrupts, on the jumpered pin and on one
    // nothing else was watching.
    within(&lines, "pwm irq rise ", 99, 101);
    within(&lines, "pwm irq fall free ", 99, 101);
    // A PIO program sampling each pin directly, a sample a microsecond.
    // 1024 samples are ten periods and 24 us of an eleventh, which may all
    // be high.
    within(&lines, "pwm pio a ", 250, 275);
    within(&lines, "pwm pio b ", 750, 775);
    has("pwm unmuxed rising 0");

    // (c) UART1's TX, bit for bit, into pico-examples' PIO receiver.
    has("uart1 idle 1");
    has("pio rx: PIO hears UART1");
    has("pio burst 8: burst-8!");
    // Start, eight data, parity, two stops at 57600 baud: 208 us.
    within(&lines, "uart1 8e2 frame ", 200, 225);
    has("pio unmuxed 0");
    // What left through GP8 also reached the port at the far end; the 'x'
    // sent with the pin muxed away did not.
    let far = String::from_utf8_lossy(&b.uart1.drain()).into_owned();
    assert_eq!(far, "PIO hears UART1burst-8!\u{55}");

    // (d) I2C0 and SPI0.
    // -2 is PICO_ERROR_TIMEOUT — the controller waiting for a clock line
    // that never rises — and -1 an address nobody acknowledged.
    has("i2c unmuxed -2");
    has("i2c idle 1 1");
    has("i2c muxed 1");
    has("i2c absent -1");
    has("i2c scl away -2");
    has("i2c back 1");
    has("i2c1 idle 0 0");
    has("i2c1 floating -2");
    has("i2c1 pulled up -1");
    has("spi unmuxed 00 00 00");
    has("spi idle sck 0");
    has("spi muxed ef 40 14");
    has("spi sck away 00 00 00");
    has("spi rx away 00 00 00");
    assert!(
        !lines.contains(&"spi tx away ef 40 14"),
        "the flash decoded a command it was never sent"
    );
    has("spi back ef 40 14");
    has("spi idle sck 1");
}
