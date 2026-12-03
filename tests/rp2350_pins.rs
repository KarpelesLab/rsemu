//! The RP2350's pin-facing blocks through the machine layer: `rp.sio`,
//! `rp.io-bank0`, `rp.io-qspi` and two `rp.pads`.
//!
//! The unit tests under `src/dev/rp2/` join the four by hand. What they
//! cannot show is that a machine file joins them the same way — that
//! `bank0 = io_bank0` and `io = io_bank0` resolve to one bank of pins, that a
//! `gpioN` port is both ends of a `wire`, and that the blocks answer at the
//! addresses the datasheet gives them, atomic aliases included.

#![cfg(all(feature = "dev-rp2350", feature = "cpu-arm-v8m"))]

use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::machine::{BuildOptions, Machine, catalog};

const BOARD: &str = r#"
machine "rp2350-pins" {
  osc xosc = 12000000 Hz
  space mem { width = 32 }

  object cpu0 "cpu.arm.v7m" { clock = xosc, space = mem, part = "cortex-m33" }
  object cpu1 "cpu.arm.v7m" { clock = xosc, space = mem, part = "cortex-m33" }
  object sram "ram" { size = 64K }

  object io_bank0   "rp.io-bank0" { }
  object io_qspi    "rp.io-qspi"  { }
  object pads_bank0 "rp.pads"     { bank = "bank0", io = io_bank0 }
  object pads_qspi  "rp.pads"     { bank = "qspi",  io = io_qspi }
  object sio        "rp.sio"      { processors = [cpu0, cpu1], bank0 = io_bank0, qspi = io_qspi }

  map mem 0x20000000 size 64K     = sram
  map mem 0x40028000 size 0x4000  = io_bank0
  map mem 0x40030000 size 0x4000  = io_qspi
  map mem 0x40038000 size 0x4000  = pads_bank0
  map mem 0x40040000 size 0x4000  = pads_qspi
  map mem 0xd0000000 size 0x20000 = sio

  wire io_bank0.irq0 -> cpu0.irq21
  wire io_bank0.irq1 -> cpu1.irq21
  wire io_qspi.irq0  -> cpu0.irq23
  wire io_qspi.irq1  -> cpu1.irq23
  wire sio.fifo_irq0 -> cpu0.irq25
  wire sio.fifo_irq1 -> cpu1.irq25
  wire sio.bell_irq0 -> cpu0.irq26
  wire sio.bell_irq1 -> cpu1.irq26

  # A jumper from GPIO2 to GPIO3: an ordinary one-driver wire.
  wire io_bank0.gpio2 -> io_bank0.gpio3

  # GPIO4 and GPIO5 on one piece of copper with a board pull-up: a net that
  # resolves itself, each pin both driving and sensing it.
  wire io_bank0.gpio4 -> io_bank0.gpio5 { pull = "up" }
  wire io_bank0.gpio5 -> io_bank0.gpio4
}
"#;

const IO_BANK0: u64 = 0x4002_8000;
const PADS_BANK0: u64 = 0x4003_8000;
const PADS_QSPI: u64 = 0x4004_0000;
const SIO: u64 = 0xd000_0000;
const XOR: u64 = 0x1000;
const SET: u64 = 0x2000;
const CLR: u64 = 0x3000;

const GPIO_IN: u64 = SIO + 0x04;
const GPIO_HI_IN: u64 = SIO + 0x08;
const GPIO_OUT_SET: u64 = SIO + 0x18;
const GPIO_OUT_CLR: u64 = SIO + 0x20;
const GPIO_OE_SET: u64 = SIO + 0x38;
const GPIO_OE_CLR: u64 = SIO + 0x40;

fn boot(tag: &str) -> Machine {
    let options = BuildOptions::new()
        .with_classes(catalog::classes())
        .with_bindings(catalog::bindings().expect("this build's bindings"));
    let registry = catalog::registry().expect("this build's registry");
    rsemu::machine::build(tag, BOARD, &registry, &options)
        .unwrap_or_else(|e| panic!("the board does not realize: {e}"))
}

fn rd(m: &Machine, addr: u64) -> u32 {
    m.space("mem")
        .expect("the memory space")
        .read(
            addr,
            Width::U32,
            MemAttrs::DEFAULT.with_secure(true).with_privileged(true),
        )
        .unwrap_or_else(|e| panic!("{addr:#x}: {e:?}")) as u32
}

fn wr(m: &Machine, addr: u64, value: u32) {
    m.space("mem")
        .expect("the memory space")
        .write(
            addr,
            Width::U32,
            u64::from(value),
            MemAttrs::DEFAULT.with_secure(true).with_privileged(true),
        )
        .unwrap_or_else(|e| panic!("{addr:#x}: {e:?}"));
}

/// `gpio_init(gpio)`, as pico-sdk's `hardware_gpio` compiles it.
fn gpio_init(m: &Machine, gpio: u32) {
    let pad = PADS_BANK0 + 4 + 4 * u64::from(gpio);
    wr(m, GPIO_OE_CLR, 1 << gpio);
    wr(m, GPIO_OUT_CLR, 1 << gpio);
    // hw_write_masked(pad, IE, IE | OD)
    wr(m, pad + XOR, (rd(m, pad) ^ 0x40) & 0xc0);
    wr(m, IO_BANK0 + 4 + 8 * u64::from(gpio), 5);
    wr(m, pad + CLR, 0x100);
}

#[test]
fn the_blocks_answer_at_their_addresses_with_their_reset_values() {
    let m = boot("rp2350.map");
    assert_eq!(
        rd(&m, SIO),
        0,
        "CPUID, for a bus master that is neither core"
    );
    assert_eq!(rd(&m, IO_BANK0 + 4), 0x1f, "GPIO0_CTRL: the null function");
    assert_eq!(rd(&m, PADS_BANK0 + 4), 0x116);
    assert_eq!(rd(&m, PADS_BANK0 + 0xc4), 0x05a, "SWCLK");
    assert_eq!(rd(&m, PADS_QSPI + 0x18), 0x15a, "QSPI SS");
    assert_eq!(rd(&m, GPIO_IN), 0);
    // What the boot ROM samples 21 times: QSPI CSn high, SD1 low.
    assert_eq!(rd(&m, GPIO_HI_IN) & (1 << 27 | 1 << 29), 1 << 27);
    assert_eq!(rd(&m, SIO + 0x50), 2, "FIFO_ST: RDY");
    assert_eq!(rd(&m, SIO + 0x1ffc), 0, "the rest of the SIO reads zero");
}

#[test]
fn the_boot_roms_pad_writes_land_through_the_aliases() {
    let m = boot("rp2350.rom");
    for n in 0..48 {
        wr(&m, PADS_BANK0 + SET + 4 + 4 * n, 0x100);
    }
    for n in 0..6 {
        wr(&m, PADS_QSPI + CLR + 4 + 4 * n, 0x100);
    }
    assert_eq!(rd(&m, PADS_BANK0 + 4 + 4 * 47), 0x116);
    assert_eq!(rd(&m, PADS_QSPI + 0x18), 0x05a);
    assert_eq!(
        rd(&m, GPIO_HI_IN) & (1 << 27),
        1 << 27,
        "CSn still reads high"
    );
}

#[test]
fn a_pin_driven_by_the_sio_reaches_the_pin_wired_to_it() {
    let m = boot("rp2350.jumper");
    gpio_init(&m, 2);
    gpio_init(&m, 3);
    assert_eq!(rd(&m, GPIO_IN), 0);
    wr(&m, GPIO_OE_SET, 1 << 2);
    wr(&m, GPIO_OUT_SET, 1 << 2);
    assert_eq!(rd(&m, GPIO_IN), 1 << 2 | 1 << 3);
    assert_eq!(
        rd(&m, IO_BANK0 + 8 * 3) & (1 << 17),
        1 << 17,
        "GPIO3_STATUS.INFROMPAD"
    );
    wr(&m, GPIO_OUT_CLR, 1 << 2);
    assert_eq!(rd(&m, GPIO_IN), 0);
}

#[test]
fn two_pins_on_a_pulled_up_net_read_it_and_interrupt_on_its_edge() {
    let m = boot("rp2350.net");
    gpio_init(&m, 4);
    gpio_init(&m, 5);
    // The board's pull-up beats nothing at all... and the pads' own
    // pull-downs fight it on equal terms, so turn those off first.
    for gpio in [4u64, 5] {
        let pad = PADS_BANK0 + 4 + 4 * gpio;
        wr(&m, pad + XOR, rd(&m, pad) & 0x0c);
    }
    assert_eq!(rd(&m, GPIO_IN), 1 << 4 | 1 << 5);
    // gpio_set_irq_enabled(5, GPIO_IRQ_EDGE_FALL, true) for processor 0.
    let events = 0b0100 << (4 * 5);
    wr(&m, IO_BANK0 + 0x230, events);
    wr(&m, IO_BANK0 + SET + 0x248, events);
    assert_eq!(rd(&m, IO_BANK0 + 0x278), 0, "PROC0_INTS0");
    // GPIO4 pulls the net low; GPIO5 sees the edge.
    wr(&m, GPIO_OE_SET, 1 << 4);
    assert_eq!(rd(&m, GPIO_IN), 0);
    assert_eq!(rd(&m, IO_BANK0 + 0x278), events);
    assert_eq!(rd(&m, IO_BANK0 + 0x200), 1 << 5, "IRQSUMMARY_PROC0_SECURE0");
    wr(&m, IO_BANK0 + 0x230, events);
    assert_eq!(rd(&m, IO_BANK0 + 0x278), 0);
    wr(&m, GPIO_OE_CLR, 1 << 4);
    assert_eq!(rd(&m, GPIO_IN), 1 << 4 | 1 << 5);
}
