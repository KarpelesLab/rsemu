//! A 256×64 SSD1322 OLED on an 8080 bus bit-banged through two STM32 GPIO
//! ports — the KeepKey's arrangement, on `machines/tests/ssd1322-gpio.machine`.
//!
//! The test makes a driver's accesses: `ODR` for the data, `BSRR` for the
//! strobes, `MODER` to turn the bus round, `IDR` to sample it. It brings the
//! panel up, fills the glass with a sixteen-level gradient, pins the picture's
//! hash, reads GDDRAM back over the same pins (`5Dh`, a dummy read first), and
//! takes a machine snapshot that restores to the same picture and state.
//!
//! Sources: Solomon **SSD1322** Rev 1.2 (§8.1.2 and Table 8-3 for the 8080
//! bus, Table 9-1 for the commands, Figure 10-5 for the nibble order, Figure
//! 8-4 for the dummy read) and ST **RM0033** §6 (the F205's GPIO). No
//! emulator source of any licence was consulted.

#![cfg(all(feature = "std", feature = "dev-ssd1322", feature = "dev-stm32"))]

use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::host::display::panel::{PanelScanout, capture};
use rsemu::host::display::{PixelFormat, Scanout, Surface};
use rsemu::machine::{Machine, catalog};

const BOARD: &str = include_str!("../machines/tests/ssd1322-gpio.machine");

/// `GPIOB` and `GPIOC` on the F205's AHB1 (RM0033 Table 1).
const GPIOB: u64 = 0x4002_0400;
const GPIOC: u64 = 0x4002_0800;

/// The register offsets (RM0033 §6.4).
const MODER: u64 = 0x00;
const IDR: u64 = 0x10;
const ODR: u64 = 0x14;
const BSRR: u64 = 0x18;

/// The board's control pins on `GPIOB`.
const CS: u32 = 5;
const DC: u32 = 6;
const WR: u32 = 7;
const RD: u32 = 8;
const RES: u32 = 9;

const WIDTH: u32 = 256;
const HEIGHT: u32 = 64;

fn board() -> (Machine, PanelScanout) {
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    capture::install(&mut options).expect("the interception installs");
    let registry = catalog::registry().expect("a registry");
    let machine =
        rsemu::machine::build("ssd1322-gpio", BOARD, &registry, &options).expect("it realizes");
    let picture = capture::take(&options.realize.hosts).expect("the board has a panel");
    (machine, picture)
}

fn poke(m: &Machine, at: u64, value: u64) {
    m.space("mem")
        .expect("the board has one space")
        .write(at, Width::U32, value, MemAttrs::DEFAULT)
        .expect("inside the map");
}

fn peek(m: &Machine, at: u64) -> u64 {
    m.space("mem")
        .expect("the board has one space")
        .read(at, Width::U32, MemAttrs::DEFAULT)
        .expect("inside the map")
}

fn bsrr(m: &Machine, set: &[u32], reset: &[u32]) {
    let mut word = 0u64;
    for pin in set {
        word |= 1 << pin;
    }
    for pin in reset {
        word |= 1 << (pin + 16);
    }
    poke(m, GPIOB + BSRR, word);
}

fn outputs(pins: impl IntoIterator<Item = u32>) -> u64 {
    pins.into_iter().map(|n| 1u64 << (2 * n)).sum()
}

/// The ports up, the panel reset by a RES# pulse, and selected.
fn init_ports(m: &Machine) {
    poke(
        m,
        GPIOB + ODR,
        (1 << CS) | (1 << DC) | (1 << WR) | (1 << RD) | (1 << RES),
    );
    poke(m, GPIOB + MODER, outputs([CS, DC, WR, RD, RES]));
    poke(m, GPIOC + ODR, 0);
    poke(m, GPIOC + MODER, outputs(0..8));
    bsrr(m, &[], &[RES]);
    bsrr(m, &[RES], &[]);
    bsrr(m, &[], &[CS]);
}

/// One write strobe: data, D/C#, then a WR# pulse (Table 8-3).
fn write(m: &Machine, dc: bool, byte: u8) {
    poke(m, GPIOC + ODR, u64::from(byte));
    if dc {
        bsrr(m, &[DC], &[WR]);
    } else {
        bsrr(m, &[], &[DC, WR]);
    }
    bsrr(m, &[WR], &[]);
}

/// A command, its parameters with D/C# high (Table 9-1).
fn command(m: &Machine, byte: u8, args: &[u8]) {
    write(m, false, byte);
    for a in args {
        write(m, true, *a);
    }
}

/// One data read: the bus turned round, RD# low, `IDR` sampled.
fn read(m: &Machine) -> u8 {
    poke(m, GPIOC + MODER, 0);
    bsrr(m, &[DC], &[RD]);
    let value = (peek(m, GPIOC + IDR) & 0xff) as u8;
    bsrr(m, &[RD], &[]);
    poke(m, GPIOC + MODER, outputs(0..8));
    value
}

/// A bring-up for a left-to-right 256×64 module.
fn bring_up(m: &Machine) {
    command(m, 0xfd, &[0x12]); // unlock
    command(m, 0xae, &[]); // display off
    command(m, 0xb3, &[0x91]); // clock
    command(m, 0xca, &[0x3f]); // 64 MUX
    command(m, 0xa2, &[0x00]); // offset
    command(m, 0xa1, &[0x00]); // start line
    command(m, 0xa0, &[0x14, 0x11]); // nibble re-map, COM remap, dual COM
    command(m, 0xab, &[0x01]); // internal VDD
    command(m, 0xc1, &[0xff]); // contrast
    command(m, 0xc7, &[0x0f]); // master current
    command(m, 0xb9, &[]); // linear greyscale
    command(m, 0xa6, &[]); // normal
    command(m, 0xaf, &[]); // display on
}

/// Every row the same sixteen-level ramp, each level sixteen pixels wide.
fn fill(m: &Machine) {
    command(m, 0x15, &[0x1c, 0x5b]);
    command(m, 0x75, &[0x00, 0x3f]);
    write(m, false, 0x5c);
    for _row in 0..HEIGHT {
        for x in (0..WIDTH).step_by(2) {
            let a = (x / 16) as u8;
            let b = ((x + 1) / 16) as u8;
            write(m, true, (a << 4) | b);
        }
    }
}

fn frame(picture: &PanelScanout) -> Surface {
    let mut surface = Surface::new(PixelFormat::RGB888, WIDTH, HEIGHT);
    picture.capture(&mut surface);
    surface
}

fn level_at(surface: &Surface, x: u32, y: u32) -> u8 {
    surface.pixels()[((y * WIDTH + x) * 3) as usize]
}

#[test]
fn a_gradient_fill_through_the_gpio_ports_reaches_the_picture() {
    let (m, picture) = board();
    init_ports(&m);
    bring_up(&m);
    fill(&m);
    let surface = frame(&picture);
    assert_eq!(level_at(&surface, 0, 0), 0);
    assert_eq!(level_at(&surface, 255, 63), 255);
    // COM remap with 64 MUX on the default glass (COM0's row at the bottom,
    // Figure 10-7) puts RAM row 0 at the top; the ramp is the same on every
    // row, so it reads left to right whichever way up.
    assert!((0..WIDTH - 1).all(|x| level_at(&surface, x, 31) <= level_at(&surface, x + 1, 31)));
    // The same value the unit test pins over `read_frame`: one picture.
    assert_eq!(surface.hash(), 0xd665_2c1a_90a1_0b25);
}

#[test]
fn gddram_reads_back_over_the_gpio_ports() {
    let (m, _picture) = board();
    init_ports(&m);
    bring_up(&m);
    fill(&m);
    command(&m, 0x15, &[0x1c + 8, 0x1c + 8]); // SEG32..35 of the glass: level 2
    command(&m, 0x75, &[0x07, 0x07]);
    write(&m, false, 0x5d);
    // Figure 8-4: the dummy, then the column's two bytes, then the next row's.
    let got: Vec<u8> = (0..5).map(|_| read(&m)).collect();
    assert_eq!(got[1..], [0x22, 0x22, 0x22, 0x22]);
    // Released after each strobe: the pull-ups hold the bus high.
    poke(&m, GPIOC + MODER, 0);
    assert_eq!(peek(&m, GPIOC + IDR) & 0xff, 0xff);
}

#[test]
fn a_snapshot_restores_the_picture_and_the_state() {
    let (m, picture) = board();
    init_ports(&m);
    bring_up(&m);
    fill(&m);
    // Leave a command half-sent: the column address's first parameter.
    write(&m, false, 0x15);
    write(&m, true, 0x1c);
    let bytes = m.save().expect("the machine snapshots");
    let painted = frame(&picture).hash();

    let (mut other, restored) = board();
    assert_ne!(frame(&restored).hash(), painted, "a fresh board is blank");
    other.load(&bytes).expect("it restores");
    assert_eq!(frame(&restored).hash(), painted);
    assert_eq!(other.state_hash().unwrap(), m.state_hash().unwrap());

    // The half-sent command finishes the same way on both.
    for b in [&m, &other] {
        write(b, true, 0x1c);
        command(b, 0x75, &[0, 0]);
        write(b, false, 0x5c);
        write(b, true, 0xff);
        write(b, true, 0xff);
    }
    assert_eq!(other.state_hash().unwrap(), m.state_hash().unwrap());
}
