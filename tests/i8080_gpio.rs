//! An ST7789V on an 8080 bus bit-banged through two STM32 GPIO ports.
//!
//! `machines/tests/st7789-gpio.machine` puts `st.gpio` between the register
//! writes and the panel: eight data lines on `GPIOC`, the strobes on `GPIOB`,
//! the data nets resolving both ways. The test makes the accesses a driver
//! makes — `ODR` for the data, `BSRR` for the strobes, `MODER` to turn the bus
//! round, `IDR` to sample it — and checks the two things that prove the front
//! end: `RDDID` reads back the part's identity, and a windowed `RAMWR`
//! reaches the picture.
//!
//! Sources: the Sitronix **ST7789V** datasheet v1.0 (8080-I MCU interface,
//! `RDDID`, `RAMWR`) and ST **RM0033** §6 (the F205's GPIO registers). No
//! emulator source of any licence was consulted.

#![cfg(all(feature = "std", feature = "dev-st77xx", feature = "dev-stm32"))]

use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::host::display::panel::{PanelScanout, capture};
use rsemu::host::display::{PixelFormat, Scanout, Surface};
use rsemu::machine::{Machine, catalog};

const BOARD: &str = include_str!("../machines/tests/st7789-gpio.machine");

/// `GPIOB` and `GPIOC` on the F205's AHB1 (RM0033 Table 1).
const GPIOB: u64 = 0x4002_0400;
const GPIOC: u64 = 0x4002_0800;

/// The register offsets (RM0033 §6.4).
const MODER: u64 = 0x00;
const IDR: u64 = 0x10;
const ODR: u64 = 0x14;
const BSRR: u64 = 0x18;

/// The board's control pins on `GPIOB`.
const CSX: u32 = 5;
const DCX: u32 = 6;
const WRX: u32 = 7;
const RDX: u32 = 8;
const RES: u32 = 9;

const WIDTH: u32 = 240;
const HEIGHT: u32 = 240;

/// The square the test paints.
const SQUARE: u16 = 16;

fn board() -> (Machine, PanelScanout) {
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    capture::install(&mut options).expect("the interception installs");
    let registry = catalog::registry().expect("a registry");
    let machine =
        rsemu::machine::build("st7789-gpio", BOARD, &registry, &options).expect("it realizes");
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

/// `BSRR`: set `set`, reset `reset`.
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

/// What `MODER` holds with `pins` as general-purpose outputs.
fn outputs(pins: impl IntoIterator<Item = u32>) -> u64 {
    pins.into_iter().map(|n| 1u64 << (2 * n)).sum()
}

/// Bring the ports up the way a driver does: the control lines idle high
/// *before* they become outputs, then the data lines as outputs, then select.
fn init(m: &Machine) {
    poke(
        m,
        GPIOB + ODR,
        (1 << CSX) | (1 << DCX) | (1 << WRX) | (1 << RDX) | (1 << RES),
    );
    poke(m, GPIOB + MODER, outputs([CSX, DCX, WRX, RDX, RES]));
    poke(m, GPIOC + ODR, 0);
    poke(m, GPIOC + MODER, outputs(0..8));
    bsrr(m, &[], &[CSX]);
}

/// One write strobe: data first, `D/CX`, then a `WRX` pulse.
fn write(m: &Machine, dcx: bool, byte: u8) {
    poke(m, GPIOC + ODR, u64::from(byte));
    if dcx {
        bsrr(m, &[DCX], &[WRX]);
    } else {
        bsrr(m, &[], &[DCX, WRX]);
    }
    bsrr(m, &[WRX], &[]);
}

fn command(m: &Machine, byte: u8, args: &[u8]) {
    write(m, false, byte);
    for a in args {
        write(m, true, *a);
    }
}

/// One read strobe with `D/CX` high: turn the bus round, pull `RDX` low,
/// sample `IDR`, release, turn it back.
fn read(m: &Machine) -> u8 {
    poke(m, GPIOC + MODER, 0);
    bsrr(m, &[DCX], &[RDX]);
    let value = (peek(m, GPIOC + IDR) & 0xff) as u8;
    bsrr(m, &[RDX], &[]);
    poke(m, GPIOC + MODER, outputs(0..8));
    value
}

fn frame(picture: &PanelScanout) -> Surface {
    let mut surface = Surface::new(PixelFormat::RGB888, WIDTH, HEIGHT);
    picture.capture(&mut surface);
    surface
}

/// Wake the panel and paint a `SQUARE`×`SQUARE` block of red, top left.
fn paint(m: &Machine) {
    command(m, 0x11, &[]); // SLPOUT
    command(m, 0x3a, &[0x55]); // COLMOD 5-6-5
    command(m, 0x36, &[0x00]); // MADCTL
    command(m, 0x29, &[]); // DISPON
    command(m, 0x2a, &[0, 0, 0, (SQUARE - 1) as u8]);
    command(m, 0x2b, &[0, 0, 0, (SQUARE - 1) as u8]);
    write(m, false, 0x2c); // RAMWR
    for _ in 0..u32::from(SQUARE) * u32::from(SQUARE) {
        write(m, true, 0xf8);
        write(m, true, 0x00);
    }
}

#[test]
fn rddid_reads_back_through_the_gpio_ports() {
    let (m, _picture) = board();
    init(&m);
    write(&m, false, 0x04); // RDDID
    let id: Vec<u8> = (0..4).map(|_| read(&m)).collect();
    // A dummy read, then ID1..ID3 (ST7789V §9.1.3).
    assert_eq!(id, [0x00, 0x85, 0x85, 0x52]);
    // Released after the strobe: the pull-ups hold the bus high.
    poke(&m, GPIOC + MODER, 0);
    assert_eq!(peek(&m, GPIOC + IDR) & 0xff, 0xff);
}

#[test]
fn nothing_reaches_the_panel_while_csx_is_high() {
    let (m, picture) = board();
    init(&m);
    bsrr(&m, &[CSX], &[]);
    let before = picture.frame_counter();
    let blank = frame(&picture).hash();
    paint(&m);
    assert_eq!(
        picture.frame_counter(),
        before,
        "a deselected panel saw a pixel"
    );
    assert_eq!(frame(&picture).hash(), blank);
}

#[test]
fn pixel_writes_through_the_gpio_ports_reach_the_picture() {
    let (m, picture) = board();
    init(&m);
    paint(&m);
    let surface = frame(&picture);
    let px = |x: u32, y: u32| {
        let at = ((y * WIDTH + x) * 3) as usize;
        [
            surface.pixels()[at],
            surface.pixels()[at + 1],
            surface.pixels()[at + 2],
        ]
    };
    // 1Fh of red is 3Eh in frame memory under `RAMCTRL.EPF = 11`, the reset
    // (ST7789VW §9.2.1), and 3Eh widens to FBh.
    assert_eq!(px(0, 0), [0xfb, 0, 0]);
    assert_eq!(
        px(u32::from(SQUARE) - 1, u32::from(SQUARE) - 1),
        [0xfb, 0, 0]
    );
    assert_eq!(px(u32::from(SQUARE), 0), [0, 0, 0]);
    // The whole picture, pinned: the square and nothing else.
    assert_eq!(surface.hash(), 0x42a8_dbb4_b50a_0425);
}

#[test]
fn a_snapshot_taken_mid_read_resumes_with_the_bus_still_driven() {
    let (m, _picture) = board();
    init(&m);
    write(&m, false, 0x04); // RDDID
    assert_eq!(read(&m), 0x00, "the dummy read");
    // Stop half-way through the first ID byte's strobe.
    poke(&m, GPIOC + MODER, 0);
    bsrr(&m, &[DCX], &[RDX]);
    let bytes = m.save().expect("the machine snapshots");
    let (mut other, _) = board();
    other.load(&bytes).expect("it restores");
    assert_eq!(other.state_hash().unwrap(), m.state_hash().unwrap());
    assert_eq!(
        peek(&other, GPIOC + IDR) & 0xff,
        0x85,
        "ID1 still on the bus"
    );
    bsrr(&other, &[RDX], &[]);
    poke(&other, GPIOC + MODER, outputs(0..8));
    assert_eq!([read(&other), read(&other)], [0x85, 0x52]);
}
