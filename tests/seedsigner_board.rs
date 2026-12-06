//! The `seedsigner` board: `raspi0` with the Waveshare 1.3″ LCD HAT.
//!
//! The test plays the guest's part from outside, through the SoC's own
//! registers on the memory bus, as SeedSigner's Python does through
//! `/dev/spidev0.0` and `/dev/gpiomem`: GPIO 25 and 27 made outputs for the
//! panel's D/CX and reset, an ST7789 command stream through SPI0, and the
//! joystick and keys read back through `GPLEV0` while the host holds them.
//! Every offset is from Broadcom's *BCM2835 ARM Peripherals* (GPIO ch. 6,
//! SPI0 ch. 10) and every command from Sitronix's ST7789VW datasheet (§9).

#![cfg(all(feature = "machine-seedsigner", feature = "std"))]

use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::host::display::Scanout;
use rsemu::host::display::Surface;
use rsemu::host::display::panel::{PanelScanout, capture};
use rsemu::machine::{Machine, catalog};

const GPIO: u64 = 0x2020_0000;
const GPFSEL2: u64 = GPIO + 0x08;
const GPSET0: u64 = GPIO + 0x1c;
const GPCLR0: u64 = GPIO + 0x28;
const GPLEV0: u64 = GPIO + 0x34;
const GPEDS0: u64 = GPIO + 0x40;
const GPFEN0: u64 = GPIO + 0x58;
const SPI0_CS: u64 = 0x2020_4000;
const SPI0_FIFO: u64 = 0x2020_4004;

/// `CS.TA`, `CS.DONE`, `CS.RXD`, and both `CLEAR` bits.
const TA: u32 = 1 << 7;
const DONE: u32 = 1 << 16;
const RXD: u32 = 1 << 17;
const CLEAR: u32 = 3 << 4;

/// The buttons, by layout name, and the BCM GPIO each one is on.
const BUTTONS: [(&str, u32); 8] = [
    ("up", 6),
    ("down", 19),
    ("left", 5),
    ("right", 26),
    ("press", 13),
    ("key1", 21),
    ("key2", 20),
    ("key3", 16),
];

struct Board {
    machine: Machine,
    screen: PanelScanout,
    hosts: std::sync::Arc<rsemu::core::hosts::HostObjects>,
}

/// The catalog's `seedsigner`, with `B .` as its kernel: the core parks and
/// the test drives the peripherals.
fn board() -> Board {
    let entry = catalog::machine("seedsigner").expect("this build ships seedsigner");
    let mut options = catalog::build_options()
        .expect("the catalog agrees with itself")
        .with_media("kernel", &[0xfe, 0xff, 0xff, 0xea][..]);
    capture::install(&mut options).expect("the panel capture");
    let registry = catalog::registry().expect("a registry");
    let machine = match rsemu::machine::build(entry.name, entry.source, &registry, &options) {
        Ok(m) => m,
        Err(e) => panic!("seedsigner does not build: {e}"),
    };
    Board {
        screen: capture::take(&options.realize.hosts).expect("the HAT's panel"),
        hosts: options.realize.hosts.clone(),
        machine,
    }
}

fn read(m: &Machine, addr: u64) -> u32 {
    m.space("mem")
        .expect("the memory space")
        .read(addr, Width::U32, MemAttrs::DEFAULT)
        .expect("a mapped word") as u32
}

fn write(m: &Machine, addr: u64, value: u32) {
    m.space("mem")
        .expect("the memory space")
        .write(addr, Width::U32, u64::from(value), MemAttrs::DEFAULT)
        .expect("a mapped word");
}

/// One byte through SPI0 with chip select 0 asserted, its echo drained so the
/// receive FIFO never stops the shifter (§10.6.4).
fn spi_byte(m: &Machine, byte: u8) {
    write(m, SPI0_FIFO, u32::from(byte));
    assert_ne!(
        read(m, SPI0_CS) & DONE,
        0,
        "a transfer takes no virtual time"
    );
    while read(m, SPI0_CS) & RXD != 0 {
        read(m, SPI0_FIFO);
    }
}

/// An ST7789 command: its byte with D/CX (GPIO 25) low, its parameters high.
fn command(m: &Machine, cmd: u8, params: &[u8]) {
    write(m, GPCLR0, 1 << 25);
    spi_byte(m, cmd);
    write(m, GPSET0, 1 << 25);
    for p in params {
        spi_byte(m, *p);
    }
}

#[test]
fn the_board_is_raspi0_plus_the_hat() {
    let b = board();
    assert_eq!(b.machine.name(), "seedsigner");
    let names: Vec<&str> = b.machine.devices().iter().map(|d| d.path()).collect();
    for want in ["cpu", "gpio", "spi0", "mbox", "lcd", "buttons"] {
        assert!(names.contains(&want), "{want} in {names:?}");
    }
    let info = b.screen.info();
    assert_eq!((info.width, info.height), (240, 240), "the 1.3-inch glass");
}

#[test]
fn spi0_and_two_gpios_draw_on_the_hat_panel() {
    let b = board();
    let m = &b.machine;
    // GPIO 25 (D/CX) and 27 (RESX, unwired on this model) as outputs.
    write(m, GPFSEL2, (1 << 15) | (1 << 21));
    write(m, GPSET0, 1 << 27);
    // SPI0: clear both FIFOs, chip select 0, mode 0, transfer active.
    write(m, SPI0_CS, CLEAR | TA);

    command(m, 0x11, &[]); // SLPOUT
    command(m, 0x3a, &[0x55]); // COLMOD: 16 bits a pixel
    command(m, 0x21, &[]); // INVON, as an IPS module's init sends
    command(m, 0x2a, &[0, 10, 0, 19]); // CASET 10..=19
    command(m, 0x2b, &[0, 20, 0, 29]); // RASET 20..=29
    command(m, 0x2c, &[]); // RAMWR
    for _ in 0..100 {
        spi_byte(m, 0xf8); // pure red, RGB565 big-endian
        spi_byte(m, 0x00);
    }
    command(m, 0x29, &[]); // DISPON
    write(m, SPI0_CS, 0);

    let mut s = Surface::for_scanout(&b.screen);
    b.screen.capture(&mut s);
    // The glass is fitted a quarter turn anticlockwise, so glass (x, y) is
    // seen at (y, 239 - x). Full red; the exact top value is the panel's
    // 5-to-8-bit expansion.
    let seen = |x: u32, y: u32| s.get(y, 239 - x);
    assert!(
        matches!(seen(15, 25), Some([r, 0, 0]) if r >= 0xf8),
        "inside the window: {:?}",
        seen(15, 25)
    );
    assert_eq!(seen(9, 25), Some([0, 0, 0]), "left of it");
    assert_eq!(seen(15, 30), Some([0, 0, 0]), "below it");
}

#[test]
fn the_joystick_and_keys_pull_their_gpios_low() {
    let b = board();
    let m = &b.machine;
    let keys = rsemu::dev::keypad::keys::get(&b.hosts, "keypad")
        .expect("a keypad port")
        .expect("the HAT opened it");
    let mask: u32 = BUTTONS.iter().map(|(_, pin)| 1 << pin).sum();
    assert_eq!(read(m, GPLEV0) & mask, mask, "every button idles high");
    for (name, pin) in BUTTONS {
        assert!(keys.press(name, true), "{name}");
        assert_eq!(read(m, GPLEV0) & mask, mask & !(1 << pin), "{name} held");
        assert!(keys.press(name, false));
        assert_eq!(read(m, GPLEV0) & mask, mask, "{name} released");
    }
    // A falling edge is an event, as SeedSigner's GPIO edge callbacks want.
    write(m, GPFEN0, 1 << 13);
    keys.press("press", true);
    assert_ne!(read(m, GPEDS0) & (1 << 13), 0, "PRESS's falling edge");
}

/// The SeedSigner OS card on the board it is made for: Linux boots, the
/// SeedSigner application starts and draws on the HAT's panel through
/// `spidev`. Behind `RSEMU_RASPI0_IMAGE` (`scripts/fetch-testdata.sh
/// seedsigner`); `RSEMU_SEEDSIGNER_SECONDS` bounds the virtual time (default
/// 120) and `RSEMU_SEEDSIGNER_PNG` writes the panel out when it is drawn.
#[test]
fn seedsigner_os_draws_on_the_hat() {
    use rsemu::core::clock::GlobalTime;
    use rsemu::dev::medium;
    let Ok(path) = std::env::var("RSEMU_RASPI0_IMAGE") else {
        eprintln!("skipped: set RSEMU_RASPI0_IMAGE to a SeedSigner OS pi0 image");
        return;
    };
    let image = std::fs::read(&path).unwrap_or_else(|e| panic!("{path}: {e}"));
    let seconds: u64 = std::env::var("RSEMU_SEEDSIGNER_SECONDS")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(120);
    let entry = catalog::machine("seedsigner").expect("this build ships seedsigner");
    // An empty `kernel` slot: the card's own zImage boots.
    let mut options = catalog::build_options()
        .expect("the catalog agrees with itself")
        .with_media("kernel", Vec::<u8>::new());
    medium::install(&options.realize.hosts, "sd", medium::from_bytes(&image))
        .expect("the drive slot");
    capture::install(&mut options).expect("the panel capture");
    let registry = catalog::registry().expect("a registry");
    let mut machine = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("seedsigner does not build: {e}"));
    let screen = capture::take(&options.realize.hosts).expect("the HAT's panel");
    let mut lit = 0usize;
    let mut first_lit: Option<u64> = None;
    let settle: u64 = std::env::var("RSEMU_SEEDSIGNER_SETTLE")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(5);
    let mut s = Surface::for_scanout(&screen);
    for second in 0..seconds {
        machine
            .run_for(GlobalTime::from_nanos(1_000_000_000))
            .expect("it runs");
        if screen.frame_counter() == 0 {
            continue;
        }
        screen.capture(&mut s);
        lit = (0..240)
            .flat_map(|y| (0..240).map(move |x| (x, y)))
            .filter(|(x, y)| s.get(*x, *y).is_some_and(|p| p != [0, 0, 0]))
            .count();
        eprintln!(
            "[{:>3} s] panel generation {}, {lit} lit pixels",
            second + 1,
            screen.frame_counter()
        );
        // The splash fades in: once something is drawn, give it a few
        // seconds to settle before the picture is taken.
        if lit > 1000 {
            let since = *first_lit.get_or_insert(second);
            if second >= since + settle {
                break;
            }
        }
    }
    #[cfg(feature = "display-png")]
    if let Ok(png) = std::env::var("RSEMU_SEEDSIGNER_PNG") {
        let bytes = rsemu::host::display::png::encode(&s).expect("a PNG");
        std::fs::write(&png, bytes).expect("the PNG");
    }
    // The low 128 MiB, where the kernel's log ring is, for `strings`.
    if let Ok(path) = std::env::var("RSEMU_RASPI0_DUMP") {
        let mut ram = vec![0u8; 128 << 20];
        machine
            .space("mem")
            .expect("the memory space")
            .read_bytes(0, &mut ram, MemAttrs::DEBUG)
            .expect("SDRAM");
        std::fs::write(&path, ram).expect("the dump");
    }
    assert!(lit > 1000, "SeedSigner drew nothing on the panel");

    // And it listens: the joystick moves the menu's selection, which redraws.
    let keys = rsemu::dev::keypad::keys::get(&options.realize.hosts, "keypad")
        .expect("a keypad port")
        .expect("the HAT opened it");
    let before = s.hash();
    let tap = |machine: &mut rsemu::machine::Machine, name: &str| {
        keys.press(name, true);
        machine
            .run_for(GlobalTime::from_nanos(300_000_000))
            .expect("it runs");
        keys.press(name, false);
        machine
            .run_for(GlobalTime::from_nanos(3_000_000_000))
            .expect("it runs");
    };
    tap(&mut machine, "right");
    screen.capture(&mut s);
    assert_ne!(s.hash(), before, "the joystick moved nothing");

    // Back to Scan and into it: the scanner shows the camera's live picture,
    // here a field of pure green, through picamera, VCHIQ and MMAL.
    let scene = rsemu::dev::camera::scene::open(&options.realize.hosts, "camera")
        .expect("the camera's scene");
    let (w, h) = (64u32, 48u32);
    let green = (0..w * h).flat_map(|_| [0u8, 255, 0]).collect();
    scene.show(Some(
        rsemu::dev::camera::Image::rgb888(w, h, green).expect("a picture"),
    ));
    tap(&mut machine, "left");
    tap(&mut machine, "press");
    let mut greens = 0;
    for _ in 0..30 {
        machine
            .run_for(GlobalTime::from_nanos(1_000_000_000))
            .expect("it runs");
        screen.capture(&mut s);
        greens = (0..240)
            .flat_map(|y| (0..240).map(move |x| (x, y)))
            .filter(|(x, y)| {
                s.get(*x, *y)
                    .is_some_and(|[r, g, b]| g > 200 && r < 60 && b < 60)
            })
            .count();
        if greens > 10_000 {
            break;
        }
    }
    #[cfg(feature = "display-png")]
    if let Ok(png) = std::env::var("RSEMU_SEEDSIGNER_SCAN_PNG") {
        let bytes = rsemu::host::display::png::encode(&s).expect("a PNG");
        std::fs::write(&png, bytes).expect("the PNG");
    }
    assert!(
        greens > 10_000,
        "the scanner shows no camera picture ({greens} green pixels)"
    );
}
