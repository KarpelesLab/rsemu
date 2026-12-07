//! A Ledger Nano S built from the catalog's `stm32f042-chip` and
//! `st31h320-chip` templates, running the vendor images.
//!
//! The images are Ledger's and ST's and never enter this repository. Point
//! `RSEMU_NANOS_FW` at a directory holding them, named as dumped:
//! `mcu-1.0.bin` (the F042's flash), `0x00100000.bin` (the ST31's user
//! flash) and, optionally, `0x00000000.bin` (the ST31's readable boot ROM)
//! and `0x00800000.bin` (its system area). Without it the test passes and
//! says it skipped.
//!
//! The board is the Nano S as traced: USART1 to the SE's IO in Smartcard
//! mode, PA10 to its RST, the 128×32 OLED bit-banged from GPIOA (PA5 clock,
//! PA7 data, PA0 D/C, PA1 CS, PA2 RES) and the two buttons on PB7 and PA15.

#![cfg(all(
    feature = "std",
    feature = "machine-stm32f042",
    feature = "machine-st31h320",
    feature = "dev-ssd1306",
    feature = "dev-keypad-matrix"
))]

use std::path::PathBuf;

use rsemu::core::clock::GlobalTime;
use rsemu::host::display::{Scanout, Surface};
use rsemu::machine::catalog;

const NANOS: &str = r#"
include "stm32f042-chip.machine"
include "st31h320-chip.machine"

machine "nanos" {
  instance mcu = stm32f042(firmware = "mcu-flash", usart1-link = "iso7816")
  instance se  = st31h320(link = "iso7816", side = "b", ext-hz = 12000000)

  wire mcu.gpioa.p10 -> se.sec.rst-pin { pull = "down" }

  object oled "solomon.ssd1306" { variant = "ssd1306", interface = "spi4", width = 128, height = 32, mount = "rotated" }
  wire mcu.gpioa.p5 -> oled.sck  { pull = "down" }
  wire mcu.gpioa.p7 -> oled.mosi { pull = "down" }
  wire mcu.gpioa.p0 -> oled.dc
  wire mcu.gpioa.p1 -> oled.cs  { pull = "up" }
  wire mcu.gpioa.p2 -> oled.res { pull = "up" }

  object buttons "keypad.matrix" { rows = 1, cols = 2, layout = "left,right" }
  wire gnd -> buttons.row0
  wire buttons.col0 -> mcu.gpiob.in7  { pull = "up" }
  wire buttons.col1 -> mcu.gpioa.in15 { pull = "up" }
}
"#;

/// Both firmwares together: the MCU releases the SE, the session starts,
/// and BOLOS's first screen reaches the OLED within two virtual seconds.
#[test]
fn the_vendor_images_boot_to_the_first_screen() {
    let Some(dir) = std::env::var_os("RSEMU_NANOS_FW").map(PathBuf::from) else {
        eprintln!("skipped: RSEMU_NANOS_FW is not set");
        return;
    };
    let read = |name: &str| std::fs::read(dir.join(name)).ok();
    let (Some(mcu), Some(flash)) = (read("mcu-1.0.bin"), read("0x00100000.bin")) else {
        eprintln!(
            "skipped: no mcu-1.0.bin and 0x00100000.bin in {}",
            dir.display()
        );
        return;
    };
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    rsemu::host::display::panel::capture::install(&mut options).expect("panel capture");
    options.realize.media.insert("mcu-flash", mcu);
    options.realize.media.insert("st31-flash", flash);
    options
        .realize
        .media
        .insert("st31-rom", read("0x00000000.bin").unwrap_or_default());
    options
        .realize
        .media
        .insert("st31-sys", read("0x00800000.bin").unwrap_or_default());
    let registry = catalog::registry().expect("a registry");
    let mut m = rsemu::machine::build("nanos.machine", NANOS, &registry, &options)
        .unwrap_or_else(|e| panic!("the Nano S does not realize: {e}"));
    m.run_for(GlobalTime::from_nanos(2_000_000_000))
        .expect("runs 2 s");

    let scanout =
        rsemu::host::display::panel::capture::take(&options.realize.hosts).expect("a panel");
    let mut surface = Surface::for_scanout(&scanout);
    scanout.capture(&mut surface);
    let px = surface.pixels();
    let bpp = px.len() / (128 * 32);
    let background = &px[..bpp];
    let lit = px.chunks(bpp).filter(|p| *p != background).count();
    assert!(lit > 50, "the panel shows something ({lit} pixels lit)");

    // BOLOS seeds itself from the SE's TRNG on the way up.
    let trng = m
        .entropy_meter("se.sec")
        .expect("the ST31's TRNG meter")
        .read();
    eprintln!("se.sec TRNG: {trng:?}");
    assert!(trng.draws > 0, "the firmware drew on the TRNG: {trng:?}");
}
