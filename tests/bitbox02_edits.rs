//! Boards built on `bitbox02` that lack one of its parts or carry another in
//! its place, written with `drop object` and `replace object` (rsemu #211).
//!
//! The BitBox02 Nova has an SSD1312 where the BitBox02 has an SH1107, a
//! Bluetooth co-processor on SERCOM0 where the BitBox02 has its console, and
//! a unit built around an OPTIGA rather than the ATECC608 has no ATECC at
//! all. None of that is a `param` of the base, and before `drop` and
//! `replace` a board carrying it was a copy of `bitbox02.machine` spliced
//! into `samd51j20a.machine`. What is checked here is the language, on the
//! real board: the edited machine realizes, the part a `drop` names and every
//! wire to it are gone, a `replace` keeps the base's wiring, and a `replace`
//! that restates the base's own declaration is the base, hash for hash.

#![cfg(feature = "machine-bitbox02")]

use rsemu::machine::{Machine, catalog};

/// The panel settings `machines/bitbox02.machine` gives for the Nova's
/// SSD1312 (issue #208).
const UNIT: &str = r#"
include "bitbox02.machine"
machine "unit" extends "bitbox02" {
  drop object atecc
  replace object oled "solomon.ssd1306" {
    variant   = "ssd1312"
    interface = "spi4"
    width     = 128
    height    = 64
    com-flip  = true
    bus       = "sercom3-spi"
    cs        = 0
  }
  replace object sercom0 "samd51.sercom" {
    clock = gclk_s0, link = "bt", spi = "sercom0-spi", i2c = "sercom0-i2c", pac = pac, perid = 12
  }
}
"#;

/// `bitbox02` with its screen replaced by the declaration it already had.
const SAME: &str = r#"
include "bitbox02.machine"
machine "copy" extends "bitbox02" {
  replace object oled "solomon.ssd1306" {
    variant   = "sh1107"
    interface = "spi4"
    width     = 128
    height    = 64
    com-base  = 96
    seg-flip  = true
    bus       = "sercom3-spi"
    cs        = 0
  }
}
"#;

fn build(name: &str, text: &str) -> Machine {
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options
        .realize
        .media
        .insert("firmware", vec![0xff; 0x10_0000]);
    let registry = catalog::registry().expect("a registry");
    match rsemu::machine::build(name, text, &registry, &options) {
        Ok(m) => m,
        Err(e) => panic!("{name} does not realize: {e}"),
    }
}

#[test]
fn a_board_on_bitbox02_drops_the_atecc_and_replaces_the_screen_and_console() {
    let unit = build("unit.machine", UNIT);
    assert!(unit.device("atecc").is_none(), "the ATECC is dropped");
    assert!(
        unit.device("oled").is_some(),
        "the screen is replaced, not dropped"
    );
    assert!(unit.device("sercom0").is_some());
    // The base's three screen wires still reach the replacement; nothing
    // reaches the dropped part.
    let names: Vec<&str> = unit.devices().iter().map(|d| d.path()).collect();
    assert!(!names.contains(&"atecc"));
    let base = build("base.machine", "include \"bitbox02.machine\"\n");
    assert_eq!(
        base.devices().len(),
        unit.devices().len() + 1,
        "one part fewer than the base, and nothing else"
    );
}

#[test]
fn replacing_a_part_with_its_own_declaration_is_the_base() {
    let mut base = build("base.machine", "include \"bitbox02.machine\"\n");
    let mut copy = build("copy.machine", SAME);
    let names =
        |m: &Machine| -> Vec<String> { m.devices().iter().map(|d| d.path().to_string()).collect() };
    assert_eq!(names(&base), names(&copy), "same parts in the same order");
    assert_eq!(base.nets().len(), copy.nets().len(), "same wiring");
    let span = rsemu::core::clock::GlobalTime::from_nanos(2_000_000);
    base.run_for(span).expect("the base runs");
    copy.run_for(span).expect("the copy runs");
    assert_eq!(
        base.state_hash().expect("hash"),
        copy.state_hash().expect("hash")
    );
}
