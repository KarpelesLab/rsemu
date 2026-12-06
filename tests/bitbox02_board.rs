//! The `bitbox02` board running a released BitBox02 firmware, with no
//! corpus in the tree.
//!
//! The firmware is Apache-2.0 and released as a signed binary
//! (`firmware-bitbox02-*.signed.bin` on the BitBox02 firmware releases); it
//! is not committed here. Point `RSEMU_BITBOX02_FIRMWARE` at one to run the
//! test, which was written against **v9.29.0** (the multi-coin
//! `firmware/v9.29.0` and the `firmware-btc-only` build of the same
//! version); without it the test passes vacuously. The image the board boots
//! is built here the way `machines/bitbox02.machine` says: the application,
//! its 588-byte signature header stripped, at 0x10000, and its first 0x400
//! bytes again at zero.
//!
//! What is checked, black-box:
//!
//! * the firmware gets past its secure chip check — which needs the ATECC
//!   provisioned, woken through its SDA pin and read at I²C speed — and its
//!   SmartEEPROM set-up, to its main loop, where QTouch scans the sliders:
//!   ADC0 has the PTC selected and Y lines in its PTC window;
//! * a 2 pF finger on Y26 for a third of a second is a tap the firmware acts
//!   on: the screen buffer it keeps in SRAM changes, where without the touch
//!   it would not have.

#![cfg(feature = "machine-bitbox02")]

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::dev::samd51::adc::ptc;
use rsemu::machine::{Machine, catalog};

/// ADC0's base address (DS Table 9-1).
const ADC0: u64 = 0x4300_1c00;
/// v9.29.0's pointer to the SH1107 screen buffer (128 × 64, a bit a pixel).
const SCREEN_PTR: u64 = 0x2000_6020;

fn image(signed: &[u8]) -> Vec<u8> {
    let app = &signed[588..];
    let mut image = vec![0xffu8; 0x10000 + app.len()];
    image[..0x400].copy_from_slice(&app[..0x400]);
    image[0x10000..].copy_from_slice(app);
    image
}

fn boot(firmware: Vec<u8>) -> (Machine, rsemu::machine::BuildOptions) {
    let entry = catalog::machine("bitbox02").expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("firmware", firmware);
    let registry = catalog::registry().expect("a registry");
    let machine = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("bitbox02 does not realize: {e}"));
    (machine, options)
}

fn run_ms(m: &mut Machine, ms: u64) {
    m.run_for(GlobalTime::from_nanos(ms * 1_000_000))
        .expect("it runs");
}

fn peek(m: &Machine, addr: u64, width: Width) -> u64 {
    m.space("mem")
        .expect("the memory space")
        .read(addr, width, MemAttrs::DEBUG)
        .expect("something answers")
}

fn screen(m: &Machine) -> Vec<u8> {
    let at = peek(m, SCREEN_PTR, Width::U32);
    (0..1024)
        .map(|i| peek(m, at + i, Width::U8) as u8)
        .collect()
}

#[test]
fn a_released_firmware_reaches_its_main_loop_and_takes_a_tap() {
    let Ok(path) = std::env::var("RSEMU_BITBOX02_FIRMWARE") else {
        eprintln!("RSEMU_BITBOX02_FIRMWARE is not set; nothing to run");
        return;
    };
    let signed = std::fs::read(&path).expect("the firmware named");
    let firmware = image(&signed);

    let (mut idle, _) = boot(firmware.clone());
    run_ms(&mut idle, 3_000);
    assert_eq!(
        peek(&idle, ADC0 + 0x04, Width::U16),
        0x181f,
        "ADC0 converts the PTC's output"
    );
    assert_ne!(peek(&idle, ADC0 + 0x28, Width::U32), 0, "on some Y line");

    let (mut tapped, options) = boot(firmware);
    run_ms(&mut tapped, 1_700);
    let electrodes = ptc::open(&options.realize.hosts, "ptc").expect("ADC0's touch port");
    electrodes.set(26, 2_000);
    run_ms(&mut tapped, 300);
    electrodes.set(26, 0);
    run_ms(&mut tapped, 1_000);
    assert_ne!(screen(&tapped), screen(&idle), "the tap moved the UI on");
}
