//! The BitBox02's own boot loader on the `bitbox02` board, checking a
//! released firmware's signatures through `samd51.pukcc` before it starts
//! it — the PUKCL model's end-to-end test, with no corpus in the tree.
//!
//! Gated on two files, both Apache-2.0 releases from the BitBox02 firmware
//! repository and neither committed here:
//!
//! * `RSEMU_BITBOX02_BOOTLOADER`: `bootloader_1.0.1_btconly.bin`, the one
//!   published boot loader;
//! * `RSEMU_BITBOX02_BOOT_FIRMWARE`: a `firmware-btc.*.signed.bin` signed for
//!   that boot loader's scheme — v4.1.0 to v9.10.0 are (later releases are
//!   signed for later boot loaders, which v1.0.1 rightly refuses).
//!
//! Without them the test passes vacuously.
//!
//! The flash is what the boot loader expects to find on a unit: itself at
//! zero, the application (the signed binary minus its 588-byte header) at
//! 0x10000, and its boot data at 0xF8000 — `is_initialized` set, the
//! header's signing keys, root signatures, firmware version and firmware
//! signatures, and `show_firmware_hash` off. The boot loader then double-
//! hashes through the ICM, calls the PUKCL's SelfTest and
//! `ZpEcDsaVerifyFast` through the ROM jump table — a sanity check against a
//! random hash that must fail, then the real one, for each signature — and
//! jumps to the application only if two root signatures and two firmware
//! signatures verify. That it starts the application, which then scans its
//! touch sliders through ADC0's PTC, is the check.

#![cfg(feature = "machine-bitbox02")]

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::machine::catalog;

/// ADC0's base address (DS Table 9-1).
const ADC0: u64 = 0x4300_1c00;

fn image(boot: &[u8], signed: &[u8]) -> Vec<u8> {
    let (header, app) = signed.split_at(588);
    let mut img = vec![0xffu8; 0x10_0000];
    img[..boot.len()].copy_from_slice(boot);
    img[0x10000..0x10000 + app.len()].copy_from_slice(app);
    let bd = 0xf8000;
    img[bd + 2..bd + 4].copy_from_slice(&[0x55, 0x55]);
    img[bd + 4..bd + 588].copy_from_slice(&header[4..588]);
    img[bd + 588] = 0;
    img
}

#[test]
fn the_boot_loader_verifies_the_firmware_through_the_pukcl_and_starts_it() {
    let (Ok(boot), Ok(fw)) = (
        std::env::var("RSEMU_BITBOX02_BOOTLOADER"),
        std::env::var("RSEMU_BITBOX02_BOOT_FIRMWARE"),
    ) else {
        eprintln!("RSEMU_BITBOX02_BOOTLOADER / _BOOT_FIRMWARE are not set; nothing to run");
        return;
    };
    let boot = std::fs::read(boot).expect("the boot loader named");
    let signed = std::fs::read(fw).expect("the firmware named");

    let entry = catalog::machine("bitbox02").expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options
        .realize
        .media
        .insert("firmware", image(&boot, &signed));
    let registry = catalog::registry().expect("a registry");
    let mut m = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("bitbox02 does not realize: {e}"));
    m.run_for(GlobalTime::from_nanos(6_000_000_000))
        .expect("it runs");

    let mem = m.space("mem").expect("the memory space");
    let peek = |addr: u64, w: Width| mem.read(addr, w, MemAttrs::DEBUG).expect("it answers");
    assert_eq!(
        peek(ADC0 + 0x04, Width::U16),
        0x181f,
        "the application runs and scans its sliders: the boot loader accepted its signatures"
    );
}
