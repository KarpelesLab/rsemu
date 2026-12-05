//! SAES on the U585 boards: FIPS 197's known answer, encrypted and
//! decrypted by firmware.
//!
//! The program (`tests/fixtures/stm32u5/saes.S`, GNU as 2.47 for
//! `-mcpu=cortex-m33`; the bytes below are `objcopy -O binary -j .text` of
//! it) turns on SAES's clock and runs FIPS 197 Appendix C.1 through it the
//! way RM0456 §50.4.8 lays out — Mode 1 with the key in `KEYR0..3`, then
//! Mode 2's key preparation and Mode 3 — polling `SR.CCF` as Trezor's
//! Safe 5 firmware does. On `stm32u585-tz` SAES sits behind GTZC1's gate
//! (`SECCFGR3` bit 15) and the image runs Secure.

#![cfg(feature = "machine-stm32u585-tz")]

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::machine::{Machine, catalog};

/// `saes.S`: `results` is its last word.
const PROGRAM: [u8; 192] = [
    0x2e, 0x4f, 0x2b, 0x4c, 0x4f, 0xf4, 0x80, 0x11, 0xc4, 0xf8, 0x8c, 0x10, 0x29, 0x4d, 0x00, 0x21,
    0x29, 0x60, 0x1f, 0xa2, 0x92, 0xe8, 0x4b, 0x00, 0x28, 0x61, 0x69, 0x61, 0xab, 0x61, 0xee, 0x61,
    0x69, 0x68, 0x39, 0x62, 0x01, 0x21, 0x29, 0x60, 0x1d, 0xa2, 0x38, 0x46, 0x00, 0xf0, 0x17, 0xf8,
    0x08, 0x21, 0x29, 0x60, 0x09, 0x21, 0x29, 0x60, 0x69, 0x68, 0x11, 0xf0, 0x01, 0x0f, 0xfb, 0xd0,
    0x01, 0x21, 0xc5, 0xf8, 0x08, 0x13, 0x10, 0x21, 0x29, 0x60, 0x11, 0x21, 0x29, 0x60, 0x3a, 0x46,
    0x07, 0xf1, 0x10, 0x00, 0x00, 0xf0, 0x03, 0xf8, 0x17, 0x49, 0x79, 0x62, 0xfe, 0xe7, 0x11, 0x68,
    0xa9, 0x60, 0x51, 0x68, 0xa9, 0x60, 0x91, 0x68, 0xa9, 0x60, 0xd1, 0x68, 0xa9, 0x60, 0x69, 0x68,
    0x11, 0xf0, 0x01, 0x0f, 0xfb, 0xd0, 0xe9, 0x68, 0x01, 0x60, 0xe9, 0x68, 0x41, 0x60, 0xe9, 0x68,
    0x81, 0x60, 0xe9, 0x68, 0xc1, 0x60, 0x01, 0x21, 0xc5, 0xf8, 0x08, 0x13, 0x70, 0x47, 0x00, 0xbf,
    0x0f, 0x0e, 0x0d, 0x0c, 0x0b, 0x0a, 0x09, 0x08, 0x07, 0x06, 0x05, 0x04, 0x03, 0x02, 0x01, 0x00,
    0x33, 0x22, 0x11, 0x00, 0x77, 0x66, 0x55, 0x44, 0xbb, 0xaa, 0x99, 0x88, 0xff, 0xee, 0xdd, 0xcc,
    0x00, 0x0c, 0x02, 0x46, 0x00, 0x0c, 0x0c, 0x42, 0xfe, 0xca, 0x0d, 0x60, 0x00, 0x10, 0x00, 0x20,
];

fn boot(board: &str) -> (Machine, u32) {
    let (sp, pc, results): (u32, u32, u32) = if board == "stm32u585-tz" {
        (0x3003_0000, 0x0c00_0101, 0x3000_1000)
    } else {
        (0x2003_0000, 0x0800_0101, 0x2000_1000)
    };
    let mut image = vec![0u8; 0x100 + PROGRAM.len()];
    image[0..4].copy_from_slice(&sp.to_le_bytes());
    image[4..8].copy_from_slice(&pc.to_le_bytes());
    image[0x100..].copy_from_slice(&PROGRAM);
    let end = image.len();
    image[end - 4..].copy_from_slice(&results.to_le_bytes());
    let entry = catalog::machine(board).expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("firmware", image);
    let registry = catalog::registry().expect("a registry");
    let machine = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("{board} does not realize: {e}"));
    (machine, results)
}

fn peek(m: &Machine, addr: u32) -> u32 {
    m.space("mem")
        .expect("the memory space")
        .read(u64::from(addr), Width::U32, MemAttrs::DEBUG)
        .unwrap_or_else(|e| panic!("{addr:#x}: {e:?}")) as u32
}

#[test]
fn firmware_gets_fips_197_c1_out_of_saes_both_ways() {
    for board in ["stm32u585", "stm32u585-tz"] {
        let (mut m, base) = boot(board);
        m.run_for(GlobalTime::from_nanos(2_000_000))
            .expect("it runs");
        assert_eq!(peek(&m, base + 36), 0x600d_cafe, "{board}: it finished");
        assert_eq!(
            peek(&m, base + 32),
            0x80,
            "{board}: SR.KEYVALID after KEYR3"
        );
        let ct: Vec<u32> = (0..4).map(|i| peek(&m, base + 4 * i)).collect();
        assert_eq!(
            ct,
            [0x69c4_e0d8, 0x6a7b_0430, 0xd8cd_b780, 0x70b4_c55a],
            "{board}: FIPS 197 C.1's ciphertext"
        );
        let pt: Vec<u32> = (4..8).map(|i| peek(&m, base + 4 * i)).collect();
        assert_eq!(
            pt,
            [0x0011_2233, 0x4455_6677, 0x8899_aabb, 0xccdd_eeff],
            "{board}: and its plaintext back"
        );
    }
}

#[test]
fn the_u575_has_no_saes() {
    let (m, _) = boot("stm32u575");
    let read = m
        .space("mem")
        .unwrap()
        .read(0x420c_0c04, Width::U32, MemAttrs::DEBUG);
    assert!(read.is_err(), "the crypto blocks are bonded out of a U575");
}
