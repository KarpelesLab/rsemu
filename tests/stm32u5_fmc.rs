//! The FSMC on the U5 boards: a bank 1 write reaches a device on `fmcbus`.
//!
//! What a product with an 8080 panel on NE1 does first — the Trezor Model T
//! and its U5 successors put `D/CX` on `FMC_A16` — reduced to its bus
//! cycles: enable the FSMC's clock, program `BCR1` for a sixteen-bit SRAM-
//! type device with writes enabled and `FMCEN` set (RM0456 §27.6.6), then
//! store a command at `0x60000000` and two pixels at `0x60020000`, the
//! address with `A16` high (a sixteen-bit device sees HADDR bit 17 on `A16`,
//! §27.5.1). The test puts a RAM on the pins where a panel would be and
//! looks at what landed. Eleven instructions, GNU as 2.47, source beside
//! the bytes.

#![cfg(all(feature = "machine-stm32u575", feature = "machine-stm32u585-tz"))]

use std::sync::Arc;

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::{MemAttrs, RamStore, Region};
use rsemu::core::value::Width;
use rsemu::machine::{Machine, catalog};

/// The program, at flash offset `0x100`:
///
/// ```text
/// 100: 4c09       ldr   r4, =0x46020c00   @ RCC
/// 102: 2101       movs  r1, #1
/// 104: f8c4 1090  str.w r1, [r4, #0x90]   @ AHB2ENR2.FSMCEN
/// 108: 4d08       ldr   r5, =0x420d0400   @ FMC registers
/// 10a: 4909       ldr   r1, =0x80001011   @ BCR1: FMCEN | WREN | 16-bit | MBKEN
/// 10c: 6029       str   r1, [r5, #0]
/// 10e: f04f 46c0  mov.w r6, #0x60000000   @ NE1
/// 112: f240 012c  movw  r1, #0x2c         @ a command: D/CX (A16) low
/// 116: 8031       strh  r1, [r6]
/// 118: f506 3700  add.w r7, r6, #0x20000  @ A16 is HADDR bit 17 at 16 bits
/// 11c: f64f 0100  movw  r1, #0xf800       @ a pixel: D/CX high
/// 120: 8039       strh  r1, [r7]
/// 122: 8039       strh  r1, [r7]
/// 124: e7fe done: b     done
/// 128: the literal pool
/// ```
const PROGRAM: [u8; 52] = [
    0x09, 0x4c, 0x01, 0x21, 0xc4, 0xf8, 0x90, 0x10, 0x08, 0x4d, 0x09, 0x49, 0x29, 0x60, 0x4f, 0xf0,
    0xc0, 0x46, 0x40, 0xf2, 0x2c, 0x01, 0x31, 0x80, 0x06, 0xf5, 0x00, 0x37, 0x4f, 0xf6, 0x00, 0x01,
    0x39, 0x80, 0x39, 0x80, 0xfe, 0xe7, 0x00, 0x00, 0x00, 0x0c, 0x02, 0x46, 0x00, 0x04, 0x0d, 0x42,
    0x11, 0x10, 0x00, 0x80,
];

fn image() -> Vec<u8> {
    let mut image = vec![0u8; 0x100 + PROGRAM.len()];
    image[0..4].copy_from_slice(&0x2003_0000u32.to_le_bytes());
    image[4..8].copy_from_slice(&0x0800_0101u32.to_le_bytes());
    image[0x100..].copy_from_slice(&PROGRAM);
    image
}

/// The board with a 256 KiB RAM soldered to NE1, where a panel would be.
fn boot(board: &str) -> (Machine, Arc<RamStore>) {
    let entry = catalog::machine(board).expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("firmware", image());
    let registry = catalog::registry().expect("a registry");
    let machine = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("{board} does not realize: {e}"));
    let pins = Arc::new(RamStore::new(0x4_0000));
    machine
        .space("fmcbus")
        .expect("the FMC's pins")
        .topology()
        .map(Region::ram("ne1", Arc::clone(&pins)), 0)
        .expect("NE1 is free");
    (machine, pins)
}

fn half(ram: &RamStore, at: u64) -> u16 {
    let mut b = [0u8; 2];
    ram.read_at(at, &mut b).unwrap();
    u16::from_le_bytes(b)
}

#[test]
fn a_bank_1_store_reaches_the_device_on_the_pins() {
    for board in ["stm32u575", "stm32u585", "stm32u585-tz"] {
        let (mut m, pins) = boot(board);
        m.run_for(GlobalTime::from_nanos(1_000_000))
            .expect("it runs");
        assert_eq!(half(&pins, 0), 0x2c, "{board}: the command, A16 low");
        assert_eq!(
            half(&pins, 0x2_0000),
            0xf800,
            "{board}: the pixel, A16 high"
        );
        let bcr1 = m
            .space("mem")
            .unwrap()
            .read(0x420d_0400, Width::U32, MemAttrs::DEBUG)
            .ok();
        assert_eq!(bcr1, Some(0x8000_1091), "{board}: BCR1, bit 7 kept");
    }
}

#[test]
fn the_controller_is_silent_until_fmcen() {
    // Out of reset BCR1 has MBKEN set but FMCEN clear: a debugger's read of
    // the window is refused, as the core's would be.
    let (m, _) = boot("stm32u575");
    let read = m
        .space("mem")
        .unwrap()
        .read(0x6000_0000, Width::U16, MemAttrs::DEBUG);
    assert!(read.is_err());
}
