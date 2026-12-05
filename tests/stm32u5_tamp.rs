//! TAMP on the U5 boards: backup registers across a system reset, a tamper
//! event, and a snapshot taken in between.
//!
//! The program (`tests/fixtures/stm32u5/tamp.S`, GNU as 2.47 for
//! `-mcpu=cortex-m33`; the bytes below are `objcopy -O binary -j .text` of
//! it) runs twice. On its first boot it finds no magic word in `TAMP_BKP1R`,
//! writes one (and `BKP2R`), counts the monotonic counter once and waits.
//! The test resets the machine — a system reset, which leaves the backup
//! domain alone (RM0456 §64.4.10) — and on the second boot the program finds
//! its words and its count, enables tamper 1 (edge, rising, confirmed) and
//! drives PC13 high: PC13 is `TAMP_IN1` (§63.3.3), and the board wires the
//! pad to the TAMP. `TAMP1F` rises, the backup registers are erased, and the
//! monotonic counter — not a backup register — keeps its count.
//!
//! Between the two boots the machine is saved and restored into a fresh one,
//! which must hash the same and go on to the same answers.

#![cfg(all(feature = "machine-stm32u575", feature = "machine-stm32u585-tz"))]

use rsemu::core::clock::GlobalTime;
use rsemu::core::device::ResetKind;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::machine::{Machine, catalog};

/// `tamp.S`: `results` is its last word.
const PROGRAM: [u8; 168] = [
    0x28, 0x4f, 0x22, 0x4c, 0x4f, 0xf4, 0x00, 0x11, 0xc4, 0xf8, 0xa8, 0x10, 0x04, 0x21, 0xc4, 0xf8,
    0x94, 0x10, 0x1f, 0x4d, 0x01, 0x21, 0xa9, 0x62, 0x1e, 0x4e, 0x1f, 0x4a, 0xd6, 0xf8, 0x04, 0x11,
    0x91, 0x42, 0x09, 0xd0, 0xc6, 0xf8, 0x04, 0x21, 0x5a, 0x21, 0xc6, 0xf8, 0x08, 0x11, 0x31, 0x64,
    0x4f, 0xf0, 0x11, 0x31, 0x39, 0x60, 0xfe, 0xe7, 0xd6, 0xf8, 0x04, 0x11, 0x79, 0x60, 0xd6, 0xf8,
    0x08, 0x11, 0xb9, 0x60, 0x31, 0x6c, 0xf9, 0x60, 0x04, 0x21, 0xc4, 0xf8, 0x8c, 0x10, 0x13, 0x4b,
    0x01, 0x21, 0xf1, 0x62, 0x31, 0x60, 0x19, 0x68, 0x21, 0xf0, 0x40, 0x61, 0x41, 0xf0, 0x80, 0x61,
    0x19, 0x60, 0x4f, 0xf4, 0x00, 0x51, 0x99, 0x61, 0x31, 0x6b, 0x11, 0xf0, 0x01, 0x0f, 0xfb, 0xd0,
    0x39, 0x61, 0xd6, 0xf8, 0x04, 0x11, 0x79, 0x61, 0x01, 0x21, 0xf1, 0x63, 0x31, 0x6b, 0xb9, 0x61,
    0x31, 0x6c, 0xf9, 0x61, 0x06, 0x49, 0x39, 0x62, 0xfe, 0xe7, 0x00, 0x00, 0x00, 0x0c, 0x02, 0x46,
    0x00, 0x08, 0x02, 0x46, 0x00, 0x7c, 0x00, 0x46, 0xde, 0xc0, 0x07, 0xb0, 0x00, 0x08, 0x02, 0x42,
    0xfe, 0xca, 0x0d, 0x60, 0x00, 0x10, 0x00, 0x20,
];

fn image(board: &str) -> (Vec<u8>, u32) {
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
    (image, results)
}

fn build(board: &str, image: &[u8]) -> Machine {
    let entry = catalog::machine(board).expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("firmware", image.to_vec());
    let registry = catalog::registry().expect("a registry");
    rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("{board} does not realize: {e}"))
}

fn peek(m: &Machine, addr: u32) -> u32 {
    m.space("mem")
        .expect("the memory space")
        .read(u64::from(addr), Width::U32, MemAttrs::DEBUG)
        .unwrap_or_else(|e| panic!("{addr:#x}: {e:?}")) as u32
}

#[test]
fn backup_registers_survive_a_system_reset_and_a_tamper_erases_them() {
    for board in ["stm32u575", "stm32u585", "stm32u585-tz"] {
        let (image, base) = image(board);
        let mut m = build(board, &image);
        m.run_for(GlobalTime::from_nanos(2_000_000))
            .expect("it runs");
        assert_eq!(peek(&m, base), 0x1111_1111, "{board}: the first boot");
        assert_eq!(peek(&m, 0x4600_7d04), 0xb007_c0de, "{board}: BKP1R written");

        // A snapshot here, restored into a fresh machine, is the same machine.
        let bytes = m.save().expect("it saves");
        let mut other = build(board, &image);
        other.load(&bytes).expect("it loads");
        assert_eq!(
            other.state_hash().expect("a hash"),
            m.state_hash().expect("a hash"),
            "{board}: an identical state hash"
        );

        for m in [&mut m, &mut other] {
            m.reset(ResetKind::Warm);
            m.run_for(GlobalTime::from_nanos(2_000_000))
                .expect("it runs");
            assert_eq!(peek(m, base + 32), 0x600d_cafe, "{board}: it finished");
            assert_eq!(peek(m, base + 4), 0xb007_c0de, "{board}: BKP1R kept");
            assert_eq!(peek(m, base + 8), 0x5a, "{board}: BKP2R kept");
            assert_eq!(peek(m, base + 12), 1, "{board}: COUNT1R kept");
            assert_eq!(peek(m, base + 16), 1, "{board}: TAMP1F");
            assert_eq!(peek(m, base + 20), 0, "{board}: confirmed: BKP1R erased");
            assert_eq!(peek(m, base + 24), 0, "{board}: CTAMP1F cleared it");
            assert_eq!(peek(m, base + 28), 1, "{board}: the counter is not erased");
        }
        assert_eq!(
            other.state_hash().expect("a hash"),
            m.state_hash().expect("a hash"),
            "{board}: and the two ran the same"
        );
    }
}
