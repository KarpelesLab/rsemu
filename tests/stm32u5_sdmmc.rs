//! SDMMC1 on the U5 boards: a guest brings up an SD card and reads two
//! blocks into two buffers through the internal DMA's linked list.
//!
//! The program (`tests/fixtures/stm32u5/sdmmc.S`, GNU as 2.47 for
//! `-mcpu=cortex-m33`; the bytes below are `objcopy -O binary -j .text` of
//! it) walks the identification sequence through SDMMC1's registers, then
//! programs a two-item linked list (RM0456 §31.5.6): the first item in the
//! registers, the second — the last — in its own RAM at `IDMABAR + IDMALA`.
//! CMD18 with `CMDTRANS` moves two blocks; the first lands in the first
//! buffer, `IDMABTC` rises, the IDMA loads the second item and the second
//! block lands in its buffer. On `stm32u585-tz` the program first makes
//! SDMMC1 Secure and privileged in GTZC1's TZSC, which is what lets its
//! IDMA into the Secure SRAM and closes its registers' Non-secure alias.
//!
//! The card is a host object: the test puts an 8 MiB SDHC card in the
//! board's `sd0` slot before the machine is built, as a run's `--drive`
//! would.

#![cfg(all(feature = "machine-stm32u575", feature = "machine-stm32u585-tz"))]

use std::sync::Arc;

use rsemu::core::clock::GlobalTime;
use rsemu::core::props::{Props, Value};
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::dev::sd::{SdCard, slots};
use rsemu::machine::{Machine, catalog};

/// `sdmmc.S`: `results`, `sdmmc` and `tz` are its last three words.
const PROGRAM: [u8; 280] = [
    0x42, 0x4f, 0x43, 0x4e, 0x3b, 0x4c, 0xd4, 0xf8, 0x8c, 0x10, 0x41, 0xf0, 0x00, 0x61, 0xc4, 0xf8,
    0x8c, 0x10, 0x40, 0x49, 0x21, 0xb1, 0x38, 0x4a, 0x4f, 0xf4, 0x00, 0x31, 0x91, 0x61, 0x91, 0x62,
    0x03, 0x21, 0x31, 0x60, 0xfa, 0x21, 0x71, 0x60, 0x4f, 0xf4, 0x80, 0x50, 0x00, 0x21, 0x00, 0xf0,
    0x5c, 0xf8, 0x41, 0xf2, 0x08, 0x10, 0x40, 0xf2, 0xaa, 0x11, 0x00, 0xf0, 0x56, 0xf8, 0x41, 0xf2,
    0x37, 0x10, 0x00, 0x21, 0x00, 0xf0, 0x51, 0xf8, 0x41, 0xf2, 0x29, 0x20, 0x2b, 0x49, 0x00, 0xf0,
    0x4c, 0xf8, 0x71, 0x69, 0x11, 0xf0, 0x00, 0x4f, 0xf1, 0xd0, 0x41, 0xf2, 0x02, 0x30, 0x00, 0x21,
    0x00, 0xf0, 0x43, 0xf8, 0x41, 0xf2, 0x03, 0x10, 0x00, 0x21, 0x00, 0xf0, 0x3e, 0xf8, 0x75, 0x69,
    0x2d, 0x0c, 0x2d, 0x04, 0x41, 0xf2, 0x07, 0x10, 0x29, 0x46, 0x00, 0xf0, 0x36, 0xf8, 0x04, 0x21,
    0x71, 0x60, 0x07, 0xf1, 0x40, 0x03, 0x4f, 0xf0, 0x00, 0x51, 0x19, 0x60, 0x07, 0xf5, 0x80, 0x61,
    0x59, 0x60, 0x4f, 0xf4, 0x00, 0x71, 0x99, 0x60, 0xb7, 0x66, 0x19, 0x49, 0x71, 0x66, 0x07, 0xf5,
    0x00, 0x71, 0xb1, 0x65, 0x4f, 0xf4, 0x00, 0x71, 0x71, 0x65, 0x03, 0x21, 0x31, 0x65, 0x6f, 0xf0,
    0x7f, 0x41, 0x71, 0x62, 0x4f, 0xf4, 0x80, 0x61, 0xb1, 0x62, 0x92, 0x21, 0xf1, 0x62, 0x41, 0xf2,
    0x52, 0x10, 0x00, 0x21, 0x00, 0xf0, 0x11, 0xf8, 0x71, 0x6b, 0x11, 0xf4, 0x80, 0x7f, 0xfb, 0xd0,
    0x39, 0x60, 0x41, 0xf2, 0x8c, 0x10, 0x00, 0x21, 0x00, 0xf0, 0x07, 0xf8, 0x71, 0x6e, 0x79, 0x60,
    0xb1, 0x6d, 0xb9, 0x60, 0x07, 0x49, 0xf9, 0x60, 0xfe, 0xe7, 0x07, 0x4a, 0xb2, 0x63, 0xb1, 0x60,
    0xf0, 0x60, 0x70, 0x47, 0x00, 0x0c, 0x02, 0x46, 0x00, 0x24, 0x03, 0x50, 0x00, 0x80, 0xff, 0x40,
    0x40, 0x00, 0x00, 0xe0, 0xfe, 0xca, 0x0d, 0x60, 0xff, 0x0f, 0xe0, 0x1f, 0x00, 0x10, 0x00, 0x20,
    0x00, 0x80, 0x0c, 0x42, 0x00, 0x00, 0x00, 0x00,
];

/// Where the results go, where SDMMC1's registers are, and whether the board
/// is the TrustZone one.
fn layout(board: &str) -> (u32, u32, u32) {
    if board == "stm32u585-tz" {
        (0x3000_1000, 0x520c_8000, 1)
    } else {
        (0x2000_1000, 0x420c_8000, 0)
    }
}

fn image(board: &str) -> Vec<u8> {
    let (sp, pc) = if board == "stm32u585-tz" {
        (0x3003_0000u32, 0x0c00_0101u32)
    } else {
        (0x2003_0000, 0x0800_0101)
    };
    let (results, sdmmc, tz) = layout(board);
    let mut image = vec![0u8; 0x100 + PROGRAM.len()];
    image[0..4].copy_from_slice(&sp.to_le_bytes());
    image[4..8].copy_from_slice(&pc.to_le_bytes());
    image[0x100..].copy_from_slice(&PROGRAM);
    let end = image.len();
    for (i, word) in [results, sdmmc, tz].iter().enumerate() {
        let at = end - 12 + 4 * i;
        image[at..at + 4].copy_from_slice(&word.to_le_bytes());
    }
    image
}

/// A block's worth of a pattern.
fn pattern(seed: u8) -> Vec<u8> {
    (0..512u32)
        .map(|i| (i as u8).wrapping_mul(7).wrapping_add(seed))
        .collect()
}

fn build(board: &str) -> (Machine, Arc<SdCard>) {
    let entry = catalog::machine(board).expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("firmware", image(board));
    let card = Arc::new(
        SdCard::new(
            &Props::new()
                .with("size", Value::Size(8 * 1024 * 1024))
                .with("high-capacity", Value::Bool(true)),
        )
        .expect("a card"),
    );
    card.write_media(0, &pattern(0x10)).expect("block 0");
    card.write_media(512, &pattern(0x80)).expect("block 1");
    slots::open(&options.realize.hosts, "sd0")
        .expect("the slot")
        .insert(Arc::clone(&card))
        .expect("an empty slot");
    let registry = catalog::registry().expect("a registry");
    let machine = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("{board} does not realize: {e}"));
    (machine, card)
}

fn peek(m: &Machine, addr: u32) -> u32 {
    m.space("mem")
        .expect("the memory space")
        .read(u64::from(addr), Width::U32, MemAttrs::DEBUG)
        .unwrap_or_else(|e| panic!("{addr:#x}: {e:?}")) as u32
}

fn bytes(m: &Machine, addr: u32, len: usize) -> Vec<u8> {
    let mut out = vec![0u8; len];
    m.space("mem")
        .expect("the memory space")
        .read_bytes(u64::from(addr), &mut out, MemAttrs::DEBUG)
        .expect("RAM");
    out
}

#[test]
fn sdmmc1_scatters_two_blocks_through_a_linked_list() {
    for board in ["stm32u575", "stm32u585", "stm32u585-tz"] {
        let (results, _, _) = layout(board);
        let (mut m, _card) = build(board);
        m.run_for(GlobalTime::from_nanos(5_000_000))
            .expect("it runs");
        assert_eq!(peek(&m, results + 12), 0x600d_cafe, "{board}: it finished");
        let sta = peek(&m, results);
        assert_ne!(sta & (1 << 8), 0, "{board}: DATAEND");
        assert_ne!(sta & (1 << 28), 0, "{board}: IDMABTC, the first buffer");
        assert_eq!(sta & (1 << 27), 0, "{board}: no IDMATE");
        assert_eq!(
            peek(&m, results + 4),
            0x2000_0000,
            "{board}: the last item loaded"
        );
        assert_eq!(
            peek(&m, results + 8),
            results + 0x400,
            "{board}: its buffer"
        );
        assert_eq!(
            bytes(&m, results + 0x200, 512),
            pattern(0x10),
            "{board}: block 0"
        );
        assert_eq!(
            bytes(&m, results + 0x400, 512),
            pattern(0x80),
            "{board}: block 1"
        );
    }
}
