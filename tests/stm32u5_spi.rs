//! SPI1-SPI3 on the U5 boards: SPI1 reads a NOR flash's JEDEC ID.
//!
//! The program (`tests/fixtures/stm32u5/spi-jedec.S`, GNU as 2.47 for
//! `-mcpu=cortex-m33`; the bytes below are `objcopy -O binary -j .text` of
//! it) turns on SPI1's clock and runs one four-frame transfer the way
//! RM0456 §68.4.12 has a master run one — `CFG1`, `CFG2` with `MASTER` and
//! the hardware select, `TSIZE`, `SPE`, a packed 32-bit `TXDR` write of
//! `9Fh` and three clocking bytes, `CSTART`, and a poll of `SR.EOT` — with a
//! W25Q128-class NOR flash put on the board's `spi1` bus at chip select 0.
//! The answer is the part's `EFh 40h 18h`, behind the byte clocked out with
//! the command. On `stm32u585-tz` the image boots Secure and keeps its
//! results in SRAM1's Secure alias.

#![cfg(all(
    feature = "machine-stm32u575",
    feature = "machine-stm32u585-tz",
    feature = "dev-flash-spinor"
))]

use rsemu::bus::spi::{ChipSelect, buses};
use rsemu::core::clock::GlobalTime;
use rsemu::core::props::Props;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::dev::flash::SpiNor;
use rsemu::machine::{Machine, catalog};

/// `spi-jedec.S`: `results` is its last word.
const PROGRAM: [u8; 80] = [
    0x12, 0x4f, 0x0f, 0x4c, 0x4f, 0xf4, 0x80, 0x51, 0xc4, 0xf8, 0xa4, 0x10, 0x0d, 0x4d, 0x07, 0x21,
    0xa9, 0x60, 0x4f, 0xf0, 0x01, 0x51, 0xe9, 0x60, 0x04, 0x21, 0x69, 0x60, 0x01, 0x21, 0x29, 0x60,
    0x9f, 0x21, 0x29, 0x62, 0x40, 0xf2, 0x01, 0x21, 0x29, 0x60, 0x69, 0x69, 0x11, 0xf0, 0x08, 0x0f,
    0xfb, 0xd0, 0x2a, 0x6b, 0x3a, 0x60, 0x79, 0x60, 0x03, 0x49, 0xb9, 0x60, 0xfe, 0xe7, 0x00, 0x00,
    0x00, 0x0c, 0x02, 0x46, 0x00, 0x30, 0x01, 0x40, 0xfe, 0xca, 0x0d, 0x60, 0x00, 0x10, 0x00, 0x20,
];

fn boot(board: &str) -> (Machine, u32, [u8; 3]) {
    let tz = board == "stm32u585-tz";
    let (sp, pc, results): (u32, u32, u32) = if tz {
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
    // The board fragment's part: a NOR flash on the machine's `spi1` bus.
    let bus = buses::open(&options.realize.hosts, "spi1").expect("the bus");
    let nor = SpiNor::new(&Props::new()).expect("a NOR flash");
    let id = nor.jedec_id();
    bus.attach(ChipSelect(0), nor.slave())
        .expect("chip select 0 is free");
    let registry = catalog::registry().expect("a registry");
    let machine = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("{board} does not realize: {e}"));
    (machine, results, id)
}

fn peek(m: &Machine, addr: u32) -> u32 {
    m.space("mem")
        .expect("the memory space")
        .read(u64::from(addr), Width::U32, MemAttrs::DEBUG)
        .unwrap_or_else(|e| panic!("{addr:#x}: {e:?}")) as u32
}

#[test]
fn spi1_reads_the_jedec_id_of_a_nor_flash() {
    for board in ["stm32u575", "stm32u585", "stm32u585-tz"] {
        let (mut m, base, id) = boot(board);
        m.run_for(GlobalTime::from_nanos(5_000_000))
            .expect("it runs");
        assert_eq!(peek(&m, base + 8), 0x600d_cafe, "{board}: it finished");
        assert_eq!(id, [0xef, 0x40, 0x18], "the default part is a W25Q128");
        assert_eq!(
            peek(&m, base).to_le_bytes(),
            [0xff, id[0], id[1], id[2]],
            "{board}: four frames packed in one RXDR read"
        );
        let sr = peek(&m, base + 4);
        assert_ne!(sr & 0x08, 0, "{board}: EOT");
        assert_ne!(sr & 0x10, 0, "{board}: TXTF");
        // CR1: SPE stands, CSTART cleared at EOT (RM0456 §68.8.1).
        assert_eq!(peek(&m, 0x4001_3000), 1, "{board}");
    }
}
