//! DMA2D on the U5 boards: a register-to-memory fill, end to end.
//!
//! The program (`tests/fixtures/stm32u5/dma2d.S`, assembled by GNU as 2.47
//! for `-mcpu=cortex-m33`; the bytes below are `objcopy -O binary` of it)
//! turns on DMA2D's clock (`RCC_AHB1ENR.DMA2DEN`, bit 18) and USART1's, has
//! DMA2D fill two RGB888 pixels of `0x0a4b4f` at `0x20001000` — "OK\n" twice,
//! blue byte first — polls `ISR.TCIF` and prints what landed.
//!
//! On `stm32u585-tz` the same image boots Secure, but the DMA2D is not
//! TrustZone-aware: its accesses are Secure only if GTZC1's TZSC says so
//! (`SECCFGR3.DMA2DSEC`), and out of reset it does not. So its writes into
//! SRAM1 — every block of which is Secure out of reset — are refused by
//! MPCBB1 as RM0456 §5.4.2 says: the fill completes, nothing lands, and
//! `TZIC_SR4.SRAM1F` rises. With the image patched to set the DMA2D's bit in
//! `SECCFGR3` and `PRIVCFGR3` first, the accelerator is a Secure, privileged
//! master — what an SRAM block out of reset admits — and the fill lands.

#![cfg(all(feature = "machine-stm32u575", feature = "machine-stm32u585-tz"))]

use std::sync::Arc;

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::host::chardev::{CharPort, ports};
use rsemu::machine::{Machine, catalog};

/// The program, at flash offset `0x100`. `sec_addr` is at `+0x58` and
/// `sec_value` at `+0x5c`; see the fixture for the listing.
const PROGRAM: [u8; 124] = [
    0x17, 0x4c, 0x4f, 0xf4, 0x80, 0x21, 0xc4, 0xf8, 0x88, 0x10, 0x01, 0x21, 0x89, 0x03, 0xc4, 0xf8,
    0xa4, 0x10, 0x14, 0x4d, 0x09, 0x21, 0x29, 0x60, 0x0f, 0x4f, 0x10, 0x49, 0x39, 0x60, 0x39, 0x61,
    0x11, 0x4e, 0x12, 0x49, 0xb1, 0x63, 0x01, 0x21, 0x71, 0x63, 0x11, 0x4a, 0xf2, 0x63, 0x00, 0x21,
    0x31, 0x64, 0x10, 0x49, 0x71, 0x64, 0x10, 0x49, 0x31, 0x60, 0x71, 0x68, 0x11, 0xf0, 0x02, 0x0f,
    0xfb, 0xd0, 0x13, 0x78, 0x33, 0xb1, 0xe9, 0x69, 0x11, 0xf0, 0x80, 0x0f, 0xfb, 0xd0, 0xab, 0x62,
    0x01, 0x32, 0xf6, 0xe7, 0xfe, 0xe7, 0x00, 0xbf, 0x00, 0x20, 0x00, 0x20, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x0c, 0x02, 0x46, 0x00, 0x38, 0x01, 0x40, 0x00, 0xb0, 0x02, 0x40, 0x4f, 0x4b, 0x0a, 0x00,
    0x00, 0x10, 0x00, 0x20, 0x01, 0x00, 0x02, 0x00, 0x01, 0x00, 0x03, 0x00,
];

/// Where `sec_addr` and `sec_value` are in [`PROGRAM`].
const SEC_ADDR: usize = 0x58;
const SEC_VALUE: usize = 0x5c;

/// `GTZC1_TZSC_SECCFGR3` at its Secure alias — the program stores the same
/// value to `PRIVCFGR3`, sixteen bytes on — and bit 5, the DMA2D's
/// (`GTZC_CFGR3_DMA2D_Pos`).
const GTZC1_SECCFGR3_S: u32 = 0x5003_2418;
const DMA2DSEC: u32 = 1 << 5;

/// A two-word vector table — the stack at the top of SRAM1, the entry at
/// `0x08000100` — and the program, optionally making DMA2D Secure first.
fn image(secure_dma2d: bool) -> Vec<u8> {
    let mut image = vec![0u8; 0x100 + PROGRAM.len()];
    image[0..4].copy_from_slice(&0x2003_0000u32.to_le_bytes());
    image[4..8].copy_from_slice(&0x0800_0101u32.to_le_bytes());
    image[0x100..].copy_from_slice(&PROGRAM);
    if secure_dma2d {
        let at = 0x100 + SEC_ADDR;
        image[at..at + 4].copy_from_slice(&GTZC1_SECCFGR3_S.to_le_bytes());
        let at = 0x100 + SEC_VALUE;
        image[at..at + 4].copy_from_slice(&DMA2DSEC.to_le_bytes());
    }
    image
}

fn boot(board: &str, secure_dma2d: bool) -> (Machine, Arc<CharPort>) {
    let entry = catalog::machine(board).expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options
        .realize
        .media
        .insert("firmware", image(secure_dma2d));
    let registry = catalog::registry().expect("a registry");
    let machine = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("{board} does not realize: {e}"));
    let port = ports::open(&options.realize.hosts, "console").expect("USART1 opened it");
    (machine, port)
}

fn peek(m: &Machine, addr: u64) -> Option<u64> {
    m.space("mem")
        .expect("the memory space")
        .read(addr, Width::U32, MemAttrs::DEBUG)
        .ok()
}

/// `DMA2D_ISR.TCIF`.
const TCIF: u64 = 1 << 1;

#[test]
fn dma2d_fills_sram_from_a_register() {
    for board in ["stm32u575", "stm32u585"] {
        let (mut m, port) = boot(board, false);
        m.run_for(GlobalTime::from_nanos(20_000_000))
            .expect("it runs");
        let out = String::from_utf8_lossy(&port.drain()).into_owned();
        assert_eq!(out, "OK\nOK\n", "{board}");
        assert_eq!(
            peek(&m, 0x4002_b004).map(|v| v & TCIF),
            Some(TCIF),
            "{board}"
        );
        assert_eq!(peek(&m, 0x2000_1000), Some(0x4f0a_4b4f), "{board}");
    }
}

#[test]
fn a_non_secure_dma2d_cannot_write_secure_sram() {
    let (mut m, port) = boot("stm32u585-tz", false);
    m.run_for(GlobalTime::from_nanos(20_000_000))
        .expect("it runs");
    assert_eq!(
        String::from_utf8_lossy(&port.drain()),
        "",
        "the fill never landed, so there is nothing to print"
    );
    assert_eq!(
        peek(&m, 0x4002_b004).map(|v| v & TCIF),
        Some(TCIF),
        "the transfer completed"
    );
    assert_eq!(peek(&m, 0x2000_1000), Some(0), "with its writes ignored");
    assert_eq!(
        peek(&m, 0x5003_281c).map(|v| v & (1 << 24)),
        Some(1 << 24),
        "and MPCBB1 recorded it: TZIC_SR4.SRAM1F"
    );
}

#[test]
fn a_dma2d_the_tzsc_makes_secure_writes_secure_sram() {
    let (mut m, port) = boot("stm32u585-tz", true);
    m.run_for(GlobalTime::from_nanos(20_000_000))
        .expect("it runs");
    assert_eq!(String::from_utf8_lossy(&port.drain()), "OK\nOK\n");
    assert_eq!(
        peek(&m, 0x4003_2418).map(|v| v & u64::from(DMA2DSEC)),
        Some(u64::from(DMA2DSEC)),
        "SECCFGR3 has the DMA2D Secure"
    );
    assert_eq!(
        peek(&m, 0x5003_281c).map(|v| v & (1 << 24)),
        Some(0),
        "and nothing was illegal"
    );
}
