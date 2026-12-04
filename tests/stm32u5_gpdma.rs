//! GPDMA1 on the U5 boards: a memory-to-memory copy, end to end.
//!
//! The program turns on GPDMA1's and USART1's clocks, has channel 0 copy a
//! sixteen-byte string from flash to SRAM1 by software request (word to
//! word, both sides incrementing), polls `C0SR.TCF`, and prints what landed
//! in SRAM. It is 28 instructions, assembled by GNU as 2.47 for
//! `-mcpu=cortex-m33`, source beside the bytes.
//!
//! On `stm32u585-tz` the same image boots Secure (its vector table is at
//! offset 0 of the flash both aliases share), but channel 0 is still a
//! Non-secure channel, so its writes into SRAM1 — every block of which is
//! Secure out of reset — are refused as RM0456 Table 11 says: the transfer
//! completes, the writes are lost, and MPCBB1 raises `TZIC_SR4.SRAM1F`.

#![cfg(all(feature = "machine-stm32u575", feature = "machine-stm32u585-tz"))]

use std::sync::Arc;

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::host::chardev::{CharPort, ports};
use rsemu::machine::{Machine, catalog};

/// The program, at flash offset `0x100`:
///
/// ```text
/// 100: 4c19       ldr   r4, =0x46020c00   @ RCC
/// 102: 2101       movs  r1, #1
/// 104: f8c4 1088  str.w r1, [r4, #0x88]   @ AHB1ENR.GPDMA1EN
/// 108: 0389       lsls  r1, r1, #14
/// 10a: f8c4 10a4  str.w r1, [r4, #0xa4]   @ APB2ENR.USART1EN
/// 10e: 4d17       ldr   r5, =0x40013800   @ USART1
/// 110: 2109       movs  r1, #9
/// 112: 6029       str   r1, [r5, #0]      @ CR1: UE | TE
/// 114: 4e16       ldr   r6, =0x40020000   @ GPDMA1
/// 116: f04f 110a  mov.w r1, #0x000a000a   @ C0TR1: words, both incrementing
/// 11a: f8c6 1090  str.w r1, [r6, #0x90]
/// 11e: f44f 7100  mov.w r1, #0x200        @ C0TR2: SWREQ
/// 122: f8c6 1094  str.w r1, [r6, #0x94]
/// 126: 2110       movs  r1, #16
/// 128: f8c6 1098  str.w r1, [r6, #0x98]   @ C0BR1: 16 bytes
/// 12c: a10a       adr   r1, msg
/// 12e: f8c6 109c  str.w r1, [r6, #0x9c]   @ C0SAR
/// 132: 4a10       ldr   r2, =0x20001000
/// 134: f8c6 20a0  str.w r2, [r6, #0xa0]   @ C0DAR
/// 138: 2101       movs  r1, #1
/// 13a: 6671       str   r1, [r6, #0x64]   @ C0CR: EN
/// 13c: 6e31 wait: ldr   r1, [r6, #0x60]   @ C0SR
/// 13e: f411 7f80  tst.w r1, #0x100        @ TCF
/// 142: d0fb       beq   wait
/// 144: 7813 next: ldrb  r3, [r2]
/// 146: b133       cbz   r3, done
/// 148: 69e9 txe:  ldr   r1, [r5, #0x1c]   @ ISR
/// 14a: f011 0f80  tst.w r1, #0x80         @ TXE
/// 14e: d0fb       beq   txe
/// 150: 62ab       str   r3, [r5, #0x28]   @ TDR
/// 152: 3201       adds  r2, #1
/// 154: e7f6       b     next
/// 156: e7fe done: b     done
/// 158: "GPDMA moved it\n\0"  msg, then the literal pool at 0x168
/// ```
const PROGRAM: [u8; 120] = [
    0x19, 0x4c, 0x01, 0x21, 0xc4, 0xf8, 0x88, 0x10, 0x89, 0x03, 0xc4, 0xf8, 0xa4, 0x10, 0x17, 0x4d,
    0x09, 0x21, 0x29, 0x60, 0x16, 0x4e, 0x4f, 0xf0, 0x0a, 0x11, 0xc6, 0xf8, 0x90, 0x10, 0x4f, 0xf4,
    0x00, 0x71, 0xc6, 0xf8, 0x94, 0x10, 0x10, 0x21, 0xc6, 0xf8, 0x98, 0x10, 0x0a, 0xa1, 0xc6, 0xf8,
    0x9c, 0x10, 0x10, 0x4a, 0xc6, 0xf8, 0xa0, 0x20, 0x01, 0x21, 0x71, 0x66, 0x31, 0x6e, 0x11, 0xf4,
    0x80, 0x7f, 0xfb, 0xd0, 0x13, 0x78, 0x33, 0xb1, 0xe9, 0x69, 0x11, 0xf0, 0x80, 0x0f, 0xfb, 0xd0,
    0xab, 0x62, 0x01, 0x32, 0xf6, 0xe7, 0xfe, 0xe7, 0x47, 0x50, 0x44, 0x4d, 0x41, 0x20, 0x6d, 0x6f,
    0x76, 0x65, 0x64, 0x20, 0x69, 0x74, 0x0a, 0x00, 0x00, 0x0c, 0x02, 0x46, 0x00, 0x38, 0x01, 0x40,
    0x00, 0x00, 0x02, 0x40, 0x00, 0x10, 0x00, 0x20,
];

/// A two-word vector table — the stack at the top of SRAM1, the entry at
/// `0x08000100` — and the program.
fn image() -> Vec<u8> {
    let mut image = vec![0u8; 0x100 + PROGRAM.len()];
    image[0..4].copy_from_slice(&0x2003_0000u32.to_le_bytes());
    image[4..8].copy_from_slice(&0x0800_0101u32.to_le_bytes());
    image[0x100..].copy_from_slice(&PROGRAM);
    image
}

fn boot(board: &str) -> (Machine, Arc<CharPort>) {
    let entry = catalog::machine(board).expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("firmware", image());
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

#[test]
fn channel_0_copies_flash_to_sram_by_software_request() {
    for board in ["stm32u575", "stm32u585"] {
        let (mut m, port) = boot(board);
        m.run_for(GlobalTime::from_nanos(20_000_000))
            .expect("it runs");
        let out = String::from_utf8_lossy(&port.drain()).into_owned();
        assert_eq!(out, "GPDMA moved it\n", "{board}");
        // C0SR: idle, transfer and half-transfer complete; C0BR1 counted out.
        assert_eq!(peek(&m, 0x4002_0060), Some(0x301), "{board}");
        assert_eq!(peek(&m, 0x4002_0098), Some(0), "{board}");
        assert_eq!(peek(&m, 0x4002_00a0), Some(0x2000_1010), "{board}");
    }
}

#[test]
fn a_non_secure_channel_cannot_write_secure_sram() {
    let (mut m, port) = boot("stm32u585-tz");
    m.run_for(GlobalTime::from_nanos(20_000_000))
        .expect("it runs");
    assert_eq!(
        String::from_utf8_lossy(&port.drain()),
        "",
        "the copy never landed, so there is nothing to print"
    );
    assert_eq!(peek(&m, 0x4002_0060), Some(0x301), "the transfer completed");
    assert_eq!(peek(&m, 0x2000_1000), Some(0), "with its writes ignored");
    assert_eq!(
        peek(&m, 0x5003_281c).map(|v| v & (1 << 24)),
        Some(1 << 24),
        "and MPCBB1 recorded it: TZIC_SR4.SRAM1F"
    );
}
