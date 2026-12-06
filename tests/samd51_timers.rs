//! The `samd51j20a` board's timer DMA requests, end to end.
//!
//! One bare-metal program has TC0 overflow every 21.3 ms and a DMAC
//! channel move one word per overflow request, and TCC0 overflow every
//! 1000 GCLK cycles with `CTRLA.DMAOS`, one `CMD = DMAOS` letting a single
//! overflow request through to a second channel. A second has TC2 capture
//! from its own pin as the pad rises.
//!
//! The program is assembled by GNU as for `-mcpu=cortex-m4` from the source
//! written out beside the bytes, and linked at 0x400; `image` puts the
//! vector table in front of it.

#![cfg(feature = "machine-samd51j20a")]

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::machine::{Machine, catalog};

/// The initial stack pointer: the top of SRAM.
const STACK: u32 = 0x2004_0000;
/// Where the program is linked.
const ENTRY: usize = 0x400;

/// ```text
/// @ TC0 in MFRQ overflows every 1000 GCLK/1024 cycles (21.3 ms); each
/// @ overflow's DMA request (TC0_DMAC_ID_OVF, 44) moves one word of a table to
/// @ 0x20001000 on DMAC channel 0. TCC0 in NPWM with CTRLA.DMAOS overflows
/// @ every 1000 GCLK cycles, but one CMD = DMAOS lets a single overflow request
/// @ (TCC0_DMAC_ID_OVF, 22) through to channel 1, whose block wants four words
/// @ at 0x20001100.
///         .syntax unified
///         .thumb
///         .equ DMAC, 0x4100a000
///         .equ TC0,  0x40003800
///         .equ TCC0, 0x41016000
/// reset:
///         ldr     r0, =0x20000000         @ the descriptor section
///         ldr     r2, =0x00080e09         @ BTCNT 8 | DSTINC SRCINC, words, BLOCKACT INT, VALID
///         str     r2, [r0, #0]
///         ldr     r2, =table_end
///         str     r2, [r0, #4]            @ SRCADDR: the end of the table
///         ldr     r2, =0x20001020
///         str     r2, [r0, #8]            @ DSTADDR: the end of the destination
///         movs    r2, #0
///         str     r2, [r0, #12]
///         ldr     r2, =0x00040e09         @ BTCNT 4, the same
///         str     r2, [r0, #16]
///         ldr     r2, =table_end
///         str     r2, [r0, #20]           @ SRCADDR: the end of the table, words 4-7
///         ldr     r2, =0x20001110
///         str     r2, [r0, #24]
///         movs    r2, #0
///         str     r2, [r0, #28]
///         ldr     r3, =DMAC
///         str     r0, [r3, #0x34]         @ BASEADDR
///         ldr     r1, =0x20000100
///         str     r1, [r3, #0x38]         @ WRBADDR
///         movs    r2, #2
///         strh    r2, [r3, #0x00]         @ CTRL: DMAENABLE
///         ldr     r2, =0x00202c02         @ TRIGACT burst (one beat), TRIGSRC 44, ENABLE
///         str     r2, [r3, #0x40]         @ CHCTRLA0
///         ldr     r2, =0x00201602         @ the same on TRIGSRC 22
///         str     r2, [r3, #0x50]         @ CHCTRLA1
///         ldr     r0, =TC0
///         movw    r1, #999
///         strh    r1, [r0, #0x1c]         @ CC0
///         movs    r1, #1
///         strb    r1, [r0, #0x0c]         @ WAVE: MFRQ
///         movw    r1, #0x0702
///         str     r1, [r0, #0x00]         @ CTRLA: PRESCALER DIV1024, ENABLE
///         ldr     r0, =TCC0
///         movs    r1, #2
///         str     r1, [r0, #0x3c]         @ WAVE: NPWM
///         movw    r1, #999
///         str     r1, [r0, #0x40]         @ PER
///         ldr     r1, =0x00800002         @ DMAOS | ENABLE
///         str     r1, [r0, #0x00]
///         movs    r1, #0xa0
///         strb    r1, [r0, #0x05]         @ CTRLBSET: CMD = DMAOS
/// done:   b       done
///         .ltorg
///         .align  2
/// table:
///         .word   0x11111111, 0x22222222, 0x33333333, 0x44444444
///         .word   0x55555555, 0x66666666, 0x77777777, 0x88888888
/// table_end:
/// ```
const TIMER_DMA: [u8; 176] = [
    0x4f, 0xf0, 0x00, 0x50, 0x16, 0x4a, 0x02, 0x60, 0x16, 0x4a, 0x42, 0x60, 0x16, 0x4a, 0x82, 0x60,
    0x00, 0x22, 0xc2, 0x60, 0x15, 0x4a, 0x02, 0x61, 0x12, 0x4a, 0x42, 0x61, 0x14, 0x4a, 0x82, 0x61,
    0x00, 0x22, 0xc2, 0x61, 0x13, 0x4b, 0x58, 0x63, 0x13, 0x49, 0x99, 0x63, 0x02, 0x22, 0x1a, 0x80,
    0x12, 0x4a, 0x1a, 0x64, 0x12, 0x4a, 0x1a, 0x65, 0x12, 0x48, 0x40, 0xf2, 0xe7, 0x31, 0x81, 0x83,
    0x01, 0x21, 0x01, 0x73, 0x40, 0xf2, 0x02, 0x71, 0x01, 0x60, 0x0f, 0x48, 0x02, 0x21, 0xc1, 0x63,
    0x40, 0xf2, 0xe7, 0x31, 0x01, 0x64, 0x0d, 0x49, 0x01, 0x60, 0xa0, 0x21, 0x41, 0x71, 0xfe, 0xe7,
    0x09, 0x0e, 0x08, 0x00, 0xb0, 0x04, 0x00, 0x00, 0x20, 0x10, 0x00, 0x20, 0x09, 0x0e, 0x04, 0x00,
    0x10, 0x11, 0x00, 0x20, 0x00, 0xa0, 0x00, 0x41, 0x00, 0x01, 0x00, 0x20, 0x02, 0x2c, 0x20, 0x00,
    0x02, 0x16, 0x20, 0x00, 0x00, 0x38, 0x00, 0x40, 0x00, 0x60, 0x01, 0x41, 0x02, 0x00, 0x80, 0x00,
    0x11, 0x11, 0x11, 0x11, 0x22, 0x22, 0x22, 0x22, 0x33, 0x33, 0x33, 0x33, 0x44, 0x44, 0x44, 0x44,
    0x55, 0x55, 0x55, 0x55, 0x66, 0x66, 0x66, 0x66, 0x77, 0x77, 0x77, 0x77, 0x88, 0x88, 0x88, 0x88,
];

/// ```text
/// @ TC2 channel 0 captures from its pin, WO[0] on PA12 (function E, with
/// @ CTRLA.COPEN0): the program holds PA12 down with its pull-down, starts
/// @ TC2, waits, then switches the pull up; the rising pad captures COUNT into
/// @ CC0. 0x600d at 0x20001200 once the switch is made.
///         .syntax unified
///         .thumb
///         .equ PORT, 0x41008000
///         .equ TC2,  0x4101a000
/// reset:
///         ldr     r0, =PORT
///         movs    r1, #0x05               @ PMUXEN | PULLEN
///         strb    r1, [r0, #0x4c]         @ PINCFG12
///         movs    r1, #0x04               @ PMUXE = E
///         strb    r1, [r0, #0x36]         @ PMUX6
///         movw    r1, #0x1000
///         str     r1, [r0, #0x14]         @ OUTCLR: PA12 pulled down
///         ldr     r2, =TC2
///         ldr     r1, =0x00110002         @ COPEN0 | CAPTEN0 | ENABLE
///         str     r1, [r2, #0x00]
///         movw    r3, #1000
/// 1:      subs    r3, r3, #1
///         bne     1b
///         movw    r1, #0x1000
///         str     r1, [r0, #0x18]         @ OUTSET: pulled up, the pad rises
///         ldr     r4, =0x20001200
///         movw    r5, #0x600d
///         str     r5, [r4]
/// done:   b       done
///         .ltorg
/// ```
const PIN_CAPTURE: [u8; 68] = [
    0x0c, 0x48, 0x05, 0x21, 0x80, 0xf8, 0x4c, 0x10, 0x04, 0x21, 0x80, 0xf8, 0x36, 0x10, 0x41, 0xf2,
    0x00, 0x01, 0x41, 0x61, 0x08, 0x4a, 0x09, 0x49, 0x11, 0x60, 0x40, 0xf2, 0xe8, 0x33, 0x01, 0x3b,
    0xfd, 0xd1, 0x41, 0xf2, 0x00, 0x01, 0x81, 0x61, 0x05, 0x4c, 0x46, 0xf2, 0x0d, 0x05, 0x25, 0x60,
    0xfe, 0xe7, 0x00, 0x00, 0x00, 0x80, 0x00, 0x41, 0x00, 0xa0, 0x01, 0x41, 0x02, 0x00, 0x11, 0x00,
    0x00, 0x12, 0x00, 0x20,
];

fn image(program: &[u8]) -> Vec<u8> {
    let mut image = vec![0u8; ENTRY + program.len()];
    image[0..4].copy_from_slice(&STACK.to_le_bytes());
    image[4..8].copy_from_slice(&(ENTRY as u32 | 1).to_le_bytes());
    image[ENTRY..].copy_from_slice(program);
    image
}

/// `RSEMU_V7M_ENGINE` picks the core's engine, as in `samd51_board.rs`.
fn engine_from_env(options: &mut rsemu::machine::BuildOptions) {
    if let Ok(engine) = std::env::var("RSEMU_V7M_ENGINE") {
        options
            .resolve
            .params
            .push((String::from("engine"), engine));
    }
}

fn boot(firmware: Vec<u8>) -> Machine {
    let entry = catalog::machine("samd51j20a").expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    engine_from_env(&mut options);
    options.realize.media.insert("firmware", firmware);
    let registry = catalog::registry().expect("a registry");
    rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("samd51j20a does not realize: {e}"))
}

fn run_us(m: &mut Machine, us: u64) {
    m.run_for(GlobalTime::from_nanos(us * 1000))
        .expect("it runs");
}

fn peek(m: &Machine, addr: u64) -> u64 {
    m.space("mem")
        .expect("the memory space")
        .read(addr, Width::U32, MemAttrs::DEBUG)
        .expect("something answers")
}

/// How many words of channel 0's destination have arrived.
fn moved(m: &Machine) -> u64 {
    (0..8u64)
        .filter(|i| peek(m, 0x2000_1000 + 4 * i) != 0)
        .count() as u64
}

#[test]
fn each_tc_overflow_request_moves_one_word() {
    let mut m = boot(image(&TIMER_DMA));
    let mut last = 0;
    let mut steps = 0;
    let mut first = 0;
    while moved(&m) < 8 {
        run_us(&mut m, 1_000);
        let now = moved(&m);
        assert!(
            now <= last + 1,
            "{now} words after {last}: more than one per overflow"
        );
        if now == 1 && last == 0 {
            first = steps;
        }
        last = now;
        steps += 1;
        assert!(steps < 400, "the transfer never finished: {last} words");
    }
    // Seven more overflows at 21.3 ms each, give or take a millisecond.
    let span = steps - first;
    assert!(
        (148..=151).contains(&span),
        "{span} ms from the first word to the last"
    );
    for i in 0..8u64 {
        assert_eq!(
            peek(&m, 0x2000_1000 + 4 * i),
            0x1111_1111 * (i + 1),
            "word {i}"
        );
    }
    assert_eq!(peek(&m, 0x4100_a04c) >> 16 & 2, 2, "TCMPL on channel 0");
}

#[test]
fn a_dmaos_command_lets_one_tcc_overflow_request_through() {
    let mut m = boot(image(&TIMER_DMA));
    run_us(&mut m, 5_000);
    assert_eq!(peek(&m, 0x4101_6000), 0x0080_0002, "the program has run");
    assert_eq!(peek(&m, 0x2000_1100), 0x5555_5555, "the one word");
    for i in 1..4u64 {
        assert_eq!(
            peek(&m, 0x2000_1100 + 4 * i),
            0,
            "word {i}: no second request"
        );
    }
}

#[test]
fn a_tc_captures_from_its_pin() {
    let mut m = boot(image(&PIN_CAPTURE));
    run_us(&mut m, 5_000);
    assert_eq!(peek(&m, 0x2000_1200), 0x600d, "the program has run");
    // TC2's INTFLAG.MC0, and COUNT in CC0 (16-bit mode).
    assert_eq!(peek(&m, 0x4101_a008) >> 16 & 0x10, 0x10, "MC0: a capture");
    assert_ne!(peek(&m, 0x4101_a01c) & 0xffff, 0, "COUNT, some way in");
}
