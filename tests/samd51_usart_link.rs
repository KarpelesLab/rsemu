//! SERCOM0's USART on the `samd51j20a` on a `link` to another device on the
//! board (#204) — where the BitBox02 Nova's Bluetooth co-processor sits —
//! rather than on the console port.
//!
//! The test plays the far end with end `b` of the link. The firmware sets
//! SERCOM0 up as a USART at 115 200 Bd on generator 0 (the DFLL's 48 MHz)
//! and answers every character with the character plus one, logging
//! `DWT_CYCCNT` and the character each time it sees `RXC`. The core runs on
//! the same 48 MHz out of reset, so the log says, in the SERCOM's own clock,
//! when each character landed: a character time apart (DS60001507 §34.6.2,
//! "Clock Generation", and Table 33-2's arithmetic mode: `BAUD` = 63019
//! makes a ten-bit frame 4166 cycles).
//!
//! The program was assembled by GNU as for `-mcpu=cortex-m4` from the source
//! beside the bytes, and linked at 0x400.

#![cfg(feature = "machine-samd51j20a")]

use std::sync::Arc;

use rsemu::bus::uart::{LinkEnd, Side, links};
use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::host::chardev::CharDevice;
use rsemu::machine::{Machine, catalog};

/// The initial stack pointer: the top of SRAM.
const STACK: u32 = 0x2004_0000;
/// Where the program is linked.
const ENTRY: usize = 0x400;
/// Where the firmware logs `(CYCCNT, character)` pairs.
const LOG: u64 = 0x2000_1000;

/// One 8N1 character at `BAUD` = 63019 from 48 MHz, in cycles of that
/// clock: `10 × 16 × 65536 / (65536 − 63019)`, rounded up.
const CHAR_CYCLES: u64 = 4166;

/// What the far end sends.
const FRAME: &[u8] = b"BitBox02";

/// ```text
///         .syntax unified
///         .thumb
///         .equ GCLK,    0x40001c00
///         .equ SERCOM0, 0x40003000
/// reset:
///         ldr     r0, =0xe000edfc         @ DEMCR
///         mov     r1, #0x01000000         @ TRCENA
///         str     r1, [r0]
///         ldr     r0, =0xe0001000         @ DWT_CTRL
///         movs    r1, #1                  @ CYCCNTENA
///         str     r1, [r0]
///         ldr     r6, =0xe0001004         @ DWT_CYCCNT
///         ldr     r7, =0x20001000         @ the log
///         ldr     r0, =GCLK
///         movs    r1, #0x40               @ CHEN | GEN = 0
///         str     r1, [r0, #0x9c]         @ PCHCTRL7: SERCOM0_CORE
///         ldr     r0, =SERCOM0
///         ldr     r1, =0x40100004         @ DORD | RXPO = 1 | MODE = USART, internal clock
///         str     r1, [r0, #0x00]         @ CTRLA
///         mov     r1, #0x30000            @ RXEN | TXEN
///         str     r1, [r0, #0x04]         @ CTRLB
///         movw    r1, #63019              @ 65536 x (1 - 16 x 115200 / 48 MHz)
///         strh    r1, [r0, #0x0c]         @ BAUD
///         ldr     r1, =0x40100006
///         str     r1, [r0, #0x00]         @ CTRLA: ENABLE
/// loop:   ldrb    r1, [r0, #0x18]         @ INTFLAG
///         tst     r1, #4
///         beq     loop                    @ until RXC
///         ldr     r3, [r6]                @ CYCCNT as RXC is seen
///         ldrb    r2, [r0, #0x28]         @ DATA
///         str     r3, [r7], #4
///         str     r2, [r7], #4
///         adds    r2, #1
/// 2:      ldrb    r1, [r0, #0x18]
///         tst     r1, #1
///         beq     2b                      @ until DRE
///         strb    r2, [r0, #0x28]         @ send it back, plus one
///         b       loop
///         .ltorg
/// ```
const ANSWER: [u8; 120] = [
    0x15, 0x48, 0x4f, 0xf0, 0x80, 0x71, 0x01, 0x60, 0x14, 0x48, 0x01, 0x21, 0x01, 0x60, 0x14, 0x4e,
    0x14, 0x4f, 0x15, 0x48, 0x40, 0x21, 0xc0, 0xf8, 0x9c, 0x10, 0x14, 0x48, 0x14, 0x49, 0x01, 0x60,
    0x4f, 0xf4, 0x40, 0x31, 0x41, 0x60, 0x4f, 0xf2, 0x2b, 0x61, 0x81, 0x81, 0x11, 0x49, 0x01, 0x60,
    0x01, 0x7e, 0x11, 0xf0, 0x04, 0x0f, 0xfb, 0xd0, 0x33, 0x68, 0x90, 0xf8, 0x28, 0x20, 0x47, 0xf8,
    0x04, 0x3b, 0x47, 0xf8, 0x04, 0x2b, 0x01, 0x32, 0x01, 0x7e, 0x11, 0xf0, 0x01, 0x0f, 0xfb, 0xd0,
    0x80, 0xf8, 0x28, 0x20, 0xec, 0xe7, 0x00, 0x00, 0xfc, 0xed, 0x00, 0xe0, 0x00, 0x10, 0x00, 0xe0,
    0x04, 0x10, 0x00, 0xe0, 0x00, 0x10, 0x00, 0x20, 0x00, 0x1c, 0x00, 0x40, 0x00, 0x30, 0x00, 0x40,
    0x04, 0x00, 0x10, 0x40, 0x06, 0x00, 0x10, 0x40,
];

/// SERCOM0's object as the board file writes it, and what it becomes.
const ON_CONSOLE: &str = "object sercom0 \"samd51.sercom\" { clock = gclk_s0, port = console,";
const ON_LINK: &str = "object sercom0 \"samd51.sercom\" { clock = gclk_s0, link = \"peer\",";

fn image() -> Vec<u8> {
    let mut image = vec![0u8; ENTRY + ANSWER.len()];
    image[0..4].copy_from_slice(&STACK.to_le_bytes());
    image[4..8].copy_from_slice(&(ENTRY as u32 | 1).to_le_bytes());
    image[ENTRY..].copy_from_slice(&ANSWER);
    image
}

/// Build the board from `source` with the firmware in flash.
fn build(source: &str) -> rsemu::Result<(Machine, rsemu::machine::BuildOptions)> {
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("firmware", image());
    let registry = catalog::registry().expect("a registry");
    let m = rsemu::machine::build("samd51j20a", source, &registry, &options)?;
    Ok((m, options))
}

/// The board, SERCOM0 on the link `peer`, and the link's far end.
fn boot() -> (Machine, Arc<LinkEnd>) {
    let entry = catalog::machine("samd51j20a").expect("this build ships the board");
    assert!(entry.source.contains(ON_CONSOLE), "SERCOM0's object moved");
    let source = entry.source.replacen(ON_CONSOLE, ON_LINK, 1);
    let (m, options) = build(&source).unwrap_or_else(|e| panic!("the board does not realize: {e}"));
    let link = links::open(&options.realize.hosts, "peer").expect("SERCOM0 opened it");
    (m, link.end(Side::B))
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

/// The `(CYCCNT, character)` pairs the firmware has logged.
fn log(m: &Machine) -> Vec<(u64, u8)> {
    (0..)
        .map(|i| (peek(m, LOG + 8 * i), peek(m, LOG + 8 * i + 4) as u8))
        .take_while(|&(cycle, _)| cycle != 0)
        .collect()
}

fn drain(far: &LinkEnd) -> Vec<u8> {
    let mut out = vec![0u8; 64];
    let n = far.read(&mut out);
    out.truncate(n);
    out
}

#[test]
fn bytes_cross_the_link_both_ways_a_character_time_apart() {
    let (mut m, far) = boot();
    run_us(&mut m, 1_000);
    assert!(log(&m).is_empty(), "nothing sent yet");
    assert_eq!(far.write(FRAME), FRAME.len());
    // Eight characters at 115 200 Bd are 694 us; the answer's last is one
    // character behind.
    run_us(&mut m, 2_000);

    let answer: Vec<u8> = FRAME.iter().map(|b| b + 1).collect();
    assert_eq!(drain(&far), answer, "each character back, plus one");
    let seen = log(&m);
    let chars: Vec<u8> = seen.iter().map(|&(_, c)| c).collect();
    assert_eq!(chars, FRAME, "every character, in order");
    for pair in seen.windows(2) {
        let gap = pair[1].0 - pair[0].0;
        assert!(
            gap.abs_diff(CHAR_CYCLES) <= 32,
            "{:?} came {gap} cycles after {:?}, not a character time ({CHAR_CYCLES}): {seen:?}",
            pair[1].1 as char,
            pair[0].1 as char,
        );
    }
    assert_eq!(
        peek(&m, 0x4000_301a) & 0xffff & (1 << 2),
        0,
        "no BUFOVF: the firmware kept up"
    );
}

/// Half way through the frame, the frame on the wire and the bytes still on
/// the link travel in the snapshot, and the restored board finishes it
/// exactly as the original does.
#[test]
fn a_snapshot_taken_mid_frame_finishes_it_the_same() {
    let (mut m, far) = boot();
    run_us(&mut m, 1_000);
    assert_eq!(far.write(FRAME), FRAME.len());
    run_us(&mut m, 300);
    let landed = log(&m).len();
    assert!(
        (1..FRAME.len()).contains(&landed),
        "mid-frame: {landed} characters landed"
    );
    // What came back so far is the far end's, outside the snapshot: take it
    // now, so both boards owe the far end the same rest.
    let early = drain(&far);

    let saved = m.save().expect("a snapshot");
    let hash = m.state_hash().expect("a hash");
    let (mut restored, far_restored) = boot();
    restored.load(&saved).expect("it loads");
    assert_eq!(restored.state_hash().expect("a hash"), hash);
    assert_eq!(restored.save().expect("a snapshot"), saved);

    run_us(&mut m, 2_000);
    run_us(&mut restored, 2_000);
    assert_eq!(
        restored.state_hash().expect("a hash"),
        m.state_hash().expect("a hash"),
        "and runs on alike"
    );
    let rest = drain(&far);
    assert_eq!(drain(&far_restored), rest);
    let answer: Vec<u8> = FRAME.iter().map(|b| b + 1).collect();
    assert_eq!([early, rest].concat(), answer, "the whole answer");
    assert_eq!(log(&restored), log(&m));
}

#[test]
fn a_usart_on_both_a_port_and_a_link_is_refused() {
    let entry = catalog::machine("samd51j20a").expect("this build ships the board");
    let both =
        "object sercom0 \"samd51.sercom\" { clock = gclk_s0, link = \"peer\", port = console,";
    let source = entry.source.replacen(ON_CONSOLE, both, 1);
    let Err(err) = build(&source) else {
        panic!("a SERCOM on a port and a link realized");
    };
    assert!(
        err.to_string().contains("`port` and `link`"),
        "the error says why: {err}"
    );
}
