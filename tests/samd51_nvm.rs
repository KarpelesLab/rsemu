//! The `samd51j20a` board's SmartEEPROM and PAC, end to end, with no corpus.
//!
//! * A program configures the SmartEEPROM in the user row (`SBLK` = 1,
//!   `PSZ` = 3), reloads it with `SWRST`, and writes and reads back a word,
//!   a halfword and a byte through the window at `0x44000000`. The data is
//!   in the flash sector at the end of the array, survives a reset, and
//!   comes back with a snapshot.
//! * A program protects SERCOM2 through the PAC: a later store to its
//!   `BAUD` is refused with a HardFault and the PAC's flag, while its
//!   `INTFLAG`, which the PAC never protects, still takes a store.
//!
//! The programs are assembled by GNU as for `-mcpu=cortex-m4` from the
//! source written out beside the bytes, and linked at 0x400, as in
//! `samd51_board.rs`.

#![cfg(feature = "machine-samd51j20a")]

use rsemu::core::clock::GlobalTime;
use rsemu::core::device::ResetKind;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::machine::{Machine, catalog};

/// The initial stack pointer: the top of SRAM.
const STACK: u32 = 0x2004_0000;
/// Where the programs are linked.
const ENTRY: usize = 0x400;

/// ```text
/// @ SmartEEPROM. Copy the user row's first eight words to SRAM, set SBLK = 1
/// @ and PSZ = 3 (32-byte pages: 4 KiB of data) in word 1, erase the user row,
/// @ write the eight words back as two quad words and SWRST to load them. Then
/// @ store a word, a halfword and a byte into the SmartEEPROM and read them
/// @ back. Results at 0x20001000: SEESTAT, the three read-backs, INTFLAG, and
/// @ 0x600d.
///         .syntax unified
///         .thumb
///         .equ NVMCTRL, 0x41004000
///         .equ USER,    0x00804000
///         .equ SEE,     0x44000000
/// reset:
///         ldr     r0, =NVMCTRL
///         ldr     r2, =USER
///         ldr     r6, =0x20002000         @ a copy of the user row's head
///         movs    r4, #0
/// 1:      ldr     r3, [r2, r4]
///         str     r3, [r6, r4]
///         adds    r4, #4
///         cmp     r4, #32
///         bne     1b
///         ldr     r3, [r6, #4]
///         bic     r3, r3, #0x7f
///         orr     r3, r3, #0x31           @ PSZ = 3, SBLK = 1
///         str     r3, [r6, #4]
///         str     r2, [r0, #0x14]         @ ADDR: the user row
///         movw    r1, #0xa500             @ CMDEX | EP
///         strh    r1, [r0, #0x04]
///         bl      ready
///         movs    r4, #0
/// 2:      ldr     r3, [r6, r4]
///         str     r3, [r2, r4]            @ into the page buffer
///         adds    r4, #4
///         tst     r4, #15
///         bne     2b
///         movw    r1, #0xa504             @ CMDEX | WQW
///         strh    r1, [r0, #0x04]
///         bl      ready
///         cmp     r4, #32
///         bne     2b
///         movw    r1, #0xa510             @ CMDEX | SWRST: reload the user row
///         strh    r1, [r0, #0x04]
///         bl      ready
///         ldr     r7, =0x20001000
///         ldr     r5, [r0, #0x2c]         @ SEESTAT
///         str     r5, [r7, #0]
///         ldr     r2, =SEE
/// 3:      ldr     r1, [r0, #0x2c]
///         tst     r1, #4
///         bne     3b                      @ while SEESTAT.BUSY
///         ldr     r3, =0xcafef00d
///         str     r3, [r2, #0x40]
///         movw    r3, #0xbeef
///         strh    r3, [r2, #0x82]
///         movs    r3, #0x5a
///         strb    r3, [r2, #0xfff]        @ the last byte of the 4 KiB
///         ldr     r5, [r2, #0x40]
///         str     r5, [r7, #4]
///         ldrh    r5, [r2, #0x82]
///         str     r5, [r7, #8]
///         ldrb    r5, [r2, #0xfff]
///         str     r5, [r7, #12]
///         ldrh    r5, [r0, #0x10]         @ INTFLAG
///         str     r5, [r7, #16]
///         movw    r5, #0x600d
///         str     r5, [r7, #20]
/// done:   b       done
/// ready:  ldrh    r1, [r0, #0x12]         @ STATUS
///         lsls    r1, r1, #31
///         beq     ready                   @ until READY
///         bx      lr
///         .ltorg
/// ```
const SEE: [u8; 172] = [
    0x26, 0x48, 0x27, 0x4a, 0x4f, 0xf0, 0x20, 0x26, 0x00, 0x24, 0x13, 0x59, 0x33, 0x51, 0x04, 0x34,
    0x20, 0x2c, 0xfa, 0xd1, 0x73, 0x68, 0x23, 0xf0, 0x7f, 0x03, 0x43, 0xf0, 0x31, 0x03, 0x73, 0x60,
    0x42, 0x61, 0x4a, 0xf2, 0x00, 0x51, 0x81, 0x80, 0x00, 0xf0, 0x33, 0xf8, 0x00, 0x24, 0x33, 0x59,
    0x13, 0x51, 0x04, 0x34, 0x14, 0xf0, 0x0f, 0x0f, 0xf9, 0xd1, 0x4a, 0xf2, 0x04, 0x51, 0x81, 0x80,
    0x00, 0xf0, 0x27, 0xf8, 0x20, 0x2c, 0xf2, 0xd1, 0x4a, 0xf2, 0x10, 0x51, 0x81, 0x80, 0x00, 0xf0,
    0x20, 0xf8, 0x14, 0x4f, 0xc5, 0x6a, 0x3d, 0x60, 0x4f, 0xf0, 0x88, 0x42, 0xc1, 0x6a, 0x11, 0xf0,
    0x04, 0x0f, 0xfb, 0xd1, 0x10, 0x4b, 0x13, 0x64, 0x4b, 0xf6, 0xef, 0x63, 0xa2, 0xf8, 0x82, 0x30,
    0x5a, 0x23, 0x82, 0xf8, 0xff, 0x3f, 0x15, 0x6c, 0x7d, 0x60, 0xb2, 0xf8, 0x82, 0x50, 0xbd, 0x60,
    0x92, 0xf8, 0xff, 0x5f, 0xfd, 0x60, 0x05, 0x8a, 0x3d, 0x61, 0x46, 0xf2, 0x0d, 0x05, 0x7d, 0x61,
    0xfe, 0xe7, 0x41, 0x8a, 0xc9, 0x07, 0xfc, 0xd0, 0x70, 0x47, 0x00, 0x00, 0x00, 0x40, 0x00, 0x41,
    0x00, 0x40, 0x80, 0x00, 0x00, 0x10, 0x00, 0x20, 0x0d, 0xf0, 0xfe, 0xca,
];

/// ```text
/// @ PAC. Write SERCOM2's BAUD, then protect SERCOM2 (WRCTRL: KEY = SET,
/// @ PERID = 41) and write BAUD again: the PAC refuses the store and the core
/// @ takes a HardFault, whose handler records it at 0x20001008 and stops. In
/// @ between, a write to INTFLAG — which the PAC never protects — goes through
/// @ and leaves 0x600d at 0x20001004. 0x20001000 holds STATUSB after the
/// @ protection.
///         .syntax unified
///         .thumb
///         .equ PAC,     0x40000000
///         .equ SERCOM2, 0x41012000
/// reset:
///         ldr     r0, =SERCOM2
///         ldr     r7, =0x20001000
///         movw    r1, #0x1234
///         strh    r1, [r0, #0x0c]         @ BAUD, unprotected
///         ldr     r2, =PAC
///         ldr     r1, =(2 << 16) | 41     @ KEY = SET, PERID = SERCOM2
///         str     r1, [r2, #0x00]         @ WRCTRL
///         ldr     r1, [r2, #0x38]         @ STATUSB
///         str     r1, [r7, #0]
///         movs    r1, #0xff
///         strb    r1, [r0, #0x18]         @ INTFLAG: not protected
///         movw    r1, #0x600d
///         str     r1, [r7, #4]
///         movw    r1, #0x5678
///         strh    r1, [r0, #0x0c]         @ BAUD, protected: refused
///         movw    r1, #0xbad
///         str     r1, [r7, #12]           @ never reached
/// done:   b       done
/// isr_hardfault:
///         ldr     r7, =0x20001000
///         movw    r1, #0xfa17
///         str     r1, [r7, #8]
/// 1:      b       1b
///         .ltorg
/// ```
const PAC: [u8; 68] = [
    0x0d, 0x48, 0x0e, 0x4f, 0x41, 0xf2, 0x34, 0x21, 0x81, 0x81, 0x4f, 0xf0, 0x80, 0x42, 0x0c, 0x49,
    0x11, 0x60, 0x91, 0x6b, 0x39, 0x60, 0xff, 0x21, 0x01, 0x76, 0x46, 0xf2, 0x0d, 0x01, 0x79, 0x60,
    0x45, 0xf2, 0x78, 0x61, 0x81, 0x81, 0x40, 0xf6, 0xad, 0x31, 0xf9, 0x60, 0xfe, 0xe7, 0x03, 0x4f,
    0x4f, 0xf6, 0x17, 0x21, 0xb9, 0x60, 0xfe, 0xe7, 0x00, 0x20, 0x01, 0x41, 0x00, 0x10, 0x00, 0x20,
    0x29, 0x00, 0x02, 0x00,
];
const PAC_HARDFAULT: u32 = 0x42e;

/// A flash image: the stack, the reset vector at `ENTRY`, the HardFault
/// vector at `hardfault` if given, then `program` at `ENTRY`.
fn image(program: &[u8], hardfault: Option<u32>) -> Vec<u8> {
    let mut image = vec![0u8; ENTRY + program.len()];
    image[0..4].copy_from_slice(&STACK.to_le_bytes());
    image[4..8].copy_from_slice(&(ENTRY as u32 | 1).to_le_bytes());
    if let Some(handler) = hardfault {
        image[12..16].copy_from_slice(&(handler | 1).to_le_bytes());
    }
    image[ENTRY..].copy_from_slice(program);
    image
}

/// Boot the board on `firmware`, on the engine `RSEMU_V7M_ENGINE` names if
/// it names one (as `samd51_board.rs` does).
fn boot(firmware: Vec<u8>) -> Machine {
    let entry = catalog::machine("samd51j20a").expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    if let Ok(engine) = std::env::var("RSEMU_V7M_ENGINE") {
        options
            .resolve
            .params
            .push((String::from("engine"), engine));
    }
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

/// The SmartEEPROM's sector 0 on a 1 MiB part with `SBLK` = 1: the last
/// two 8 KiB blocks are the two sectors.
const SEES0: u64 = 0x10_0000 - 2 * 0x2000;

#[test]
fn the_smarteeprom_is_configured_written_and_read_back() {
    let mut m = boot(image(&SEE, None));
    run_us(&mut m, 2_000);
    assert_eq!(peek(&m, 0x2000_1014), 0x600d, "the program ran to the end");
    assert_eq!(
        peek(&m, 0x2000_1000),
        1 << 8 | 3 << 16,
        "SEESTAT: SBLK 1, PSZ 3"
    );
    assert_eq!(peek(&m, 0x2000_1004), 0xcafe_f00d);
    assert_eq!(peek(&m, 0x2000_1008), 0xbeef);
    assert_eq!(peek(&m, 0x2000_100c), 0x5a);
    assert_eq!(
        peek(&m, 0x2000_1010) & (1 << 10 | 0x0e),
        1 << 10,
        "INTFLAG: SEEWRC, no error"
    );
    // Unbuffered, so already in the active sector, flat.
    assert_eq!(peek(&m, SEES0 + 0x40), 0xcafe_f00d);
    assert_eq!(peek(&m, 0x4400_0080), 0xbeef_ffff);

    // A snapshot carries it.
    let snapshot = m.save().expect("a snapshot");
    let hash = m.state_hash().expect("a hash");
    let mut b = boot(image(&SEE, None));
    b.load(&snapshot).expect("it restores");
    assert_eq!(b.state_hash().expect("a hash"), hash);
    assert_eq!(peek(&b, 0x4400_0040), 0xcafe_f00d);

    // And a reset keeps it: the user row still configures it, and the data
    // is in flash.
    m.reset(ResetKind::Warm);
    assert_eq!(peek(&m, 0x4400_0040), 0xcafe_f00d);
    assert_eq!(peek(&m, 0x4100_402c), 1 << 8 | 3 << 16);
}

#[test]
fn the_pac_refuses_a_store_to_a_protected_sercom() {
    let mut m = boot(image(&PAC, Some(PAC_HARDFAULT)));
    run_us(&mut m, 2_000);
    assert_eq!(
        peek(&m, 0x2000_1000) >> 9 & 1,
        1,
        "STATUSB.SERCOM2 after SET"
    );
    assert_eq!(
        peek(&m, 0x2000_1004),
        0x600d,
        "the INTFLAG store went through"
    );
    assert_eq!(peek(&m, 0x2000_1008), 0xfa17, "the BAUD store faulted");
    assert_eq!(
        peek(&m, 0x2000_100c),
        0,
        "and execution did not go on past it"
    );
    assert_eq!(
        peek(&m, 0x4101_200c) & 0xffff,
        0x1234,
        "BAUD kept the first value"
    );
    assert_eq!(peek(&m, 0x4000_0018) >> 9 & 1, 1, "PAC INTFLAGB.SERCOM2");
}
