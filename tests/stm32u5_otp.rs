//! The OTP area on the U5 boards, programmed by firmware.
//!
//! RM0456 §7.3.7's sequence, as firmware writes it: unlock `FLASH_NSCR` with
//! the two keys, set `PG`, store one quad-word into the OTP area at
//! `0x0BFA0000` as four word stores, wait for `BSY` to fall, clear `PG`.
//! Fourteen instructions, GNU as 2.47, source beside the bytes. The words
//! then read back at `0x0BFA0000` — and, on `stm32u585-tz`, at the alias in
//! the secure information block, `0x0FFA0000` (Table 52).

#![cfg(all(feature = "machine-stm32u575", feature = "machine-stm32u585-tz"))]

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::machine::{Machine, catalog};

/// The program, at flash offset `0x100`:
///
/// ```text
/// 100: 4c0d       ldr   r4, =0x40022000   @ FLASH
/// 102: 490e       ldr   r1, =0x45670123
/// 104: 60a1       str   r1, [r4, #0x08]   @ NSKEYR, key 1
/// 106: 490e       ldr   r1, =0xcdef89ab
/// 108: 60a1       str   r1, [r4, #0x08]   @ NSKEYR, key 2
/// 10a: 2101       movs  r1, #1
/// 10c: 62a1       str   r1, [r4, #0x28]   @ NSCR.PG
/// 10e: 4d0d       ldr   r5, =0x0bfa0000   @ the OTP area
/// 110: a605       adr   r6, words
/// 112: e896 000f  ldm   r6, {r0-r3}
/// 116: e885 000f  stm   r5, {r0-r3}       @ one quad-word, four word stores
/// 11a: 6a21 wait: ldr   r1, [r4, #0x20]   @ NSSR
/// 11c: f411 3f80  tst.w r1, #0x10000      @ BSY
/// 120: d1fb       bne   wait
/// 122: 2100       movs  r1, #0
/// 124: 62a1       str   r1, [r4, #0x28]   @ PG off
/// 126: e7fe done: b     done
/// 128: words: 0x5452455a 0x31524f52 0x0000cafe 0xdeadbeef, then the pool
/// ```
const PROGRAM: [u8; 72] = [
    0x0d, 0x4c, 0x0e, 0x49, 0xa1, 0x60, 0x0e, 0x49, 0xa1, 0x60, 0x01, 0x21, 0xa1, 0x62, 0x0d, 0x4d,
    0x05, 0xa6, 0x96, 0xe8, 0x0f, 0x00, 0x85, 0xe8, 0x0f, 0x00, 0x21, 0x6a, 0x11, 0xf4, 0x80, 0x3f,
    0xfb, 0xd1, 0x00, 0x21, 0xa1, 0x62, 0xfe, 0xe7, 0x5a, 0x45, 0x52, 0x54, 0x52, 0x4f, 0x52, 0x31,
    0xfe, 0xca, 0x00, 0x00, 0xef, 0xbe, 0xad, 0xde, 0x00, 0x20, 0x02, 0x40, 0x23, 0x01, 0x67, 0x45,
    0xab, 0x89, 0xef, 0xcd, 0x00, 0x00, 0xfa, 0x0b,
];

const WORDS: [u64; 4] = [0x5452_455a, 0x3152_4f52, 0x0000_cafe, 0xdead_beef];

fn boot(board: &str) -> Machine {
    let mut image = vec![0u8; 0x100 + PROGRAM.len()];
    image[0..4].copy_from_slice(&0x2003_0000u32.to_le_bytes());
    image[4..8].copy_from_slice(&0x0800_0101u32.to_le_bytes());
    image[0x100..].copy_from_slice(&PROGRAM);
    let entry = catalog::machine(board).expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("firmware", image);
    let registry = catalog::registry().expect("a registry");
    rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("{board} does not realize: {e}"))
}

fn peek(m: &Machine, addr: u64) -> Option<u64> {
    m.space("mem")
        .unwrap()
        .read(addr, Width::U32, MemAttrs::DEBUG)
        .ok()
}

#[test]
fn firmware_programs_an_otp_quad_word() {
    for board in ["stm32u575", "stm32u585", "stm32u585-tz"] {
        let mut m = boot(board);
        assert_eq!(peek(&m, 0x0bfa_0000), Some(0xffff_ffff), "{board}: erased");
        m.run_for(GlobalTime::from_nanos(2_000_000))
            .expect("it runs");
        let mut bases = vec![0x0bfa_0000u64];
        if board == "stm32u585-tz" {
            bases.push(0x0ffa_0000);
        }
        for base in bases {
            for (i, &w) in WORDS.iter().enumerate() {
                assert_eq!(peek(&m, base + 4 * i as u64), Some(w), "{board} {base:#x}");
            }
            assert_eq!(
                peek(&m, base + 0x10),
                Some(0xffff_ffff),
                "{board}: the rest erased"
            );
        }
        // NSSR: no error, not busy.
        assert_eq!(peek(&m, 0x4002_2020), Some(0), "{board}");
    }
}
